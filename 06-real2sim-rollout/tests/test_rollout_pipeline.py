"""Automated offline tests for 06-real2sim-rollout (zero hardware access)."""

from __future__ import annotations

from pathlib import Path
import sys
import time

import numpy as np
import pytest

STAGE06_ROOT = Path(__file__).resolve().parents[1]
if str(STAGE06_ROOT) not in sys.path:
    sys.path.insert(0, str(STAGE06_ROOT))

from rollout_core import (  # noqa: E402
    RolloutConfig,
    ShortHorizonRolloutEngine,
    compute_rollout_metrics,
    discover_recordings,
    load_recording,
    run_parameter_sensitivity_sweep,
    run_sliding_window_batch,
)
from rollout_core._paths import RECORDINGS_DIR  # noqa: E402
from rollout_core.viewer.viser_rollout import Real2SimViserViewer, _build_browser_script  # noqa: E402


BIPED_LOG = RECORDINGS_DIR / "20261225_203857_132653_l4_biped_hold.npz"
CRAWL_LOG = RECORDINGS_DIR / "20261225_120254_165908_l4_crawl_hold.npz"


@pytest.fixture(scope="module")
def engine() -> ShortHorizonRolloutEngine:
    return ShortHorizonRolloutEngine("v3")


def test_discover_recordings_finds_real_rl_logs() -> None:
    recs = discover_recordings(RECORDINGS_DIR, include_twin=False)
    assert len(recs) >= 2
    assert recs[0]["target"] == "real"
    assert recs[0]["rl_duration_s"] > 0.0
    # Ensure newest real RL recordings sort first
    real_rl_names = [r["name"] for r in recs if r["rl_duration_s"] > 0]
    assert real_rl_names == sorted(real_rl_names, reverse=True)


def test_biped_l0_l1_l2_rollout_and_ground_contact(engine: ShortHorizonRolloutEngine) -> None:
    if not BIPED_LOG.is_file():
        pytest.skip("Real biped log not present")
    rec = load_recording(BIPED_LOG)
    seg = rec.best_rl_segment()
    assert seg is not None and seg.active_policy == "biped"
    s_idx = seg.start_idx + seg.num_frames // 2

    res1 = engine.run_rollout(rec, RolloutConfig(mode="L0+L1", start_idx=s_idx, horizon_s=0.6))
    assert res1.policy_name == "biped"
    assert 0.16 < res1.init_z0 < 0.30
    assert any("foot" in c for c in res1.support_contacts)
    assert res1.ghost_qpos is not None and res1.ghost_qpos.shape == res1.sim_qpos.shape
    assert res1.l0_parity is not None
    assert np.isfinite(res1.q_sim).all() and np.isfinite(res1.tau_sim).all()

    m1 = compute_rollout_metrics(res1, soft_limits=engine.soft_limits)
    assert m1.q_rmse_dm20_deg < 15.0
    assert not m1.fell_in_sim
    assert len(res1.gain_diffs) >= 2  # arm_yaw kp=7.0 vs 11.65 detected

    res2 = engine.run_rollout(rec, RolloutConfig(mode="L2", start_idx=s_idx, horizon_s=0.6, compute_ghost=False))
    m2 = compute_rollout_metrics(res2, soft_limits=engine.soft_limits)
    assert not m2.fell_in_sim
    assert m2.sim_max_tilt_deg < 35.0


def test_crawl_l1_rollout_and_physics_override_isolation(engine: ShortHorizonRolloutEngine) -> None:
    if not CRAWL_LOG.is_file():
        pytest.skip("Real crawl log not present")
    rec = load_recording(CRAWL_LOG)
    seg = rec.best_rl_segment()
    assert seg is not None and seg.active_policy == "crawl"
    s_idx = seg.start_idx + seg.num_frames // 2

    # Run with modified CoM & friction, then run baseline twice to ensure zero state leak
    _ = engine.run_rollout(
        rec,
        RolloutConfig(
            mode="L1",
            start_idx=s_idx,
            horizon_s=0.4,
            com_offset_m=(0.03, -0.02, 0.0),
            ground_friction=0.3,
            damping_scale=2.0,
            compute_ghost=False,
        ),
    )
    base_cfg = RolloutConfig(mode="L1", start_idx=s_idx, horizon_s=0.4, compute_ghost=False)
    r_a = engine.run_rollout(rec, base_cfg)
    r_b = engine.run_rollout(rec, base_cfg)
    assert np.allclose(r_a.q_sim, r_b.q_sim, atol=1e-6)
    assert np.allclose(r_a.quat_sim, r_b.quat_sim, atol=1e-6)
    m_a = compute_rollout_metrics(r_a, soft_limits=engine.soft_limits)
    assert not m_a.fell_in_sim
    assert m_a.q_rmse_dm20_deg < 15.0


def test_batch_eval_and_sweep(engine: ShortHorizonRolloutEngine) -> None:
    if not BIPED_LOG.is_file():
        pytest.skip("Real biped log not present")
    rec = load_recording(BIPED_LOG)
    seg = rec.best_rl_segment()
    assert seg is not None
    cfg = RolloutConfig(mode="L1", start_idx=seg.start_idx, horizon_s=0.4, compute_ghost=False)
    batch = run_sliding_window_batch(
        engine, rec, cfg, seg_start_idx=seg.start_idx, seg_end_idx=seg.end_idx, stride_s=1.0, max_windows=5
    )
    assert batch.num_windows == 5
    assert batch.worst_window.composite_loss >= batch.best_window.composite_loss

    sw = run_parameter_sensitivity_sweep(engine, rec, cfg, start_indices=[batch.best_window.start_idx])
    assert len(sw.rows) >= 15
    assert np.isfinite(sw.baseline_loss) and np.isfinite(sw.best_loss)


def test_viser_viewer_builds_scene_and_payload() -> None:
    if not BIPED_LOG.is_file():
        pytest.skip("Real biped log not present")
    viewer = Real2SimViserViewer(
        initial_npz=BIPED_LOG,
        initial_mode="L0+L1",
        initial_horizon=0.4,
        port=18986,
        headless_test=False,
    )
    try:
        assert len(viewer._sim_handles) > 10
        assert len(viewer._real_handles) == len(viewer._sim_handles)
        assert "pikachu-rollout-data" in viewer._data_bridge_html.content
        assert "pikachu-rollout-cursor" in viewer._cursor_bridge_html.content
        script = _build_browser_script(viewer.engine.topology_meta)
        assert "__R2S_ASSETS__" not in script
        assert "input[type='text']" not in script
        assert "data-r2s-resize" in script
        assert "data-r2s-reset-zoom" in script
        # Test event queue actions without browser (including scrub_start / scrub_end)
        viewer._enqueue({"type": "display_mode", "mode": "side_by_side"})
        viewer._enqueue({"type": "scrub_start", "t": 0.2})
        viewer._process_events()
        assert viewer._display_mode == "side_by_side"
        assert viewer._scrubbing is True
        assert viewer._frame_idx > 0
        viewer._enqueue({"type": "scrub_end", "t": 0.25})
        viewer._enqueue({"type": "step_cmd", "cmd": "+5ms"})
        viewer._process_events()
        assert viewer._scrubbing is False
        assert viewer._frame_idx > 0
        # Test switching to pure REAL full-segment playback
        viewer._enqueue({"type": "play_full_segment"})
        viewer._process_events()
        assert viewer.cfg.mode == "REAL"
        assert viewer.result.t_window[-1] > 5.0
        assert viewer.metrics.real_roll_p2p_deg >= 0.0
        assert "REAL 纯数据回放" in viewer._diag_html.content
        viewer._enqueue({"type": "seek_t", "t": 1.0})
        viewer._process_events()
        assert viewer._frame_idx > 0
        time.sleep(0.05)
    finally:
        if viewer.server is not None:
            viewer.server.stop()
