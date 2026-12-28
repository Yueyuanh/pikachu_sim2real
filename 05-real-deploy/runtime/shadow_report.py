"""Offline-only diagnostics. Protected frames contain feedback, not actor outputs."""
from __future__ import annotations

import numpy as np

from policy_core.math_utils import projected_gravity, quat_normalize

COLD_FRAMES = 5


def summarize_shadow(cfg, *, posture, q, targets, quat, expected, protected, reasons,
                     imu_online, dm_online, duration, filename, stale_frames=0):
    valid = ~protected
    events = protected & ~np.r_[False, protected[:-1]]
    consecutive = valid[1:] & valid[:-1]
    startup = np.arange(1, len(q)) <= COLD_FRAMES
    steady_pairs = consecutive & ~startup
    startup_pairs = consecutive & startup
    # q and -q describe the same orientation. Average projected vectors instead.
    gravity = projected_gravity(quat_normalize(quat))
    mean_g = quat_normalize(gravity.mean(axis=0))
    reference = quat_normalize(expected)
    angle = float(np.degrees(np.arccos(np.clip(mean_g @ reference, -1, 1))))
    peak_angle = float(np.degrees(np.arccos(np.clip(gravity @ reference, -1, 1))).max())
    ref = cfg.default_crawl_policy if posture == "crawl" else cfg.default_biped_policy
    rows, measured = [], []
    dm = [j.policy_idx for j in cfg.dm_joints]
    delta = np.abs(np.degrees(targets[valid] - q[valid]))
    steps = np.abs(np.degrees(np.diff(targets, axis=0)))
    feedback = np.abs(np.degrees(np.diff(q, axis=0)))

    def peak(values):
        return round(float(values.max()), 2) if values.size else None

    for j in cfg.dm_joints:
        p = j.policy_idx
        lo, hi = j.jnt_range_rad
        excess = max(0., float(lo - q[:, p].min()), float(q[:, p].max() - hi))
        if excess > 0.001:
            measured.append(f"{j.zh_name} {np.degrees(excess):.2f}°")
        virtual = targets[valid, p]
        err = peak(delta[:, p])
        jitter = peak(steps[steady_pairs, p])
        status = "ok"
        if err is None or err > 25 or (jitter or 0) > 12 or excess > 0.001:
            status = "fail"
        elif err > 12 or jitter is None or jitter > 5:
            status = "warn"
        rows.append(dict(name=j.name, zh_name=j.zh_name, status=status,
                         q_real_deg=round(float(np.degrees(q[:, p].mean())), 2),
                         q_ref_deg=round(float(np.degrees(ref[p])), 2),
                         q_target_deg=round(float(np.degrees(virtual.mean())), 2) if virtual.size else None,
                         delta_deg=err, jitter_deg=jitter, startup_deg=peak(steps[startup_pairs, p]),
                         measured_step_deg=peak(feedback[:, p]),
                         over_limit_deg=round(float(np.degrees(excess)), 2)))
    rows.sort(key=lambda r: (r["over_limit_deg"], r["delta_deg"] or 0), reverse=True)
    trips = int(events.sum())
    locked = int(protected.sum())
    max_delta = peak(delta[:, dm])
    jitter = peak(steps[steady_pairs][:, dm])
    cold = peak(steps[startup_pairs][:, dm])
    actual = peak(feedback[:, dm])
    checks = []

    def check(name, detail, *, fail=False, warn=False):
        checks.append(dict(name=name, detail=detail, status="fail" if fail else "warn" if warn else "pass"))

    check("采样质量", f"IMU 在线 {imu_online}/{len(q)} · 达妙全在线 {dm_online}/{len(q)} · 过期 {stale_frames} 帧",
          fail=min(imu_online, dm_online) < len(q) or stale_frames > 0)
    check("安全监视器", f"触发 {trips} 次，保护 {locked} 帧" + (" · " + "、".join(reasons) if reasons else ""),
          fail=bool(trips))
    check("重力方向", f"平均方向偏差 {angle:.2f}°，峰值 {peak_angle:.2f}°", fail=peak_angle > 35, warn=peak_angle > 15)
    check("实测 XML 限位", "、".join(measured) or "20 个达妙关节均在 XML 范围内", fail=bool(measured))
    check("影子目标与反馈", f"最大偏差 {max_delta}°" if max_delta is not None else "没有有效策略帧",
          fail=max_delta is None or max_delta > 25, warn=(max_delta or 0) > 12)
    check("稳态目标变化", f"最大 {jitter}°" if jitter is not None else "有效连续帧不足",
          fail=(jitter or 0) > 12, warn=jitter is None or jitter > 5)
    check("启动目标变化", f"前 {COLD_FRAMES} 次变化最大 {cold}°" if cold is not None else "有效连续帧不足",
          warn=cold is None or cold > 12)
    issues = [c for c in checks if c["status"] != "pass"]
    verdict = "FAIL" if any(c["status"] == "fail" for c in issues) else "WARN" if issues else "PASS"
    return dict(verdict=verdict, headline=" · ".join(c["name"] for c in issues) or "影子评估通过",
                checks=checks, posture=posture, num_frames=len(q), duration_s=round(duration, 2),
                file=filename, all_finite=True, safety_trips=trips, protected_frames=locked,
                valid_frames=int(valid.sum()), safety_reasons=reasons,
                imu_online_pct=round(100 * imu_online / len(q), 1), dm_online_pct=round(100 * dm_online / len(q), 1),
                grav_b=mean_g.round(3).tolist(), expected_grav_b=reference.round(3).tolist(),
                imu_align_err_deg=round(angle, 2), max_abs_delta_deg=max_delta,
                mean_abs_delta_deg=round(float(delta[:, dm].mean()), 2) if delta.size else None,
                max_jitter_deg=jitter, startup_deg=cold, measured_step_deg=actual,
                soft_limit_violations=[], measured_violations=measured, per_joint=rows)
