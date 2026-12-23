"""Exercise real branch exclusively with captured register replies and a fake bus."""
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
import time
import urllib.request
import urllib.error

from . import test_dspower as fixtures
from digital_twin.core.bam.dynamics import Axis
from digital_twin.core.bam_preview import request
from digital_twin.core.dspower import head_zero_lock_status
from digital_twin.core.pd_tuner import JointPDCommand
from digital_twin.core.state_bus import MJCF_TO_IDX, TwinMode

PACE_DIR = Path(__file__).resolve().parents[2] / "02-real2sim-pace"
if str(PACE_DIR) not in sys.path:
    sys.path.insert(0, str(PACE_DIR))
from web import bam_pipeline as bp  # noqa: E402
from web.server import PaceWebServer  # noqa: E402
from web.workbench import PaceWebWorkbench  # noqa: E402


class BamSafety(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        fixtures.ServoTests.setUpClass()

    def setUp(self):
        f = fixtures.ServoTests('test_stall')
        f.setUp()
        self.addCleanup(f.doCleanups)
        self.b, self.bus = f.backend, f.bus
        self.b.bam = None
        self.b._bam_sim_head_locked = False
        if self.b.hw_mirror is not None and self.b.hw_mirror.pd_active:
            self.b.hw_mirror.disarm_pd_control(reason="test cleanup")
        self.sid = f.sid
        self.b.servos.claimed.add(self.sid)
        self.options = dict(action='drive', id=self.sid, wave='step', load='mounted', confirmed_load='mounted',
                            model='m2', amplitude=2, frequency=1, duration=8, delay_ms=20,
                            scale_verified=True, current_ma=500, safe=True)

    def test_reject(self):
        for field, value in [('confirmed_load','free'), ('safe',False), ('scale_verified',False), ('amplitude',19)]:
            with self.assertRaises(ValueError):
                request(self.b, dict(self.options, **{field:value}))
        self.assertFalse(self.bus.writes)

    def test_heartbeat(self):
        request(self.b,self.options)
        for _ in range(35):
            self.b.servos._sample(self.sid,0)
            time.sleep(.045)
        self.assertEqual(self.b.bam.state,'fault')
        self.assertTrue(self.b.bam.commands, self.b.bam.error)
        self.assertFalse(self.b.servos.claimed)
        self.assertEqual(self.bus.writes[-1][5:7],bytes([40,0]))

    def test_stop(self):
        request(self.b,self.options)
        request(self.b,dict(action='stop'))
        self.assertFalse(self.b.servos.claimed)
        self.assertEqual(len(self.bus.writes),1)
        self.assertEqual(self.bus.writes[0][5:7],bytes([40,0]))

    def test_current_trip(self):
        request(self.b,self.options)
        self.bus.values[46] = (501).to_bytes(2, 'big')
        self.b.servos._sample(self.sid,0)
        status = request(self.b,dict(action='status'))
        self.assertEqual(status['state'],'fault')
        self.assertFalse(self.b.servos.claimed)

    def test_pair(self):
        self.options.update(validation_wave="stair",confirm_pair=True)
        self.test_complete_trajectory()

    def test_complete_trajectory(self):
        run = request(self.b,self.options)['run']
        paired = "validation_wave" in self.options
        deadline = time.monotonic()+(18 if paired else 10)
        while time.monotonic()<deadline:
            self.bus.values[56] = self.bus.values[42]
            self.b.servos._sample(self.sid,0)
            status = request(self.b,dict(action='status',heartbeat=run))
            if status['state']!='running':
                break
            time.sleep(.04)
        self.assertEqual(status['state'],'done',status['error'])
        self.assertEqual(len(status['commands']),10 if paired else 5)
        self.assertGreater(len(status['samples']),100)
        self.assertFalse(self.b.servos.claimed)

    def test_dc_pwm_saturation_order(self):
        axis = Axis(0.036, "m1", 0.0, gain=20.0)
        axis.v = axis.speed
        drive = axis.move(1.0, 0.0001)
        # At full no-load speed and saturated positive PWM duty (1.0), net drive must be ~0 (not stall torque).
        self.assertAlmostEqual(drive, 0.0, delta=0.05)

    def test_head_lock_sim_in_air(self):
        self.b.servos.claimed.clear()
        self.b.set_mode(TwinMode.IN_AIR)
        p_idx = MJCF_TO_IDX["head_pitch_joint"]
        r_idx = MJCF_TO_IDX["head_roll_joint"]
        self.b.mj_data.qpos[self.b._qpos_adrs[p_idx]] = -0.2
        self.b.mj_data.qpos[self.b._qpos_adrs[r_idx]] = 0.1
        self.b.set_manual_joint("head_pitch_joint", -0.2)
        self.b.set_manual_joint("head_roll_joint", 0.1)

        res = request(self.b, dict(action="head_lock", enable=True))
        self.assertTrue(res["head_lock"]["locked"])
        self.assertAlmostEqual(float(self.b.mj_data.qpos[self.b._qpos_adrs[p_idx]]), 0.0, places=6)
        self.assertAlmostEqual(float(self.b.mj_data.qpos[self.b._qpos_adrs[r_idx]]), 0.0, places=6)

        start = request(self.b, dict(action="start", id=1, load="mounted", model="m2",
                                     wave="chirp", amplitude=5, frequency=0.8, duration=2, delay_ms=20))
        self.assertTrue(start["settings"]["head_locked"])
        self.assertLess(abs(start["settings"]["gravity"][0]), 1e-3)
        request(self.b, dict(action="stop"))

        rel = request(self.b, dict(action="head_lock", enable=False))
        self.assertFalse(rel["head_lock"]["locked"])

    def test_head_lock_real_sync_mirror_and_interlocks(self):
        self.b.servos.claimed.clear()
        self.b.hw_mirror.start()
        self.addCleanup(self.b.hw_mirror.stop)

        # Reject missing safety check
        with self.assertRaises(ValueError):
            request(self.b, dict(action="head_lock", enable=True, safe=False))

        # Non-head PD lock must block head_yaw
        ok, msg = self.b.hw_mirror.arm_pd_control({
            "left_hip_pitch": JointPDCommand("left_hip_pitch", "left_hip_pitch_joint",
                                             MJCF_TO_IDX["left_hip_pitch_joint"], "pose", 0.0, 10.0, 1.0, 4.0, 8.0)
        })
        self.assertTrue(ok, msg)
        self.assertTrue(head_zero_lock_status(self.b)["other_pd_active"])
        with self.assertRaises(ValueError):
            self.b.servos.torque(self.b, 1, True)
        self.b.hw_mirror.disarm_pd_control(reason="clear non-head")

        # Enable exact head_pitch + head_roll 0-deg lock
        res = request(self.b, dict(action="head_lock", enable=True, safe=True))
        self.assertTrue(res["head_lock"]["locked"])
        self.assertEqual(set(res["head_lock"]["armed_joints"]), {"head_pitch", "head_roll"})

        # tail_pitch (ID 2) MUST still be rejected while head_lock is active
        with self.assertRaises(ValueError):
            self.b.servos.torque(self.b, 2, True)

        # head_yaw (ID 1) MUST be allowed to hold torque and start drive
        self.b.servos.claimed.add(1)
        started = request(self.b, dict(self.options, id=1))
        self.assertTrue(started["settings"]["head_locked"])

        # Releasing head_lock while recording must safely stop recording & disarm head
        rel = request(self.b, dict(action="head_lock", enable=False))
        self.assertFalse(rel["head_lock"]["locked"])
        self.assertFalse(self.b.hw_mirror.pd_active)
        self.assertFalse(self.b.servos.claimed)

    def test_two_stage_delay_and_nested_fit(self):
        # Synthetic m2 run with non-default gain=18.0 and delay=45 ms
        def make_run(wave, freq, duration):
            run = dict(run="a" * 32 if wave == "chirp" else "b" * 32,
                       source="SIMULATED", state="done", inertia=0.0369, commands=[],
                       settings=dict(id=1, load="mounted", model="m2", wave=wave,
                                     amplitude=6.0, frequency=freq, duration=duration,
                                     delay_ms=45, center_deg=0.0, gravity=[0.0, 0.0]))
            axis = Axis(0.0369, "m2", 0.0, gain=18.0, gravity=(0.0, 0.0),
                        friction_base=0.05, friction_viscous=0.1,
                        friction_stribeck=0.05, dtheta_stribeck=0.2, alpha=1.35)
            delay_s = 0.045
            samples = []
            def goal(t):
                if t < 0:
                    return 0.0
                t = math.floor(t * 50 + 1e-9) / 50
                cycles = freq * t * ((0.2 + 0.4 * t / duration) if wave == "chirp" else 1.0)
                return math.radians(6.0 * math.sin(2 * math.pi * cycles))
            t = 0.0
            for k in range(int(duration * 50) + 1):
                end = k / 50.0
                while t < end - 1e-8:
                    dt = min(0.002, end - t)
                    axis.move(goal(t - delay_s), dt)
                    t += dt
                samples.append([end, math.degrees(goal(end)), math.degrees(axis.q), 0.0])
            run["samples"] = samples
            return run

        train = make_run("chirp", 1.2, 6.0)
        val = make_run("sine", 0.6, 6.0)
        result = bp.fit(train)
        self.assertEqual(result["candidates"]["m2"]["parameters"]["delay_ms"], 45)
        m2_rmse = result["candidates"]["m2"]["fit"]["rmse"]
        for m in ("m4", "m5", "m6"):
            self.assertLessEqual(result["candidates"][m]["fit"]["rmse"], m2_rmse + 1e-4)
        report = bp.compare(result, val)
        self.assertTrue(report["passed"])
        self.assertEqual(report["recommended"], "m2")
        self.assertIn("initial_predicted", report["scores"]["m2"])

    def test_pipeline_history_delete_and_eligible_export(self):
        with tempfile.TemporaryDirectory() as tmp:
            runs_dir = Path(tmp) / "runs"
            runs_dir.mkdir()
            sim_yaml = Path(tmp) / "bam_simulated.yaml"
            hw_yaml = Path(tmp) / "identified_bam.yaml"
            train_key, val_key, tok = "1" * 32, "2" * 32, "3" * 32
            samples_t = [[i * 0.02, 5.0 * math.sin(i * 0.1), 4.0 * math.sin(i * 0.1), 0.0] for i in range(100)]
            samples_v = [[i * 0.02, 5.0 * math.cos(i * 0.1), 4.0 * math.cos(i * 0.1), 0.0] for i in range(100)]
            base_s = dict(id=1, load="mounted", model="m1", wave="chirp", amplitude=5.0,
                          frequency=0.6, duration=1.98, delay_ms=20, center_deg=0.0, gravity=[0.0, 0.0])
            (runs_dir / f"{train_key}.run.json").write_text(json.dumps(
                dict(run=train_key, source="SIMULATED", state="done", inertia=0.036,
                     settings=base_s, samples=samples_t, commands=[])))
            (runs_dir / f"{val_key}.run.json").write_text(json.dumps(
                dict(run=val_key, source="SIMULATED", state="done", inertia=0.036,
                     settings=dict(base_s, wave="sine"), samples=samples_v, commands=[])))
            fit_doc = dict(train=train_key, candidates={
                "m1": dict(parameters=dict(gain=8.0, friction_base=0.05, friction_viscous=0.1, delay_ms=20),
                           fit=dict(rmse=0.1, predicted=[0.0] * 100), initial=dict(gain=7.5), rank=3, converged=True),
                "m2": dict(parameters=dict(gain=8.0, friction_base=0.05, friction_viscous=0.1,
                                           friction_stribeck=0.01, dtheta_stribeck=0.2, alpha=1.35, delay_ms=20),
                           fit=dict(rmse=0.09, predicted=[0.0] * 100), initial=dict(gain=7.5), rank=6, converged=True),
            })
            (runs_dir / f"{tok}.fit.json").write_text(json.dumps(fit_doc))
            comp_doc = dict(scope="SIMULATED1mounted", validation=val_key, passed=True, recommended="m1",
                            scores=dict(
                                m1=dict(rmse=0.1, eligible=True),
                                m2=dict(rmse=0.0995, eligible=True),
                                m6=dict(rmse=3.0, eligible=False),
                            ))
            (runs_dir / f"{tok}.comparison.json").write_text(json.dumps(comp_doc))

            with patch.object(bp, "RUNS", runs_dir), \
                 patch.object(bp, "ROOT", Path(tmp)), \
                 patch.object(bp, "FILES", {"SIMULATED": sim_yaml, "HARDWARE": hw_yaml}):
                hist = bp.process(dict(action="history"))
                self.assertIn("profiles", hist)
                self.assertEqual(len(hist["items"]), 2)
                # Export non-recommended eligible model m2 must succeed
                with patch.object(bp, "compare", return_value=comp_doc):
                    with self.assertRaises(ValueError):
                        bp.process(dict(action="export", train=train_key, validation=val_key,
                                        token=tok, model="m6", confirmed=True))
                    exp = bp.process(dict(action="export", train=train_key, validation=val_key,
                                          token=tok, model="m2", confirmed=True))
                    self.assertEqual(exp["entry"]["model"], "m2")
                    self.assertIn("head_yaw", exp["profiles"]["SIMULATED"])
                # Delete works cleanly
                bp.process(dict(action="delete", run=val_key))
                self.assertFalse((runs_dir / f"{val_key}.run.json").exists())

    def test_workbench_hardware_mode_and_server_head_lock_guard(self):
        wb = PaceWebWorkbench(twin_target="8082")
        wb.mode = "hardware"
        with patch("web.workbench.post_twin_bridge", return_value={"ok": True, "mode": "sync_mirror"}) as mock_post:
            res = wb.bam_preview({"action": "info"})
            self.assertTrue(res["ok"])
            res2 = wb.bam_preview({"action": "head_lock", "enable": False})
            self.assertTrue(res2["ok"])
            self.assertEqual(mock_post.call_count, 2)

        srv = PaceWebServer(wb, host="127.0.0.1", port=0)
        port = srv.start()
        self.addCleanup(srv.stop)
        # Missing/bad Origin must be rejected for head_lock
        req = urllib.request.Request(
            f"http://127.0.0.1:{port}/api/bam",
            data=json.dumps({"action": "head_lock", "enable": True}).encode("utf-8"),
            headers={"Content-Type": "application/json", "Origin": "http://evil.example"},
            method="POST",
        )
        with self.assertRaises(urllib.error.HTTPError) as ctx:
            urllib.request.urlopen(req, timeout=3)
        self.assertEqual(ctx.exception.code, 400)

    def test_auto_hold_from_disabled(self):
        self.b.servos.claimed.clear()
        self.bus.values[40] = b"\x00"
        self.b.servos._sample(self.sid, 0)
        run = request(self.b, dict(self.options, auto_hold=True))["run"]
        self.assertIn(self.sid, self.b.servos.claimed)
        self.assertEqual(self.bus.values[40], b"\x01")
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            self.bus.values[56] = self.bus.values[42]
            self.b.servos._sample(self.sid, 0)
            status = request(self.b, dict(action="status", heartbeat=run))
            if status["state"] != "running":
                break
            time.sleep(0.04)
        self.assertEqual(status["state"], "done", status["error"])
        self.assertFalse(self.b.servos.claimed)
        self.assertEqual(self.bus.values[40], b"\x00")

    def test_auto_hold_claims_poweron_torque(self):
        self.b.servos.claimed.clear()
        self.bus.values[40] = b"\x01"
        self.b.servos._sample(self.sid, 0)
        request(self.b, dict(self.options, auto_hold=True))
        self.assertIn(self.sid, self.b.servos.claimed)
        self.assertEqual(self.bus.values[40], b"\x01")
        request(self.b, dict(action="stop"))
        self.assertFalse(self.b.servos.claimed)
        self.assertEqual(self.bus.values[40], b"\x00")

    def test_auto_hold_rejects_other_claimed_and_bad_safe_zero_writes(self):
        self.b.servos.claimed.clear()
        self.bus.values[40] = b"\x00"
        self.b.servos._sample(self.sid, 0)
        with self.assertRaises(ValueError):
            request(self.b, dict(self.options, safe=False, auto_hold=True))
        self.assertFalse(self.bus.writes)
        other_sid = next(k for k in (1, 2, 3) if k != self.sid)
        self.b.servos.claimed.add(other_sid)
        with self.assertRaises(ValueError):
            request(self.b, dict(self.options, auto_hold=True))
        self.assertFalse(self.bus.writes)

    def test_clear_alarm_and_specific_require_error(self):
        self.b.servos.alarms[self.sid] = "反馈中断 测试"
        with self.assertRaisesRegex(ValueError, "锁存保护.*反馈中断 测试"):
            self.b.servos.require(self.sid)
        info_res = request(self.b, dict(action="info"))
        joint = next(j for j in info_res["joints"] if j["id"] == self.sid)
        self.assertEqual(joint["alarm"], "反馈中断 测试")
        cleared = request(self.b, dict(action="clear_alarm", id=self.sid))
        self.assertTrue(cleared["ok"])
        self.assertNotIn(self.sid, self.b.servos.alarms)
        self.b.servos.require(self.sid)
