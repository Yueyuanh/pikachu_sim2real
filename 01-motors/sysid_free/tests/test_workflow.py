"""Focused offline tests: wire parity, frame recording, and failure shutdown."""
from pathlib import Path
import io
import json
import sys
import tempfile
import types
import unittest
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT.parent/'dm_control_python_v1'))
import hardware
from DM_CAN import MotorControl, Motor, DM_Motor_Type
from experiment import (caps_for, command_guard, decode_mit, design, encode_mit,
                        motor_spec, quality, verify_safety)
from run import metadata


class Clock:
    def __init__(self):
        self.t = 100.
    def monotonic(self):
        self.t += .00003
        return self.t
    def sleep(self, t):
        self.t += max(t, 0.)


class FakeSerial:
    instances = []
    timeout_value = 100
    fail_motion = False
    missing_stop_ack = False
    def __init__(self, *args, **kwargs):
        self.is_open = True
        self.buffer = bytearray()
        self.writes = []
        self.err = 0
        self.q = 0.
        self.spec = motor_spec('12')
        self.instances.append(self)
    def open(self):
        self.is_open = True
    def close(self):
        self.is_open = False
    def reset_input_buffer(self):
        self.buffer.clear()
    def packet(self, payload):
        self.buffer.extend(bytes([0xAA, 0x11, 0, self.spec['rx_id'], 0, 0, 0])+payload+b'\x55')
    def status(self):
        lim = self.spec['mit_limits']
        p = int((self.q+lim['p_max'])*65535/(2*lim['p_max']))
        v, t = 2047, 2047
        self.packet(bytes([(self.err << 4) | (self.spec['tx_id'] & 15), p >> 8, p & 255,
                           v >> 4, ((v & 15) << 4) | (t >> 8), t & 255, 25, 25]))
    def write(self, data):
        data = bytes(data)
        self.writes.append(data)
        payload = data[21:29]
        if data[13] == 255 and data[14] == 7:
            if payload[2] == 0x33:
                rid = payload[3]
                lim = self.spec['mit_limits']
                values = {7: self.spec['rx_id'], 8: self.spec['tx_id'], 10: 1,
                          21: lim['p_max'], 22: lim['v_max'], 23: lim['t_max'], 9: self.timeout_value,
                          14: 1, 13: 1, 15: 1,
                          11: self.spec['bench_nominal']['viscous_coeff_motor'],
                          12: self.spec['bench_nominal']['rotor_inertia_kgm2']}
                import struct
                raw = struct.pack('<I' if 7 <= rid <= 10 or 13 <= rid <= 16 else '<f', values[rid])
                self.packet(bytes([self.spec['tx_id'], 0, 0x33, rid])+raw)
            elif payload[2] == 0xCC:
                self.status()
        elif payload == bytes([255]*7+[0xFC]):
            self.err = 1
            self.status()
        elif payload == bytes([255]*7+[0xFD]):
            self.err = 0
            if not self.missing_stop_ack:
                self.status()
        else:
            c = decode_mit(payload, self.spec)
            self.q += .12*(c['q_des']-self.q)
            if self.fail_motion:
                self.err = 0xA
            self.status()
        return len(data)
    def read_all(self):
        b = bytes(self.buffer)
        self.buffer.clear()
        return b


def safety(spec):
    return dict(joint=spec['name'], model=spec['model'], operator='test fixture', serial_number='fake',
                firmware='fake', hardware_revision='fake', watchdog_test_record='offline fake only',
                ambient_C=25, bus_voltage_V=24, fixed_unloaded=True, independent_stop_verified=True,
                watchdog_disconnect_tested=True, independent_phase_current_protection=True,
                independent_bus_voltage_protection=True, safety_limits_verified=True,
                phase_current_limit_A=.4, watchdog_stop_ms=5, watchdog_register=100)


class WorkflowTests(unittest.TestCase):
    def setUp(self):
        FakeSerial.instances.clear()
        FakeSerial.timeout_value = 100
        FakeSerial.fail_motion = False
        FakeSerial.missing_stop_ack = False
    def test_exact_driver_encoding_three_models(self):
        for key in ('11', '12', '33'):
            spec = motor_spec(key)
            serial = FakeSerial()
            ctrl = MotorControl(serial)
            motor = Motor(getattr(DM_Motor_Type, spec['actuator']), spec['tx_id'], spec['rx_id'])
            ctrl.addMotor(motor)
            for q in (-.123, 0., .123):
                ctrl.controlMIT(motor, .5, .018, q, 0., 0., recv_now=False)
                self.assertEqual(serial.writes[-1][21:29], encode_mit(q, .5, .018, spec))
    def test_full_probe_and_fault_stop(self):
        for fail in (False, True):
            FakeSerial.fail_motion = fail
            spec = motor_spec('12')
            trial = design(spec, 'S', 'probe', 500)
            clock = Clock()
            with tempfile.TemporaryDirectory() as temp:
                root = Path(temp)
                import yaml
                (root/'safety.yaml').write_text(yaml.safe_dump(safety(spec)))
                with patch.dict(sys.modules, serial=types.SimpleNamespace(Serial=FakeSerial)), \
                     patch('hardware.time.monotonic', clock.monotonic), \
                     patch('hardware.time.sleep', clock.sleep), patch('builtins.input', return_value='RUN 12 S probe'), \
                     patch('builtins.print'):
                    data, meta = hardware.collect(spec, trial, root/'safety.yaml', '/fake', root/'run', metadata(spec, trial, 'hardware'))
                self.assertEqual(meta['status'], 'aborted' if fail else 'completed', meta.get('failure'))
                self.assertTrue(meta['stop_disable_confirmed'])
                self.assertFalse(FakeSerial.instances[-1].is_open)
                self.assertTrue(any(x[21:29] == bytes([255]*7+[0xFD]) for x in FakeSerial.instances[-1].writes))
                self.assertTrue((root/'run/serial.jsonl').stat().st_size > 0)
                self.assertFalse(quality(data, meta)['eligible'])  # probe is always excluded
                if not fail:
                    self.assertGreater(len(data['t_rx']), 1000)
                    self.assertTrue(np.all(np.diff(data['t_rx']) > 0))
    def test_missing_disable_feedback_marks_aborted(self):
        FakeSerial.missing_stop_ack = True
        spec = motor_spec('12')
        trial = design(spec, 'S', 'probe', 500)
        clock = Clock()
        with tempfile.TemporaryDirectory() as temp:
            import yaml
            root = Path(temp)
            (root/'safety.yaml').write_text(yaml.safe_dump(safety(spec)))
            with patch.dict(sys.modules, serial=types.SimpleNamespace(Serial=FakeSerial)), \
                 patch('hardware.time.monotonic', clock.monotonic), \
                 patch('hardware.time.sleep', clock.sleep), patch('builtins.input', return_value='RUN 12 S probe'), \
                 patch('builtins.print'):
                _, meta = hardware.collect(spec, trial, root/'safety.yaml', '/fake', root/'run', metadata(spec, trial, 'hardware'))
            self.assertEqual(meta['status'], 'aborted')
            self.assertFalse(meta['stop_disable_confirmed'])
            self.assertIn('失能', meta['failure'])

    def test_chirp_known_phase_windows(self):
        from identify import Trial, priors
        from report import frequency_response
        spec = motor_spec('12')
        tr = design(spec, 'B', 'L', 500)
        t, u = tr['t'], tr['q']
        e = Trial('DM4310', 'fit', 'B', t, t, u, t*0, t*0, tr['kp'], tr['kd'], 0., 0.)
        q, v = e.sim(*priors('DM4310')[1], 3)
        data = dict(t_tx=t, t_rx=t, q_des=u, q=q, dq=v)
        rows = frequency_response(data, metadata(spec, tr, 'synthetic'), {'fitted': (q,v)}, spec)
        self.assertGreater(len(rows), 3)
        self.assertLess(max(abs(r['phase_error_deg']) for r in rows), 1e-9)
        self.assertLess(max(abs(r['gain_error_dB']) for r in rows), 1e-9)

    def test_report_exports_fitted_only_validation_metric(self):
        from report import plots
        result = dict(effective_J_total=.002, effective_b=.03, delay_ms=3, review_notes=[],
                      solutions=[dict(delay_ms=i, score=abs(i-3)+.01) for i in range(5)],
                      trials=[dict(file='test.npz', group='V', split='test',
                                   raw=dict(q_rmse_rad=.01), N2=dict(q_rmse_rad=.005),
                                   Jonly=dict(q_rmse_rad=.004),
                                   fitted=dict(q_rmse_rad=.001, q_nrmse_actual_pp=.01))])
        with tempfile.TemporaryDirectory() as temp:
            p = plots(Path(temp), [], result)
            self.assertTrue(p.exists())
            text = (Path(temp)/'validation.csv').read_text()
            self.assertIn('q_nrmse_actual_pp', text.splitlines()[0])
            self.assertEqual(len(text.splitlines()), 5)

    def test_report_embeds_samples_and_frequency_without_external_assets(self):
        from report import plots
        t = np.array([0., .002, .004])
        data = dict(t_tx=t, t_rx=t+.0004, q_des=t, q=t, dq=t, tau=t, mos_C=t, rotor_C=t)
        meta = dict(source='synthetic', motor=motor_spec('left_hip_roll')['actuator'],
                    group='B', kind='L', split='fit')
        quality = dict(reasons=['</script><img src=x>'])
        frequency = [dict(file='B_L.npz', frequency_Hz=1.)]
        with tempfile.TemporaryDirectory() as temp:
            page = plots(Path(temp), [(data, meta, quality, {'fitted': (t*2, t)})],
                         frequency=frequency).read_text()
        self.assertNotIn('<img', page)
        self.assertNotIn('<script src=', page)
        bundle = json.JSONDecoder().raw_decode(page.split('id="payload">')[1])[0]
        self.assertEqual(bundle['frequency'], frequency)
        self.assertEqual(bundle['records'][0]['quality'], quality)
        channels = bundle['records'][0]['channels']
        self.assertEqual(channels['residual'], t.tolist())
        self.assertEqual(channels['tx_gap'], [2., 2.])
        self.assertTrue({'tau','mos_C','rotor_C','fitted_v','tracking'} <= channels.keys())

    def test_timeout_zero_blocks_before_enable(self):
        FakeSerial.timeout_value = 0
        spec = motor_spec('12')
        trial = design(spec, 'S', 'probe', 500)
        with tempfile.TemporaryDirectory() as temp:
            import yaml
            root = Path(temp)
            (root/'safety.yaml').write_text(yaml.safe_dump(safety(spec)))
            with patch.dict(sys.modules, serial=types.SimpleNamespace(Serial=FakeSerial)), \
                 patch('builtins.input', return_value='RUN 12 S probe'), patch('builtins.print'):
                _, meta = hardware.collect(spec, trial, root/'safety.yaml', '/fake', root/'run', metadata(spec, trial, 'hardware'))
            self.assertEqual(meta['status'], 'aborted')
            self.assertFalse(any(x[21:29] == bytes([255]*7+[0xFC]) for x in FakeSerial.instances[-1].writes))
    def test_every_parsed_frame_recorded(self):
        context = dict(epoch=0., phase='test', rx=[])
        with patch.dict(sys.modules, serial=types.SimpleNamespace(Serial=FakeSerial)):
            ctrl, motor = hardware.connect(motor_spec('12'), '/fake', io.StringIO(), context)
            ctrl.serial_.ser.status()
            ctrl.serial_.ser.status()
            self.assertEqual(ctrl.recv(), 2)
            self.assertEqual(len(context['rx']), 2)
    def test_quantized_probe_stays_inside_envelope(self):
        for key in ('11', '12', '33'):
            spec = motor_spec(key)
            trial = design(spec, 'S', 'probe', 500)
            caps = caps_for(spec, 'probe')
            for q0 in (-1.234, -.0001, 0., 1.234):
                for offset in trial['q']:
                    cmd = decode_mit(encode_mit(q0+offset, trial['kp'], trial['kd'], spec), spec)
                    command_guard(cmd, q0, 0., q0, caps)
    def test_unverified_safety_blocks_without_device_access(self):
        spec = motor_spec('12')
        with self.assertRaises(ValueError):
            verify_safety(ROOT/'safety.example.yaml', spec, design(spec, 'S', 'probe', 500))
        with self.assertRaises(ValueError):
            design(spec, 'B', 'H', 100)
    def test_real_firmware_id_overlap_collect_dm3507_and_dm4310(self):
        """Real Damiao firmware returns D[0] = (state << 4) | SlaveID (no 4-bit mask)."""
        for key in ('12', '33'):
            with self.subTest(motor=key):
                spec = motor_spec(key)
                lim = spec['mit_limits']

                class FirmwareSerial(FakeSerial):
                    def __init__(self, *args, **kwargs):
                        super().__init__(*args, **kwargs)
                        self.spec = spec
                    def status(self):
                        p = int((self.q+lim['p_max'])*65535/(2*lim['p_max']))
                        v, t = 2047, 2047
                        # Exact real Damiao firmware byte 0: (state << 4) | SlaveID
                        d0 = ((self.err << 4) | self.spec['tx_id']) & 0xFF
                        self.packet(bytes([d0, p >> 8, p & 255, v >> 4,
                                           ((v & 15) << 4) | (t >> 8), t & 255, 27, 24]))
                    def write(self, data):
                        data = bytes(data)
                        payload = data[21:29]
                        if data[13] == 255 and data[14] == 7 and payload[2] == 0x33:
                            self.writes.append(data)
                            rid = payload[3]
                            values = {7: spec['rx_id'], 8: spec['tx_id'], 10: 1,
                                      21: lim['p_max'], 22: lim['v_max'], 23: lim['t_max'],
                                      9: 0, 14: 808595511, 13: 1445998644, 15: 0,
                                      11: spec['bench_nominal']['viscous_coeff_motor'],
                                      12: spec['bench_nominal']['rotor_inertia_kgm2']}
                            import struct
                            raw = struct.pack('<I' if 7 <= rid <= 10 or 13 <= rid <= 16 else '<f', values[rid])
                            self.packet(bytes([spec['tx_id'], 0, 0x33, rid])+raw)
                            return len(data)
                        return super().write(data)

                trial = design(spec, 'S', 'probe', 500)
                clock = Clock()
                with tempfile.TemporaryDirectory() as temp:
                    import yaml
                    root = Path(temp)
                    s_cfg = dict(safety(spec), watchdog_register=0, allow_zero_timeout=True)
                    (root/'safety.yaml').write_text(yaml.safe_dump(s_cfg))
                    with patch.dict(sys.modules, serial=types.SimpleNamespace(Serial=FirmwareSerial)), \
                         patch('hardware.time.monotonic', clock.monotonic), \
                         patch('hardware.time.sleep', clock.sleep), \
                         patch('builtins.input', return_value=f"RUN {spec['tx_id']:02X} S probe"), \
                         patch('builtins.print'):
                        data, meta = hardware.collect(spec, trial, root/'safety.yaml', '/fake',
                                                      root/'run', metadata(spec, trial, 'hardware'))
                self.assertEqual(meta['status'], 'completed', meta.get('failure'))
                self.assertTrue(meta['stop_disable_confirmed'])
                self.assertTrue(quality(data, meta)['reviewable'], quality(data, meta))

    def test_quality_rejects_gaps_and_bad_timestamps(self):
        t = np.arange(0, 6, .002)
        spec = motor_spec('12')
        trial = design(spec, 'B', 'step', 500)
        m = metadata(spec, trial, 'synthetic')
        m['duration_s'] = t[-1]
        d = dict(t_tx=t, t_rx=t+.0005, q_des=t*0+.01, q=t*0, dq=t*0, kp=1., kd=.1, v_des=0., tau_ff=0.)
        self.assertTrue(quality(d, m)['eligible'])
        d['t_rx'] = d['t_rx'].copy()
        d['t_rx'][100:110] += .1
        self.assertFalse(quality(d, m)['eligible'])

    def test_dmcan_fd_dual_channel_inspect_scan_and_collect(self):
        """Dual-channel USB2CANFD (dmcan://0/ch0 & dmcan://0/ch1) end-to-end offline test."""
        from collections import deque
        import struct
        import yaml
        from dmcan_fd import RxCanFrame

        class FakeAdapter:
            def __init__(self, spec, channel, clock):
                self.spec = spec
                self.channel = channel
                self.clock = clock
                self.q = 0.0
                self.err = 0
                self.rx_q = deque()
                self.hw_ts = 1000
                self.closed = False

            def _push_status(self):
                lim = self.spec['mit_limits']
                p = int((self.q + lim['p_max']) * 65535 / (2 * lim['p_max']))
                v, t = 2047, 2047
                id_hi = (self.spec['tx_id'] >> 4) & 0xF
                st = (self.err | id_hi) & 0xF
                payload = bytes([
                    (st << 4) | (self.spec['tx_id'] & 0xF),
                    p >> 8, p & 255, v >> 4, ((v & 15) << 4) | (t >> 8), t & 255, 26, 25,
                ])
                self.hw_ts += 200
                self.rx_q.append(RxCanFrame(
                    channel=self.channel, can_id=self.spec['rx_id'],
                    data=payload, hw_timestamp_us=self.hw_ts, host_time_s=self.clock.monotonic(),
                ))

            def send_frame(self, channel, can_id, data):
                raw = bytes(data)
                if can_id == 0x7FF:
                    if raw[2] == 0x33:
                        rid = raw[3]
                        lim = self.spec['mit_limits']
                        vals = {
                            7: self.spec['rx_id'], 8: self.spec['tx_id'], 9: 100, 10: 1,
                            11: self.spec['bench_nominal']['viscous_coeff_motor'],
                            12: self.spec['bench_nominal']['rotor_inertia_kgm2'],
                            13: 1, 14: 1, 15: 1,
                            21: lim['p_max'], 22: lim['v_max'], 23: lim['t_max'],
                        }
                        packed = struct.pack('<I' if 7 <= rid <= 10 or 13 <= rid <= 16 else '<f', vals[rid])
                        self.hw_ts += 200
                        self.rx_q.append(RxCanFrame(
                            channel=self.channel, can_id=self.spec['rx_id'],
                            data=bytes([self.spec['tx_id'], 0, 0x33, rid]) + packed,
                            hw_timestamp_us=self.hw_ts, host_time_s=self.clock.monotonic(),
                        ))
                    elif raw[2] == 0xCC:
                        self._push_status()
                elif raw == bytes([0xFF] * 7 + [0xFC]):
                    self.err = 1
                    self._push_status()
                elif raw == bytes([0xFF] * 7 + [0xFD]):
                    self.err = 0
                    self._push_status()
                else:
                    c = decode_mit(raw, self.spec)
                    self.q += 0.15 * (c['q_des'] - self.q)
                    self._push_status()

            def send_batch(self, channel, frames):
                for can_id, data in frames:
                    self.send_frame(channel, can_id, data)

            def drain_rx(self):
                out = list(self.rx_q)
                self.rx_q.clear()
                return out

            def close(self):
                self.closed = True

        for key, uri, ch in (('11', 'dmcan://0/ch0', 0), ('33', 'dmcan://0/ch1', 1)):
            with self.subTest(motor=key, uri=uri):
                spec = motor_spec(key)
                trial = design(spec, 'S', 'probe', 500)
                clock = Clock()
                with tempfile.TemporaryDirectory() as temp:
                    root = Path(temp)
                    (root / 'safety.yaml').write_text(yaml.safe_dump(safety(spec)))
                    def _open_fake(_port, _bus_cfg):
                        return FakeAdapter(spec, ch, clock), ch
                    with patch('hardware._open_dmcan_adapter', side_effect=_open_fake), \
                         patch('hardware.time.monotonic', clock.monotonic), \
                         patch('hardware.time.sleep', clock.sleep), \
                         patch('dmcan_fd.dmcan_bus.time.monotonic', clock.monotonic), \
                         patch('dmcan_fd.dmcan_bus.time.sleep', clock.sleep), \
                         patch('builtins.input', return_value=f"RUN {spec['tx_id']:02X} S probe"), \
                         patch('builtins.print'):
                        scanned = hardware.scan_bus(uri, [spec])
                        self.assertTrue(scanned[0]['online'])
                        insp = hardware.inspect(spec, uri, root / 'inspect')
                        self.assertTrue(insp['status']['ok'])
                        data, meta = hardware.collect(
                            spec, trial, root / 'safety.yaml', uri,
                            root / 'run', metadata(spec, trial, 'hardware'),
                        )
                        raw_lines = [json.loads(line) for line in (root / 'run/serial.jsonl').read_text().splitlines()]
                        self.assertTrue(any('hw_timestamp_us' in r for r in raw_lines if r['direction'] == 'rx'))
                self.assertEqual(meta['status'], 'completed', meta.get('failure'))
                self.assertTrue(meta['stop_disable_confirmed'])
                self.assertNotIn('can_rx_timestamp', meta['missing_channels'])
                self.assertTrue(quality(data, meta)['reviewable'], quality(data, meta))


if __name__ == '__main__':
    unittest.main()
