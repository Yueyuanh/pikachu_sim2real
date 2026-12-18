"""Single-page developer web bench tests. All serial traffic goes to FakeSerial."""
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from test_workflow import Clock, FakeSerial, safety
import hardware
from experiment import design, motor_spec, write_json
from run import metadata
from workbench import (API_REV, Bench, LEASE_TIMEOUT, capture, catalog, check_lease,
                       experiment_matrix, ports, prerequisites, scan_bench_motors)


def fake_capture(*args):
    with patch('workbench.adapter', return_value={'device': '/fake'}), patch('serial.Serial', FakeSerial):
        capture(*args)


class WebTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.base = Path(tmp.name)
        self.b = Bench(allow_motion=True, base=self.base)
        self.spec = motor_spec('left_hip_roll')
        FakeSerial.instances.clear()
        FakeSerial.timeout_value = 100
        FakeSerial.fail_motion = FakeSerial.missing_stop_ack = False

    def act(self, op, **args):
        self.b.action(dict(op=op, version=self.b.version, **args))

    def test_catalog_and_port_filter(self):
        for m in catalog():
            spec = motor_spec(m['name'])
            self.assertEqual(int(m['tx'], 16), spec['tx_id'])
            self.assertEqual(m['limits'], spec['mit_limits'])
        self.assertEqual(len([m for m in catalog() if m['bench']]), 3)
        usb = SimpleNamespace(device='/fake', description='test', vid=0x2e88, pid=0x4603,
                              location='L', serial_number='N')
        fake_dmcan = [dict(device='dmcan://0/ch0', backend='dmcan_fd', adapter='USB2CANFD_D',
                           channel=0, description='DaMiao USB2CANFD_D CH0', usb='34b7:6632',
                           usable=True, access=True, alias='can_lower', location='', serial='')]
        with patch('workbench.enumerate_dmcan_channels', return_value=fake_dmcan), \
                patch('workbench.list_ports.comports', return_value=[usb]), \
                patch('os.access', return_value=True):
            listed = ports()
            self.assertEqual(listed[0]['device'], 'dmcan://0/ch0')
            self.assertTrue(listed[0]['usable'])
            self.assertTrue(listed[1]['usable'])
            usb.pid = 0
            self.assertFalse(ports()[1]['usable'])

    def test_single_page_synthetic_run_and_stop(self):
        with patch('serial.Serial', side_effect=AssertionError('unexpected serial access')):
            self.assertEqual(self.b.snapshot()['api_rev'], API_REV)
            self.act('select', motor=self.spec['name'], mode='synthetic')
            self.act('plan', group='B', kind='step', rate=500)
            v = self.b.version
            self.act('stop')
            with self.assertRaises(ValueError):
                self.b.action(dict(op='run', version=v, owner='late'))
            with self.assertRaises(ValueError):
                self.act('approve')
            self.act('run', owner='test')
            with self.assertRaises(ValueError):
                self.act('reset')
            self.act('stop')
            self.b.worker.join(5)
            self.assertFalse(self.b.state['busy'])
            self.assertIsNone(self.b.state['review'])
            self.assertIn('停止', self.b.state['error'])

    def test_matrix_matches_manifest(self):
        import csv
        from collections import Counter
        with (Path(__file__).parents[1] / 'Damiao_SysID_kit/manifest.csv').open() as f:
            expected = Counter((x['motor'], x['group'], x['kind'], x['split']) for x in csv.DictReader(f))
        actual = {(m, x['group'], x['kind'], x['split']): x['repetitions']
                  for m in {j['actuator'] for j in catalog()} for x in experiment_matrix(m)}
        self.assertEqual(actual, expected)

    def test_prior_bands_and_probes(self):
        m = self.spec['actuator']
        self.assertIn(('S', 'probe'), prerequisites('B', 'step', {}, m, fast_mode=False))
        self.assertIn(('D1', 'probe'), prerequisites('D1', 'step', {}, m, fast_mode=False))
        self.assertIn(('B', 'L'), prerequisites('B', 'M', {}, m, fast_mode=False))
        self.assertIn(('P1', 'M'), prerequisites('P1', 'H', {}, m, fast_mode=False))

    def test_only_owner_can_renew(self):
        self.b.owner = 'controller'
        self.b.heartbeat = SimpleNamespace(value=time.monotonic() - (LEASE_TIMEOUT + 0.5))
        self.b.state['busy'] = 'capture'
        stopped = SimpleNamespace(value=0)
        self.b.snapshot('other')
        with self.assertRaises(RuntimeError):
            check_lease(stopped, self.b.heartbeat)
        self.b.snapshot('controller')
        with self.assertRaises(RuntimeError):
            check_lease(stopped, self.b.heartbeat)
        self.b.heartbeat.value = time.monotonic() - .1
        self.b.snapshot('controller')
        check_lease(stopped, self.b.heartbeat)
        stopped.value = 1
        with self.assertRaises(RuntimeError):
            check_lease(stopped, self.b.heartbeat)

    def test_id_overlap_allowed_and_real_fault_detected(self):
        """Real Pikachu motors (0x11, 0x12, 0x33) OR tx_id>>4 into data[0] high nibble."""
        class OverlapSerial(FakeSerial):
            tx_key = '12'
            fault_code = 0

            def __init__(self, *args, **kwargs):
                super().__init__(*args, **kwargs)
                self.spec = motor_spec(self.tx_key)

            def status(self):
                id_hi = (self.spec['tx_id'] >> 4) & 0xF
                self.err = self.fault_code if self.fault_code else (self.err | id_hi)
                super().status()

        with patch('workbench.adapter', return_value={'device': '/fake'}), patch('serial.Serial', OverlapSerial):
            for key, expected_err in (('11', 1), ('12', 1), ('33', 3)):
                with self.subTest(motor=key):
                    OverlapSerial.tx_key = key
                    OverlapSerial.fault_code = 0
                    spec = motor_spec(key)
                    self.act('select', motor=spec['name'], mode='hardware', port='/fake')
                    self.b.worker.join(3)
                    state = self.b.snapshot()
                    self.assertFalse(state['error'])
                    self.assertIsNotNone(state['inspection'])
                    self.assertEqual(state['inspection']['err'], expected_err)
                    self.assertTrue(state['inspection']['status']['ok'])
            # Real hardware fault (0xA >= 8) is clearly flagged & rejected by hardware preflight
            OverlapSerial.tx_key = '12'
            OverlapSerial.fault_code = 0xA
            self.act('select', motor=self.spec['name'], mode='hardware', port='/fake', new_session=True)
            self.b.worker.join(3)
            state = self.b.snapshot()
            self.assertTrue(state['inspection']['status']['fault'])
            import io
            ctrl, motor = hardware.connect(self.spec, '/fake', io.StringIO(),
                                           dict(epoch=time.monotonic(), phase='preflight', rx=[]))
            try:
                with self.assertRaisesRegex(RuntimeError, '运动已锁定'):
                    hardware.read_baseline(ctrl, motor, self.spec)
            finally:
                ctrl.close()

    def test_readonly_mode_blocks_motion(self):
        ro = Bench(allow_motion=False, base=self.base, strict_readonly=True)
        with patch('workbench.adapter', return_value={'device': '/fake'}), patch('serial.Serial', FakeSerial):
            ro.action(dict(op='select', version=ro.version, motor=self.spec['name'], mode='hardware', port='/fake'))
            ro.worker.join(3)
            with self.assertRaisesRegex(ValueError, '只读'):
                ro.action(dict(op='run', version=ro.version, owner='dev'))

    def test_disable_clear_fault_and_scan(self):
        with patch('workbench.adapter', return_value={'device': '/fake'}), patch('serial.Serial', FakeSerial):
            scan = scan_bench_motors('/fake')
            self.assertEqual(len(scan['motors']), 3)
            m12 = next(m for m in scan['motors'] if m['tx'] == '12')
            self.assertTrue(m12['online'])
            self.act('select', motor=self.spec['name'], mode='hardware', port='/fake')
            self.b.worker.join(3)
            self.act('disable_motor')
            self.b.worker.join(3)
            self.assertIn('失能', self.b.state['notice'])
            self.assertTrue(any(w[21:29] == b'\xff' * 7 + b'\xfd' for w in FakeSerial.instances[-1].writes))
            self.act('clear_fault')
            self.b.worker.join(3)
            self.assertIn('清除故障', self.b.state['notice'])
            self.assertTrue(any(w[21:29] == b'\xff' * 7 + b'\xfb' for w in FakeSerial.instances[-1].writes))

    def test_monitor_only_reads(self):
        with patch('workbench.adapter', return_value={'device': '/fake'}), patch('serial.Serial', FakeSerial):
            self.act('select', motor=self.spec['name'], mode='hardware', port='/fake')
            self.b.worker.join(3)
            self.act('monitor')
            deadline = time.monotonic() + 4
            while time.monotonic() < deadline and len(self.b.points) < 2:
                time.sleep(.02)
            self.act('stop')
            self.b.worker.join(3)
            self.assertGreaterEqual(len(self.b.points), 2)
            self.assertTrue(all(x[13:15] == bytes([255, 7]) and x[23] in (0x33, 0xcc)
                                for x in FakeSerial.instances[-1].writes))
            self.assertFalse(FakeSerial.instances[-1].is_open)

    def test_no_reply_message(self):
        with patch('workbench.adapter', return_value={'device': '/fake'}), patch('serial.Serial', FakeSerial), \
             patch.object(FakeSerial, 'packet', lambda *_: None):
            self.act('select', motor=self.spec['name'], mode='hardware', port='/fake')
            self.b.worker.join(3)
            self.assertIn('未回复 CTRL_MODE', self.b.state['error'])
            self.assertIsNone(self.b.state['inspection'])

    def test_stop_crosses_process_boundary_and_keeps_session(self):
        FakeSerial.timeout_value = 0  # Zero timeout works seamlessly in developer mode!
        with patch('workbench.adapter', return_value={'device': '/fake'}), patch('serial.Serial', FakeSerial), \
             patch('workbench.capture', fake_capture):
            self.act('select', motor=self.spec['name'], mode='hardware', port='/fake')
            self.b.worker.join(3)
            self.act('plan', group='B', kind='step', rate=500)
            self.act('run', owner='controller')
            deadline = time.monotonic() + 8
            while time.monotonic() < deadline:
                status = self.b.snapshot('controller')
                if status['points'] or not status['busy']:
                    break
                time.sleep(.02)
            self.act('stop')
            self.b.worker.join(5)
            self.assertTrue(status['points'], self.b.state['error'])
            self.assertFalse(self.b.state['busy'])
            self.assertIn('已确认失能', self.b.state['error'])
            self.assertIsNotNone(self.b.state['inspection'])
            self.assertIsNone(self.b.state['review'])

    def capture(self, stop_at, expected=None):
        path = self.base / 'safety.json'
        write_json(path, safety(self.spec))
        clock = Clock()
        samples = []

        def check():
            if FakeSerial.instances and len(samples) >= stop_at:
                raise RuntimeError('急停')

        trial = design(self.spec, 'S', 'probe', 500)
        with patch('serial.Serial', FakeSerial), patch('hardware.time.monotonic', clock.monotonic), \
             patch('hardware.time.sleep', clock.sleep), patch('builtins.print'):
            _, meta = hardware.collect(self.spec, trial, path, '/fake', self.base / 'record',
                                       metadata(self.spec, trial, 'hardware'),
                                       confirmation=f"RUN {self.spec['tx_id']:02X} S probe",
                                       check_stop=check, expected_registers=expected, publish=samples.append)
        self.assertFalse(FakeSerial.instances[-1].is_open)
        self.assertEqual(meta['status'], 'aborted')
        return meta, samples

    def test_stop_during_capture(self):
        meta, samples = self.capture(65)
        self.assertTrue(meta['stop_disable_confirmed'])
        self.assertIn('急停', meta['failure'])
        self.assertGreater(samples[-1][0], 0)
        self.assertTrue(all(frame[21:29] == b'\xff' * 7 + b'\xfd'
                            for frame in FakeSerial.instances[-1].writes[-3:]))

    def test_stop_before_enable(self):
        meta, _ = self.capture(0)
        self.assertFalse(meta['enable_attempted'])

    def test_replaced_device(self):
        meta, _ = self.capture(0, {'SN': 'different'})
        self.assertIn('寄存器', meta['failure'])
        self.assertFalse(meta['enable_attempted'])
