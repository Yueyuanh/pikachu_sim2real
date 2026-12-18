"""Offline tests for the single-axis CUDA solver and web progress estimates."""
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from experiment import cfg, profile
from fit_progress import FitProgress
from identify import Trial, priors
import gpu_fit


class FitTests(unittest.TestCase):
    def test_gpu_matches_mujoco(self):
        if not gpu_fit.wp.is_cuda_available():
            self.skipTest('CUDA device required')
        grid = [0, 3, 12]
        for motor in cfg['motors']:
            trials = []
            for group, length in [('B', 622), ('P1', 673)]:
                kp, kd = profile(motor)['gains'][group]
                tx = np.arange(length) * .002
                rx = tx[1:] + .0003 + np.sin(tx[1:]*50)*.00005
                trials.append(Trial(motor, 'fit', group, tx, rx, .03*np.sin(tx*30),
                                    .01*np.cos(rx), .02*np.sin(rx), kp, kd, .0001, -.0002))
            x = np.log(priors(motor)[1])
            evaluate = gpu_fit.Residuals(trials, grid, gpu_fit.device())
            rows = evaluate([2, 0, 1], [x, x, x])
            for row, delay in zip(rows, [12, 0, 3]):
                with self.subTest(motor=motor, delay=delay):
                    expected = np.concatenate([e.residual(x, delay) for e in trials])
                    np.testing.assert_allclose(row, expected, rtol=0, atol=1e-10)

    def test_failed_kernel_releases_solvers(self):
        def fail(*args):
            raise RuntimeError('kernel failed')
        with self.assertRaisesRegex(RuntimeError, 'kernel failed'):
            gpu_fit._solve_batch(fail, np.zeros((3, 2)), (-1, 1), [0, 3, 12], 2, None, None)

    def test_progress_counts_validation_and_export(self):
        with patch('fit_progress.time.monotonic', return_value=0) as clock:
            p = FitProgress('cuda', list(range(13)), demo=True)
            self.assertIsNone(p.snapshot()['fit_status']['eta'])
            p.update('setup', 0, 3)
            for d in p.grid:
                p.candidate(d, abs(d-3))
            p.update('validate', 0, 12)
            clock.return_value = 6
            p.update('validate', 6, 12)
            status = p.snapshot()['fit_status']
            self.assertEqual(status['best']['delay'], 3)
            self.assertEqual(status['eta'], 8)
            clock.return_value = 7
            self.assertEqual(p.snapshot()['fit_status']['eta'], 7)
            p.update('export', 1, 1)
            self.assertLess(p.snapshot()['progress'], 1)
            p.update('done', 1, 1)
            self.assertEqual(p.snapshot()['progress'], 1)
            self.assertEqual(p.snapshot()['fit_status']['eta'], 0)
