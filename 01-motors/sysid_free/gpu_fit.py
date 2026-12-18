"""CUDA residuals for the unloaded, single-axis implicitfast model only.

Each task is one (delay, parameter pair, trial). The model has one hinge,
unit gear, no gravity or contact, and total inertia J. Implicit damping gives
(J + h*(b+kd))*v_next = J*v + h*kp*(u-q), q_next = q + h*v_next.
Keep the reference CPU solver, bounds, TX hold, RX interpolation and scoring.
"""
from concurrent.futures import Future, ThreadPoolExecutor
from queue import SimpleQueue

import numpy as np
import warp as wp
from scipy.optimize import least_squares

from experiment import cfg

F64 = wp.float64


@wp.kernel
def _simulate(
    offsets: wp.array2d(dtype=wp.int32),
    params: wp.array2d(dtype=F64),
    inputs: wp.array2d(dtype=F64),
    samples: wp.array2d(dtype=F64),
    delay_ids: wp.array(dtype=wp.int32),
    candidates: wp.array2d(dtype=F64),
    h: F64,
    out: wp.array2d(dtype=F64),
):
    trial, row = wp.tid()
    start = offsets[trial, 0]
    first = offsets[trial, 1]
    n = offsets[trial, 2]
    kp = params[trial, 0]
    kd = params[trial, 1]
    q = params[trial, 2]
    v = F64(0.0)
    inertia = candidates[row, 0]
    denom = inertia + h * (kd + candidates[row, 1])
    a = inertia / denom
    c = h * kp / denom
    d = delay_ids[row]
    step = int(0)
    q_prev = q
    v_prev = v
    for i in range(first, first+n):
        end = int(samples[i, 0])
        while step < end:
            q_prev = q
            v_prev = v
            v = a * v + c * (inputs[d, start+step] - q)
            q = q + h * v
            step += 1
        alpha = samples[i, 1]
        qi = q_prev + (q-q_prev)*alpha
        vi = v_prev + (v-v_prev)*alpha
        out[row, first+i] = (qi-samples[i, 2])*params[trial, 3]
        out[row, first+i+n] = (vi-samples[i, 3])*params[trial, 4]


def device():
    wp.init()
    if not wp.is_cuda_available():
        raise RuntimeError('无法访问 NVIDIA GPU，请检查驱动，或在页面选择 CPU。')
    return wp.get_device('cuda:0')


class Residuals:
    def __init__(self, trials, grid, gpu):
        self.gpu = gpu
        self.h = cfg['fit']['dt_s']
        offsets, params, samples, commands = [], [], [], []
        start = first = 0
        for e in trials:
            n = len(e.ids)
            offsets.append((start, first, n))
            params.append((e.kp, e.kd, e.q[0], 1/(e.qscale*np.sqrt(n)), .3/(e.vscale*np.sqrt(n))))
            # Use the actual host TX and RX timestamps, including jitter and offsets.
            t = e.t[e.ids]
            end = np.searchsorted(e.ts, t).clip(1, len(e.grid))
            alpha = (t-e.ts[end-1])/self.h
            samples.append(np.column_stack((end, alpha, e.q[e.ids], e.dq[e.ids])))
            commands.append(np.stack([
                e.u[(np.searchsorted(e.tx, e.grid-d*.001+1e-11, side='right')-1).clip(0)]
                for d in grid]))
            start += len(e.grid)
            first += n
        self.inputs = [
            wp.array(np.asarray(offsets, dtype=np.int32), device=gpu),
            wp.array(np.asarray(params, dtype=np.float64), device=gpu),
            wp.array(np.concatenate(commands, axis=1), device=gpu),
            wp.array(np.concatenate(samples), device=gpu),
        ]
        self.shape = (len(trials), first*2)

    def __call__(self, ids, x):
        n = len(ids)
        indices = wp.array(np.asarray(ids, dtype=np.int32), device=self.gpu)
        pairs = wp.array(np.exp(x), dtype=F64, device=self.gpu)
        result = wp.empty((n, self.shape[1]), dtype=F64, device=self.gpu)
        wp.launch(_simulate, dim=(self.shape[0], n),
                  inputs=[*self.inputs, indices, pairs, self.h],
                  outputs=[result], device=self.gpu)
        values = result.numpy()
        if not np.isfinite(values).all():
            raise ValueError('GPU 回放出现无效值，请检查实验数据')
        return values


def _solve_batch(evaluate, starts, bounds, grid, count, progress, iteration):
    """Let independent SciPy solves request residuals in lockstep.

    Only the calling thread touches CUDA. Every active solver posts one
    request or a completion per round. Always release waiters on failure.
    """
    requests = SimpleQueue()

    def solve(i):
        def residual(x):
            response = Future()
            requests.put((i, x, response))
            return response.result()
        try:
            return least_squares(residual, starts[i], bounds=bounds, max_nfev=24)
        finally:
            requests.put((i, None, None))

    solutions = [None]*len(grid)
    with ThreadPoolExecutor(max_workers=len(grid)) as pool:
        jobs = [pool.submit(solve, i) for i in range(len(grid))]
        remaining = len(grid)
        rounds = 0
        failure = None
        while remaining:
            batch = []
            for _ in range(remaining):
                i, x, response = requests.get()
                if response is None:
                    remaining -= 1
                else:
                    batch.append((i, x, response))
            if not batch:
                break
            if failure is None:
                try:
                    rounds += 1
                    values = evaluate([i for i,_,_ in batch], [x for _,x,_ in batch])
                    iteration(rounds, len(grid)-remaining)
                except BaseException as exc:
                    failure = exc
            for row, (_, _, response) in enumerate(batch):
                if failure is None:
                    response.set_result(values[row])
                else:
                    response.set_exception(failure)
        for i, job in enumerate(jobs):
            sol = job.result()
            score = float(sol.fun@sol.fun/count)
            solutions[i] = (score, grid[i], sol.x)
            if progress:
                progress(grid[i], score)
    return solutions


def search(trials, grid, pri, bounds, progress, iteration):
    gpu = device()
    evaluate = Residuals(trials, grid, gpu)
    xs = np.log([pri[0], pri[1], [pri[1, 0], pri[0, 1]]])
    # Evaluate every prior for every delay once, then reuse its scores for
    # the per-delay starting point. Only training trials enter this function.
    scores = []
    for x in xs:
        residuals = evaluate(np.arange(len(grid)), np.tile(x, (len(grid), 1)))
        scores.append(np.sum(residuals**2, axis=1)/len(trials))
    baselines = []
    for x, row in zip(xs, scores):
        j = int(np.argmin(row))
        J, b = np.exp(x)
        baselines.append(dict(J=J, b=b, score=float(row[j]), delay_ms=grid[j]))
    starts = xs[np.argmin(scores, axis=0)]
    solutions = _solve_batch(evaluate, starts, bounds, grid, len(trials), progress, iteration)
    return baselines, solutions
