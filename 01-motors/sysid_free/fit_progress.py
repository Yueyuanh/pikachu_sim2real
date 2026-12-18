"""Wall time and work completed by the backend, independent of browser polling."""
import time


class FitProgress:
    # Fractions are estimates. Only a successfully exported report reaches 100%.
    names = {'simulate':'生成模拟数据', 'load':'检查数据', 'setup':'初始化求解器',
             'priors':'对比三套先验', 'search':'搜索延迟', 'validate':'MuJoCo 复核',
             'export':'生成报告', 'done':'拟合完成'}

    def __init__(self, backend, grid, demo=False):
        self.backend = backend
        self.grid = grid
        self.device = 'CUDA' if backend == 'cuda' else 'CPU'
        self.start = time.monotonic()
        self.stage = None
        self.candidates = 0
        self.best = None
        self.export_estimate = None
        self.validation_estimate = None
        self.update('simulate' if demo else 'load', 0, 3 if demo else 1)

    def candidate(self, delay, score):
        self.candidates += 1
        if self.best is None or score < self.best['score']:
            self.best = dict(delay=delay,score=score)

    def update(self, stage, done, total, detail=''):
        now = time.monotonic()
        if stage != self.stage:
            self.stage_start = now
        self.stage = stage
        self.done, self.total = done, total
        if stage == 'setup':
            # Cold estimates for a 5.5 s trace on this bench. Replace with
            # observed playback throughput after the first MuJoCo replay.
            self.validation_estimate = 4*total
            self.export_estimate = .7*total
        if stage == 'search' and detail:
            self.device = detail.split(' · 第')[0]
        self.detail = detail
        self.updated = now

    def snapshot(self):
        now = time.monotonic()
        elapsed = now-self.start
        ratio = self.done/self.total
        cpu = self.backend == 'cpu'
        intervals = {'simulate':(0, .04), 'load':(.04,.05), 'setup':(.05,.06),
                     'priors':(.06,.20), 'search':(.20,.94) if cpu else (.06,.12),
                     'validate':(.94,.98) if cpu else (.12,.87),
                     'export':(.98,.995) if cpu else (.87,.995), 'done':(1,1)}
        lo,hi = intervals[self.stage]
        eta = None
        runtime = self.updated-self.stage_start
        since_update = now-self.updated
        if self.stage == 'priors' and ratio:
            # Estimate CPU work until actual per-delay timings are available.
            eta = runtime/ratio*(1-ratio+5) + self.validation_estimate+self.export_estimate
        elif self.stage == 'search' and (ratio or not cpu):
            eta = ((runtime/ratio*(1-ratio)) if ratio else 1) + self.validation_estimate+self.export_estimate
        elif self.stage == 'validate':
            replay = runtime/ratio if ratio else self.validation_estimate
            eta = replay*(1-ratio)+self.export_estimate
        elif self.stage == 'export':
            eta = self.export_estimate
        elif self.stage == 'done':
            eta = 0
        if eta is not None and self.stage != 'done':
            eta = max(1, round(eta-since_update))
        return dict(phase=self.names[self.stage], progress=lo+(hi-lo)*ratio,
                    fit_status=dict(elapsed=round(elapsed,1), eta=eta, device=self.device,
                        backend=self.backend, candidates=self.candidates, best=self.best,
                        grid_size=len(self.grid), low=min(self.grid), high=max(self.grid),
                        stage=self.stage, done=self.done, total=self.total, detail=self.detail))
