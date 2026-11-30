"""Independent process workers; commit at most one revalidated assignment per tick."""
import multiprocessing
from concurrent.futures import ProcessPoolExecutor
from webots_ros2_limo.exploration_hungarian import AsyncHungarian

class NoSupport:
    allow_support_jobs = False
    def __init__(self, team): self.team = team
    def __getattr__(self, key): return getattr(self.team, key)

class ParallelAssignment:
    def __init__(self, robots, pool=None):
        self.robots = tuple(robots)
        self.pool = pool or ProcessPoolExecutor(max_workers=len(robots)+1,
            mp_context=multiprocessing.get_context('spawn'))
        self.workers = {n: self.worker((n,)) for n in robots}
        self.support = self.worker(robots)
        self.cursor = 0
        self.diagnostics = {}
    def worker(self, names):
        worker = AsyncHungarian(names)
        worker.pool.shutdown(wait=False)
        worker.pool = self.pool
        return worker
    @property
    def future(self):
        return next((w.future for w in [self.support,*self.workers.values()]
                     if w.future is not None), None)
    def invalidate(self):
        for worker in [self.support,*self.workers.values()]: worker.invalidate()
    def close(self):
        self.invalidate()
        self.pool.shutdown(wait=False,cancel_futures=True)
    def snapshot(self):
        return {'method':'parallel_candidates_serial_hungarian_commit',
                'pending':self.future is not None,'robots':dict(self.diagnostics)}
    def step(self, team, idle):
        chosen = self.support.step(team,{})
        self.diagnostics.update(self.support.diagnostics)
        if chosen: return chosen
        order = self.robots[self.cursor:]+self.robots[:self.cursor]
        for name in order:
            worker = self.workers[name]
            chosen = worker.step(NoSupport(team),{name:idle[name]} if name in idle else {})
            self.diagnostics.update(worker.diagnostics)
            if chosen:
                self.cursor = (self.robots.index(name)+1)%len(self.robots)
                return chosen  # Team reserves this goal before next result is committed.
        return {}
