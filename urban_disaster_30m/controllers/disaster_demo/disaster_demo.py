"""Run the same allocation experiment in Webots or in the offline grid model."""
import argparse
import json
import math
from pathlib import Path
from time import perf_counter

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

from allocation import auction, optimize

ROOT = Path(__file__).resolve().parents[2]
CELL = 0.05
ORIGIN = -15.0
SPEED = 0.35


class Grid:
    def __init__(self):
        image = np.asarray(Image.open(ROOT / 'maps/disaster_static.pgm'))[::-1]
        free = distance_transform_edt(image > 200) * CELL >= 0.24
        self.height, self.width = free.shape
        ids = np.arange(free.size).reshape(free.shape)
        edges = []
        for start, end, valid in (
            (ids[:, :-1], ids[:, 1:], free[:, :-1] & free[:, 1:]),
            (ids[:-1, :], ids[1:, :], free[:-1, :] & free[1:, :]),
        ):
            edges.append((start[valid], end[valid]))
        a, b = np.concatenate([e[0] for e in edges]), np.concatenate([e[1] for e in edges])
        self.graph = coo_matrix((np.ones(len(a)), (a, b)), shape=(free.size, free.size)).tocsr()

    def index(self, point):
        x, y = (math.floor((c - ORIGIN) / CELL) for c in point[:2])
        if 0 <= x < self.width and 0 <= y < self.height:
            return y * self.width + x
        raise ValueError(f'Point outside static map: {point}')

    def point(self, index):
        y, x = divmod(index, self.width)
        return (ORIGIN + (x + .5) * CELL, ORIGIN + (y + .5) * CELL)

    def routes(self, robots, tasks):
        costs, paths = {}, {}
        slots = {(task_id, number): pose for task_id, task in tasks.items()
                 for number, pose in enumerate(task['virtual_approach_poses'])}
        for robot, pose in robots.items():
            source = self.index(pose)
            dist, prev = dijkstra(self.graph, directed=False, indices=source,
                                  return_predecessors=True)
            costs[robot] = {}
            for slot, target in slots.items():
                dest = self.index(target)
                if not np.isfinite(dist[dest]):
                    continue
                chain = [dest]
                while chain[-1] != source:
                    chain.append(int(prev[chain[-1]]))
                route = [tuple(pose[:2]), *(self.point(i) for i in reversed(chain)), tuple(target[:2])]
                length = sum(math.dist(a, b) for a, b in zip(route, route[1:]))
                costs[robot][slot] = length
                paths[robot, slot] = route
        return costs, paths


def prepare_routes(routes):
    return {robot: (np.array(route), np.array([0, *np.cumsum(
        [math.dist(a, b) for a, b in zip(route, route[1:])])]))
        for robot, route in routes.items()}


def animate(sim, nodes, routes, duration):
    if sim is None:
        return
    paths = prepare_routes(routes)
    tick = int(sim.getBasicTimeStep()) * 10
    start = sim.getTime()
    while True:
        elapsed = sim.getTime() - start
        for robot, (points, distances) in paths.items():
            travel = min(elapsed * SPEED, distances[-1])
            x = float(np.interp(travel, distances, points[:, 0]))
            y = float(np.interp(travel, distances, points[:, 1]))
            pos, rot = nodes[robot]
            old_x, old_y, z = pos.getSFVec3f()
            if math.hypot(x - old_x, y - old_y) > 1e-8:
                rot.setSFRotation([0, 0, 1, math.atan2(y-old_y, x-old_x)])
                pos.setSFVec3f([x, y, z])
        if elapsed + 1e-8 >= duration:
            return
        if sim.step(tick) == -1:
            raise SystemExit(1)


def run(method, sim=None, unavailable=None):
    scenario = json.loads((ROOT / 'scenario.json').read_text())
    robots = {r['id']: r['initial_pose'] for r in scenario['robots'] if r['kind'] == 'virtual'}
    nodes = {}
    if sim is not None:
        for robot in robots:
            node = sim.getFromDef(f'LIMO_{robot.removeprefix("robot")}')
            nodes[robot] = (node.getField('translation'), node.getField('rotation'))
    if unavailable:
        robots.pop(unavailable)
    tasks = {task['id']: {'priority': 3, **task} for task in scenario['tasks']}
    grid = Grid()
    batches = []
    completed = []
    allocate = optimize if method == 'milp-cpsat' else auction
    while tasks:
        costs, paths = grid.routes(robots, tasks)
        start = perf_counter()
        assignment, messages = allocate(costs, tasks)
        compute_ms = (perf_counter() - start) * 1000
        if not assignment:
            break
        job_ids = sorted({key for key, _ in assignment.values()})
        groups = {key: [robot for robot, slot in assignment.items() if slot[0] == key]
                  for key in job_ids}
        durations = {
            key: max(costs[robot][assignment[robot]] / SPEED for robot in group)
            + tasks[key]['baseline_seconds'] for key, group in groups.items()
        }
        routes = {robot: paths[robot, slot] for robot, slot in assignment.items()}
        duration = max(durations.values())
        distance = sum(costs[robot][slot] for robot, slot in assignment.items())
        batches.append(dict(assignment=assignment, distance_m=distance,
                            duration_s=duration, allocation_ms=compute_ms,
                            messages=messages))
        print(f'Round {len(batches)}: {assignment}', flush=True)
        animate(sim, nodes, routes, duration)
        for robot, (key, slot) in assignment.items():
            robots[robot] = tasks[key]['virtual_approach_poses'][slot]
        for key in job_ids:
            completed.append(key)
            del tasks[key]
    return dict(method=method, execution='webots' if sim is not None else 'offline',
                unavailable=unavailable, completed=completed, remaining=list(tasks),
                rounds=batches, distance_m=sum(b['distance_m'] for b in batches),
                duration_s=sum(b['duration_s'] for b in batches),
                allocation_ms=sum(b['allocation_ms'] for b in batches),
                messages=sum(b['messages'] for b in batches))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('method', choices=('milp-cpsat', 'cbba'))
    parser.add_argument('--offline', action='store_true')
    parser.add_argument('--unavailable', choices=[f'robot{i}' for i in range(2, 7)])
    args = parser.parse_args()
    sim = None
    if not args.offline:
        from controller import Supervisor
        sim = Supervisor()
    result = run(args.method, sim, args.unavailable)
    print('RESULT', json.dumps(result), flush=True)
    if sim is not None:
        sim.step(int(sim.getBasicTimeStep()) * 10)
        sim.simulationQuit(0 if not result['remaining'] else 1)


if __name__ == '__main__':
    main()
