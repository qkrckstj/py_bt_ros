"""One active response per robot; slots are distinct approach poses."""

def optimize(costs, tasks):
    import numpy as np
    from ortools.sat.python import cp_model
    from scipy.optimize import Bounds, LinearConstraint, milp

    robots = list(costs)
    keys = list(tasks)
    size = len(keys)
    # Integer counts followed by binary task activation flags.
    weights = [tasks[key]['priority'] for key in keys]
    budget = len(robots)
    rows = [([1] * size + [0] * size, budget)]
    for j, key in enumerate(keys):
        task = tasks[key]
        row = np.zeros(2 * size)
        row[j], row[size + j] = 1, -min(task['max_robots'], len(task['virtual_approach_poses']))
        rows.append((row, 0))
        row = np.zeros(2 * size)
        row[j], row[size + j] = -1, task['min_robots']
        rows.append((row, 0))
    while True:
        result = milp(
            [-1] * size + [-(budget + 1) * w for w in weights],
            integrality=np.ones(2 * size),
            bounds=Bounds(np.zeros(2 * size), [budget] * size + [1] * size),
            constraints=LinearConstraint([row for row, _ in rows], -np.inf,
                                         [limit for _, limit in rows]),
        )
        if not result.success:
            raise RuntimeError(result.message)
        counts = tuple(map(round, result.x[:size]))
        model = cp_model.CpModel()
        choices = {(robot, slot): model.NewBoolVar(f'{robot}_{slot}')
                   for robot in robots for slot in costs[robot]}
        for robot in robots:
            model.AddAtMostOne(var for (owner, _), var in choices.items() if owner == robot)
        for slot in {slot for _, slot in choices}:
            model.AddAtMostOne(var for (_, target), var in choices.items() if target == slot)
        for key, count in zip(keys, counts):
            model.Add(sum(var for (_, slot), var in choices.items() if slot[0] == key) == count)
        model.Minimize(sum(round(costs[r][s] * 1000) * v for (r, s), v in choices.items()))
        solver = cp_model.CpSolver()
        solver.parameters.num_search_workers = 1
        status = solver.Solve(model)
        if status in (cp_model.OPTIMAL, cp_model.FEASIBLE):
            return {r: s for (r, s), v in choices.items() if solver.Value(v)}, 0
        if status != cp_model.INFEASIBLE:
            raise RuntimeError(solver.StatusName(status))
        # Exclude this count vector using the Hall cut for the first deficient
        # subset of tasks, accounting for both robot and slot capacity.
        from itertools import combinations
        for length in range(1, size + 1):
            found = False
            for group in combinations(range(size), length):
                subset = {keys[j] for j in group}
                owners = {}
                def match(robot, seen):
                    for slot in costs[robot]:
                        if slot[0] not in subset or slot in seen:
                            continue
                        seen.add(slot)
                        if slot not in owners or match(owners[slot], seen):
                            owners[slot] = robot
                            return True
                    return False
                capacity = sum(match(robot, set()) for robot in robots)
                if sum(counts[j] for j in group) > capacity:
                    rows.append(([int(j in group) for j in range(size)] + [0] * size, capacity))
                    found = True
                    break
            if found:
                break
        else:
            raise RuntimeError('CP-SAT rejected counts without a matching capacity violation')


def auction(costs, tasks):
    """CBBA with singleton bundles and synchronous all-to-all consensus.

    The simulator hosts independent bidder states in one process. Incomplete
    teams release their robots and the remaining tasks are auctioned again.
    """
    available = set(costs)
    pending = set(tasks)
    assigned = {}
    messages = 0
    while available and pending:
        peers = sorted(available)
        # Auction an entire priority tier before lower-priority incidents.
        priority = max(tasks[key]['priority'] for key in pending)
        tier = {key for key in pending if tasks[key]['priority'] == priority}
        states = {robot: {} for robot in peers}
        while True:
            proposals = {}
            for robot, winners in states.items():
                if any(winner == robot for _, winner in winners.values()):
                    continue
                bids = [(cost, robot, slot) for slot, cost in costs[robot].items()
                        if slot[0] in tier and (cost, robot) < winners.get(slot, (float('inf'), ''))]
                if bids:
                    cost, _, slot = min(bids)
                    proposals[robot] = (slot, (cost, robot))
            if not proposals:
                break
            snapshots = {r: table.copy() for r, table in states.items()}
            for robot, (slot, bid) in proposals.items():
                snapshots[robot][slot] = bid
            for table in states.values():
                for peer_table in snapshots.values():
                    for slot, bid in peer_table.items():
                        if bid < table.get(slot, (float('inf'), '')):
                            table[slot] = bid
            messages += len(peers) * (len(peers) - 1)
        winners = states[peers[0]]
        teams = {key: sorted((bid, slot) for slot, bid in winners.items() if slot[0] == key)
                 for key in tier}
        complete = {key for key, team in teams.items() if len(team) >= tasks[key]['min_robots']}
        if complete:
            for key in sorted(complete):
                for (_, robot), slot in teams[key][:tasks[key]['max_robots']]:
                    assigned[robot] = slot
                    available.remove(robot)
            pending -= complete
        else:
            # Drop the least-filled team first, allowing fragmented bids to regroup.
            pending.remove(min(tier, key=lambda key: (len(teams[key]) / tasks[key]['min_robots'], key)))
    return assigned, messages
