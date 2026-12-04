from astar import astar, distances_from, get_neighbors, heuristic

STALL_LIMIT = 12      # turns without getting closer before a robot gives up its task
COOLDOWN_TURNS = 25   # turns before that robot may bid for the task again
MIN_SWAP_GAIN = 2     # moves a swap must save, so robots don't swap back and forth


def release_stalled_tasks(env):
    """Take tasks away from robots that are making no progress on them."""
    for i, task in enumerate(env.assignments):
        if task is not None and env.stalled[i] >= STALL_LIMIT:
            env.assignments[i] = None
            env.stalled[i] = 0
            env.cooldowns[(i, task)] = env.turn + COOLDOWN_TURNS
            env.tasks_released += 1


def cooling_down(env, robot_index, task):
    """True while a robot may not bid again for a task it gave up."""
    return env.cooldowns.get((robot_index, task), 0) > env.turn


def bid(env, robot_index, task):
    """A robot's bid for a task: the length of its A* path, or infinity if it cannot go."""
    if cooling_down(env, robot_index, task):
        return float("inf")
    path = astar(env.robots[robot_index], task, env.blocked_for(robot_index), env.grid_size)
    if path is None:
        return float("inf")
    return len(path) - 1


def bids_from_task(env, task):
    """Every robot's path length to the task (as bid() without cooldowns), from one
    breadth-first search outward from the task instead of one A* per robot."""
    if task in env.robots:
        return {env.robots.index(task): 0}   # standing on it, so it blocks everyone else
    if task in env.obstacles:
        return {}
    distance = distances_from(task, env.obstacles | set(env.robots), env.grid_size)
    bids = {}
    for i, cell in enumerate(env.robots):
        # A shortest path leaves the robot's cell through one of its free neighbours
        steps = [distance[n] for n in get_neighbors(cell, (), env.grid_size) if n in distance]
        if steps:
            bids[i] = 1 + min(steps)
    return bids


def cheapest_robot(env, task, robots):
    """The robot in `robots` with the lowest bid for the task (ties: lower number), or None."""
    if not robots:
        return None
    bids = bids_from_task(env, task)
    best_robot = None
    best_bid = float("inf")
    for i in robots:
        b = float("inf") if cooling_down(env, i, task) else bids.get(i, float("inf"))
        if b < best_bid:
            best_bid = b
            best_robot = i
    return best_robot


def run_auction(env, task):
    """The free robot with the lowest bid wins the task."""
    free = [i for i, current in enumerate(env.assignments) if current is None]
    return cheapest_robot(env, task, free)


def assign_task(env, task):
    winner = run_auction(env, task)
    if winner is not None:
        env.assignments[winner] = task
    return winner


def preempt_for_urgent_tasks(env):
    # Most urgent waiting tasks first
    for task in sorted(env.waiting_tasks(), key=env.priority_of, reverse=True):
        # Only busy robots on a LESS urgent task; free robots already had the normal auction
        candidates = [i for i, current in enumerate(env.assignments)
                      if current is not None and env.priority_of(current) < env.priority_of(task)]
        best_robot = cheapest_robot(env, task, candidates)
        if best_robot is not None:
            # The robot's old task is no longer assigned, so it is waiting again
            env.assignments[best_robot] = task


def swap_tasks(env):
    """Swap two robots' tasks when that shortens their trips in total."""
    working = [i for i, task in enumerate(env.assignments) if task is not None]
    cost = {}

    def trip(i, task):
        if (i, task) not in cost:
            cost[(i, task)] = bid(env, i, task)
        return cost[(i, task)]

    for x, a in enumerate(working):
        for b in working[x + 1:]:
            task_a, task_b = env.assignments[a], env.assignments[b]
            current = trip(a, task_a) + trip(b, task_b)
            # A robot is boxed in, so its trip length is unknown
            if current == float("inf"):
                continue
            # Manhattan distance never overestimates, so this rules out most pairs without A*
            lower_bound = (heuristic(env.robots[a], task_b)
                           + heuristic(env.robots[b], task_a))
            if lower_bound + MIN_SWAP_GAIN > current:
                continue
            if trip(a, task_b) + trip(b, task_a) + MIN_SWAP_GAIN <= current:
                env.assignments[a], env.assignments[b] = task_b, task_a
                env.tasks_swapped += 1


def assign_waiting_tasks(env):
    """One allocation round: release stuck tasks, auction, pre-empt, then swap."""
    release_stalled_tasks(env)
    for task in sorted(env.waiting_tasks(), key=env.priority_of, reverse=True):
        assign_task(env, task)
    preempt_for_urgent_tasks(env)
    swap_tasks(env)
