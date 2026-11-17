from astar import astar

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


def bid(env, robot_index, task):
    """A robot's bid for a task: the length of its A* path, or infinity if it cannot go."""
    if env.cooldowns.get((robot_index, task), 0) > env.turn:
        return float("inf")
    path = astar(env.robots[robot_index], task, env.blocked_for(robot_index), env.grid_size)
    if path is None:
        return float("inf")
    return len(path) - 1


def run_auction(env, task):
    """The free robot with the lowest bid wins the task."""
    best_robot = None
    best_bid = float("inf")

    for i in range(len(env.robots)):
        if env.assignments[i] is not None:
            continue
        b = bid(env, i, task)
        if b < best_bid:
            best_bid = b
            best_robot = i

    return best_robot


def assign_task(env, task):
    winner = run_auction(env, task)
    if winner is not None:
        env.assignments[winner] = task
    return winner


def preempt_for_urgent_tasks(env):
    # Most urgent waiting tasks first
    for task in sorted(env.waiting_tasks(), key=env.priority_of, reverse=True):
        best_robot = None
        best_bid = float("inf")

        for i in range(len(env.robots)):
            current = env.assignments[i]

            # A free robot was already offered this task by the normal auction
            if current is None:
                continue

            # Only take a robot away from a LESS urgent task
            if env.priority_of(current) >= env.priority_of(task):
                continue

            b = bid(env, i, task)
            if b < best_bid:
                best_bid = b
                best_robot = i

        if best_robot is not None:
            # The robot's old task is no longer assigned, so it is waiting again
            env.assignments[best_robot] = task


def manhattan(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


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
            lower_bound = (manhattan(env.robots[a], task_b)
                           + manhattan(env.robots[b], task_a))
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
