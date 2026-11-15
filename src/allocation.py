from astar import astar, distances_from

# A working robot that has not got any closer to its task for this many
# turns gives the task up ...
STALL_LIMIT = 12
# ... and may not bid for that task again for this many turns.
COOLDOWN_TURNS = 25


def on_cooldown(env, robot_index, task):
    return env.cooldowns.get((robot_index, task), 0) > env.turn


def release_stalled_tasks(env):
    """Free robots that are making no progress on their task, e.g. waiting
    for an obstacle that keeps sweeping the task cell, dithering back and forth
    beside it, or blocked head-on by another robot.
    The task goes back to waiting so another robot can try it."""
    for i, task in enumerate(env.assignments):
        if task is not None and env.stalled[i] >= STALL_LIMIT:
            env.assignments[i] = None
            env.stalled[i] = 0
            env.cooldowns[(i, task)] = env.turn + COOLDOWN_TURNS
            env.tasks_released += 1


def bid(env, robot_index, task, distance_maps=None, stats=None):
    if on_cooldown(env, robot_index, task):
        return float("inf")
    if distance_maps is not None:
        if robot_index not in distance_maps:
            distance_maps[robot_index] = distances_from(
                env.robots[robot_index], env.blocked_for(robot_index), env.grid_size
            )
            if stats is not None:
                stats["distance_maps"] = stats.get("distance_maps", 0) + 1
        return distance_maps[robot_index].get(task, float("inf"))

    if stats is not None:
        stats["astar_bids"] = stats.get("astar_bids", 0) + 1
    path = astar(env.robots[robot_index], task, env.blocked_for(robot_index), env.grid_size)

    if path is None:
        return float("inf")

    return len(path) - 1


def run_auction(env, task, distance_maps=None, stats=None):
    best_robot = None
    best_bid = float("inf")

    for i in range(len(env.robots)):
        if env.assignments[i] is not None:
            continue
        b = bid(env, i, task, distance_maps, stats)
        if b < best_bid:
            best_bid = b
            best_robot = i

    return best_robot


def assign_task(env, task, distance_maps=None, stats=None):
    winner = run_auction(env, task, distance_maps, stats)
    if winner is not None:
        env.assignments[winner] = task
    return winner


def preempt_for_urgent_tasks(env, distance_maps=None, stats=None):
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

            b = bid(env, i, task, distance_maps, stats)
            if b < best_bid:
                best_bid = b
                best_robot = i

        if best_robot is not None:
            # The robot's old task is no longer assigned, so it is waiting again
            env.assignments[best_robot] = task


def assign_waiting_tasks(env, method="astar", stats=None):
    if method not in {"astar", "distance_map"}:
        raise ValueError("method must be 'astar' or 'distance_map'")
    distance_maps = {} if method == "distance_map" else None
    release_stalled_tasks(env)
    waiting = env.waiting_tasks()
    waiting = sorted(waiting, key=env.priority_of, reverse=True)
    for task in waiting:
        assign_task(env, task, distance_maps, stats)

    preempt_for_urgent_tasks(env, distance_maps, stats)
