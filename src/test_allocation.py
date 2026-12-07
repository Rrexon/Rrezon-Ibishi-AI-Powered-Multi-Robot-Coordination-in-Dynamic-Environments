from allocation import (COOLDOWN_TURNS, STALL_LIMIT, assign_waiting_tasks,
                        bids_from_task, run_auction, swap_tasks)
from astar import astar
from environment import Environment
from navigation import plan_actions
from scenarios import make_world


# ---------- auction ----------

def test_closest_robot_wins_the_auction():
    env = Environment(20, set(), [(0, 0), (0, 10)], [])
    assert run_auction(env, (0, 8)) == 1


def test_busy_robot_does_not_bid():
    env = Environment(20, set(), [(0, 0), (0, 10)], [])
    env.assignments[1] = (5, 5)
    assert run_auction(env, (0, 8)) == 0


def test_unreachable_task_is_never_assigned():
    env = Environment(20, {(0, 1), (1, 0)}, [(0, 0)], [(5, 5)])
    assert run_auction(env, (5, 5)) is None
    assign_waiting_tasks(env)
    assert env.assignments == [None]
    assert env.waiting_tasks() == [(5, 5)]


def test_one_search_from_the_task_gives_every_robot_its_a_star_bid():
    for seed in range(15):
        env = make_world("hard", seed)        # crowded, so robots often block each other
        for _ in range(40):
            under_obstacle = env.moving_obstacles[0][0]   # a blocked task cell: no bids
            for task in env.tasks + [under_obstacle]:
                bids = bids_from_task(env, task)
                for i, start in enumerate(env.robots):
                    path = astar(start, task, env.blocked_for(i), env.grid_size)
                    expected = float("inf") if path is None else len(path) - 1
                    assert bids.get(i, float("inf")) == expected, f"seed {seed}, robot {i}"
            assign_waiting_tasks(env)
            env.step(plan_actions(env, env.assignments))


def test_a_robot_standing_on_the_task_bids_zero_and_blocks_the_others():
    env = Environment(5, set(), [(0, 0), (0, 2)], [])
    assert bids_from_task(env, (0, 0)) == {0: 0}


def test_urgent_task_is_auctioned_first():
    env = Environment(20, set(), [(0, 0)], [(0, 3), (0, 8)], None, None,
                      {(0, 3): 1, (0, 8): 5})
    assign_waiting_tasks(env)
    assert env.assignments == [(0, 8)], "Priority 5 beats priority 1"
    assert env.waiting_tasks() == [(0, 3)]


# ---------- pre-emption ----------

def test_urgent_task_takes_a_robot_from_a_routine_task():
    env = Environment(20, set(), [(0, 0)], [(0, 10), (5, 5)], None, None, {(5, 5): 5})
    env.assignments[0] = (0, 10)
    assign_waiting_tasks(env)
    assert env.assignments == [(5, 5)], "The urgent task takes the robot"
    assert env.waiting_tasks() == [(0, 10)], "The routine task is waiting again"


def test_equal_priority_does_not_preempt():
    env = Environment(20, set(), [(0, 0)], [(0, 10), (5, 5)])
    env.assignments[0] = (0, 10)
    assign_waiting_tasks(env)
    assert env.assignments == [(0, 10)], "Same priority must not take the robot"


def test_preemption_takes_the_cheapest_robot():
    env = Environment(20, set(), [(0, 0), (0, 19)], [(0, 5), (0, 15), (3, 2)],
                      None, None, {(3, 2): 5})
    env.assignments = [(0, 5), (0, 15)]
    assign_waiting_tasks(env)
    assert env.assignments == [(3, 2), (0, 15)], "Robot 0 is much closer to (3, 2)"
    assert env.waiting_tasks() == [(0, 5)]


def test_urgent_task_arriving_mid_run_is_done_quickly():
    env = Environment(20, set(), [(0, 0), (0, 19)], [(0, 15), (0, 5)],
                      None, {2: (3, 2)}, {(3, 2): 5})
    finished_on = None
    for turn in range(60):
        assign_waiting_tasks(env)
        env.step(plan_actions(env, env.assignments))
        if finished_on is None and env.turn >= 2 and (3, 2) not in env.tasks:
            finished_on = env.turn
    assert finished_on is not None and finished_on <= 6, "Urgent task done by turn 6"
    assert env.completed == 3, "The routine tasks still get done"


# ---------- stuck robots give their task up ----------

def test_stall_counter_counts_turns_without_getting_closer():
    env = Environment(10, set(), [(0, 0)], [(5, 5)])
    env.assignments[0] = (5, 5)
    env.step([4])                      # first turn on the task sets the baseline
    env.step([4])
    env.step([4])
    assert env.stalled[0] == 2
    env.step([1])
    assert env.stalled[0] == 0, "Getting closer resets the counter"


def test_stepping_back_and_forth_counts_as_no_progress():
    env = Environment(10, set(), [(0, 0)], [(5, 5)])
    env.assignments[0] = (5, 5)
    env.step([1])                      # baseline at distance 9
    for action in [0, 1, 0, 1]:        # up, down, up, down: never closer than before
        env.step([action])
    assert env.stalled[0] == 4


def test_a_robot_stuck_too_long_gives_its_task_to_another_robot():
    env = Environment(10, set(), [(0, 0), (9, 9)], [(1, 1)])
    assign_waiting_tasks(env)
    assert env.assignments == [(1, 1), None]
    env.stalled[0] = STALL_LIMIT
    assign_waiting_tasks(env)
    assert env.assignments == [None, (1, 1)], "Robot 1 takes the released task"
    assert env.metrics()["tasks_released"] == 1


def test_a_released_task_is_not_given_back_to_the_same_robot_during_the_cooldown():
    env = Environment(10, set(), [(0, 0)], [(1, 1)])
    assign_waiting_tasks(env)
    env.stalled[0] = STALL_LIMIT
    assign_waiting_tasks(env)
    assert env.assignments == [None]
    env.turn += COOLDOWN_TURNS
    assign_waiting_tasks(env)
    assert env.assignments == [(1, 1)], "After the cooldown the robot may try again"


def test_obstacle_sweeping_a_task_cell_does_not_pin_a_robot_for_ever():
    # Obstacle shuttles between (0, 3) and (0, 4), so the task is never safe to reach
    env = Environment(5, {(0, 2)}, [(2, 2)], [(0, 4)], moving_obstacles=[((0, 3), (0, 1))])
    for _ in range(STALL_LIMIT + 15):
        assign_waiting_tasks(env)
        env.step(plan_actions(env, env.assignments))
    assert env.metrics()["tasks_released"] >= 1
    assert env.obstacle_hits == 0


# ---------- swapping tasks between robots ----------

def test_robots_that_crossed_over_swap_their_tasks():
    # Each robot was given the task next to the other robot.
    env = Environment(10, set(), [(0, 0), (0, 9)], [(0, 8), (0, 1)])
    env.assignments = [(0, 8), (0, 1)]
    swap_tasks(env)
    assert env.assignments == [(0, 1), (0, 8)]
    assert env.tasks_swapped == 1


def test_no_swap_when_it_would_not_shorten_the_trips():
    env = Environment(10, set(), [(0, 0), (0, 9)], [(0, 1), (0, 8)])
    env.assignments = [(0, 1), (0, 8)]
    swap_tasks(env)
    assert env.assignments == [(0, 1), (0, 8)]


def test_no_swap_while_a_robot_is_boxed_in():
    # Robot 0 is walled in, so its trip length is unknown: never swap on a guess.
    walls = {(0, 1), (1, 0)}
    env = Environment(10, walls, [(0, 0), (0, 9)], [(0, 8), (5, 5)])
    env.assignments = [(0, 8), (5, 5)]
    swap_tasks(env)
    assert env.assignments == [(0, 8), (5, 5)]


def test_a_swap_never_hands_a_robot_a_task_it_is_cooling_down_from():
    env = Environment(10, set(), [(0, 0), (0, 9)], [(0, 8), (0, 1)])
    env.assignments = [(0, 8), (0, 1)]
    env.cooldowns[(0, (0, 1))] = env.turn + COOLDOWN_TURNS
    swap_tasks(env)
    assert env.assignments == [(0, 8), (0, 1)]
