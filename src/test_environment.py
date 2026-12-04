from environment import Environment
from allocation import run_auction, assign_waiting_tasks
from navigation import plan_actions


# ---------- movement ----------

def test_robot_moves_one_cell():
    env = Environment(20, set(), [(5, 5)], [])
    env.step([3])
    assert env.robots == [(5, 6)], "Right should add 1 to the column"


def test_robot_stops_at_grid_edge():
    env = Environment(20, set(), [(0, 0)], [])
    env.step([0])
    assert env.robots == [(0, 0)], "Robot must not leave the grid"


def test_robot_stops_at_wall():
    env = Environment(20, {(5, 6)}, [(5, 5)], [])
    env.step([3])
    assert env.robots == [(5, 5)], "Robot must not enter a wall"


# ---------- conflicts between robots ----------

def test_two_robots_want_same_cell():
    env = Environment(20, set(), [(2, 2), (2, 4)], [])
    env.step([3, 2])
    assert env.robots == [(2, 3), (2, 4)], "Lower number wins, other waits"
    assert env.collisions_avoided == 1


def test_robot_cannot_enter_a_standing_robot():
    env = Environment(20, set(), [(0, 0), (0, 1)], [])
    env.step([3, 4])
    assert env.robots == [(0, 0), (0, 1)], "The robot that stays keeps its cell"


def test_chain_of_blocked_robots():
    env = Environment(20, set(), [(0, 0), (0, 1), (0, 2)], [])
    env.step([3, 3, 4])
    assert env.robots == [(0, 0), (0, 1), (0, 2)], "Nobody can move"
    assert env.collisions_avoided == 2


def test_swap_is_blocked():
    env = Environment(20, set(), [(0, 0), (0, 1)], [])
    env.step([3, 2])
    assert env.robots == [(0, 0), (0, 1)], "Robots must not pass through each other"


def test_same_blocked_pair_is_counted_once():
    env = Environment(20, set(), [(0, 0), (0, 1)], [])
    for turn in range(3):
        env.step([3, 2])
    assert env.collisions_avoided == 1, "One ongoing conflict is one event"


# ---------- tasks ----------

def test_task_is_completed_and_robot_freed():
    env = Environment(20, set(), [(0, 0), (5, 5)], [(0, 1)])
    env.assignments[0] = (0, 1)
    env.step([3, 4])
    assert env.completed == 1
    assert env.tasks == []
    assert env.assignments == [None, None]


def test_assigned_robot_is_freed_when_another_robot_finishes_its_task():
    env = Environment(20, set(), [(0, 0), (0, 4)], [(0, 3)])
    env.assignments[0] = (0, 3)
    env.step([4, 2])
    assert env.completed == 1
    assert env.assignments[0] is None, "Robot 0 had that task, so it is free now"


def test_scheduled_task_appears_on_its_turn():
    env = Environment(20, set(), [(0, 0)], [], None, {3: (5, 5)})
    env.step([4])
    env.step([4])
    assert env.tasks == [], "Not yet"
    env.step([4])
    assert env.tasks == [(5, 5)], "Appears on turn 3"


# ---------- moving obstacles ----------

def test_obstacle_bounces_at_grid_edge():
    env = Environment(20, set(), [(0, 0)], [], [((8, 18), (0, 1))])
    env.step([4])
    assert env.obstacles == {(8, 19)}
    env.step([4])
    assert env.obstacles == {(8, 18)}, "Bounced back"


def test_obstacle_bounces_off_wall():
    env = Environment(20, {(8, 6)}, [(0, 0)], [], [((8, 3), (0, 1))])
    for turn in range(3):
        env.step([4])
    assert env.obstacles == {(8, 6), (8, 4)}, "Wall stays, obstacle turned around"


def test_obstacle_hit_is_counted():
    env = Environment(20, set(), [(8, 5)], [], [((8, 4), (0, 1))])
    env.step([4])
    assert env.obstacle_hits == 1


# ---------- bad input ----------

def expect_error(function):
    try:
        function()
    except ValueError:
        return
    assert False, "Expected a ValueError"


def test_bad_setups_are_rejected():
    expect_error(lambda: Environment(20, set(), [(3, 3), (3, 3)], []))
    expect_error(lambda: Environment(20, {(5, 5)}, [(0, 0)], [(5, 5)]))
    expect_error(lambda: Environment(20, set(), [(0, 0)], [(25, 3)]))
    env = Environment(20, set(), [(0, 0), (5, 5)], [])
    expect_error(lambda: env.step([3]))


# ---------- planning and auction ----------

def test_planning_goes_around_a_parked_robot():
    env = Environment(20, set(), [(0, 5), (0, 0)], [(0, 10)])
    env.assignments[1] = (0, 10)
    for turn in range(40):
        env.step(plan_actions(env, env.assignments))
    assert env.robots[1] == (0, 10), "Robot 1 must reach its task"
    assert env.completed == 1


def test_idle_robot_stays_put():
    env = Environment(20, set(), [(0, 0), (5, 5)], [(0, 3)])
    for turn in range(5):
        assign_waiting_tasks(env)
        env.step(plan_actions(env, env.assignments))
    assert env.robots[1] == (5, 5), "Robot 1 has no task, so it stays"


def test_closest_robot_wins_the_auction():
    env = Environment(20, set(), [(0, 0), (0, 10)], [])
    assert run_auction(env, (0, 8)) == 1


def test_busy_robot_does_not_bid():
    env = Environment(20, set(), [(0, 0), (0, 10)], [])
    env.assignments[1] = (5, 5)
    assert run_auction(env, (0, 8)) == 0


def test_one_search_from_the_task_gives_every_robot_its_a_star_bid():
    from astar import astar
    from allocation import bids_from_task
    from scenarios import make_world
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
    from allocation import bids_from_task
    env = Environment(5, set(), [(0, 0), (0, 2)], [])
    assert bids_from_task(env, (0, 0)) == {0: 0}


def test_urgent_task_is_auctioned_first():
    env = Environment(20, set(), [(0, 0)], [(0, 3), (0, 8)], None, None,
                      {(0, 3): 1, (0, 8): 5})
    assign_waiting_tasks(env)
    assert env.assignments == [(0, 8)], "Priority 5 beats priority 1"
    assert env.waiting_tasks() == [(0, 3)]

    # ---------- preemption ----------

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

# ---------- metrics ----------

def test_completion_time_counts_from_the_turn_a_task_appears():
    env = Environment(20, set(), [(0, 0)], [], None, {2: (0, 3)})
    for turn in range(10):
        assign_waiting_tasks(env)
        env.step(plan_actions(env, env.assignments))
    assert env.completion_times == [3], "Appeared on turn 2, finished on turn 5"


def test_task_present_from_the_start_counts_from_turn_zero():
    env = Environment(20, set(), [(0, 0)], [(0, 3)])
    for turn in range(10):
        assign_waiting_tasks(env)
        env.step(plan_actions(env, env.assignments))
    assert env.completion_times == [3]


def test_efficiency_drops_when_a_robot_with_a_task_is_blocked():
    env = Environment(20, set(), [(0, 0), (0, 1)], [])
    env.assignments = [(0, 5), (0, 9)]
    env.step([3, 4])
    assert env.metrics()["efficiency"] == 0.0, "Neither robot made progress"


def test_idle_robots_do_not_count_in_efficiency():
    env = Environment(20, set(), [(0, 0), (5, 5)], [])
    env.assignments = [(0, 5), None]
    env.step([3, 4])
    assert env.metrics()["efficiency"] == 1.0, "Only the working robot counts"


def test_metrics_are_none_before_anything_happens():
    env = Environment(20, set(), [(0, 0)], [])
    results = env.metrics()
    assert results["avg_completion_time"] is None
    assert results["efficiency"] is None
    assert results["tasks_per_turn"] is None


# ---------- randomness ----------

def tasks_after(seed, rate=0.2, turns=30):
    env = Environment(20, set(), [(0, 0)], [], seed=seed, task_rate=rate)
    for _ in range(turns):
        env.step([4])
    return env.tasks


def test_same_seed_gives_the_same_random_tasks():
    assert tasks_after(5) == tasks_after(5), "Same seed must replay exactly"


def test_different_seeds_give_different_random_tasks():
    assert tasks_after(5) != tasks_after(6)


def test_no_random_tasks_when_the_rate_is_zero():
    assert tasks_after(5, rate=0.0) == []


def test_random_tasks_never_land_on_walls_or_robots():
    walls = {(r, c) for r in range(10) for c in range(20)}
    env = Environment(20, walls, [(15, 5)], [], seed=2, task_rate=1.0)
    for _ in range(50):
        env.step([4])
    assert len(env.tasks) > 0
    for task in env.tasks:
        assert task not in walls, "Task on a wall"
        assert task != (15, 5), "Task on a robot"


def test_random_obstacles_start_on_free_cells():
    env = Environment(20, {(5, 8)}, [(0, 0), (19, 0)], [(12, 5)], seed=1, random_obstacles=3)
    assert len(env.moving_obstacles) == 3
    for cell, direction in env.moving_obstacles:
        assert cell not in {(5, 8), (0, 0), (19, 0), (12, 5)}


def test_reset_with_a_seed_replays_the_same_obstacles():
    env = Environment(20, set(), [(0, 0)], [], seed=1, random_obstacles=3)
    first = list(env.moving_obstacles)
    env.reset()
    assert env.moving_obstacles != first, "A plain reset gives a new layout"
    env.reset(seed=1)
    assert env.moving_obstacles == first, "Reset with the same seed replays it"
    
# ---------- invalid actions ----------

def test_unknown_action_is_a_value_error_and_changes_nothing():
    env = Environment(20, set(), [(5, 5)], [], [((8, 3), (0, 1))])
    for bad in (7, -1, 5):
        expect_error(lambda: env.step([bad]))
    assert env.turn == 0, "A rejected step must not advance the turn"
    assert env.robots == [(5, 5)]
    assert env.moving_obstacles == [((8, 3), (0, 1))], "Obstacles must not move either"


def test_unknown_action_is_rejected_for_every_robot():
    env = Environment(20, set(), [(5, 5), (7, 7)], [])
    expect_error(lambda: env.step([4, 9]))


# ---------- more bad setups ----------

def test_robot_start_must_be_on_the_grid_and_off_walls():
    expect_error(lambda: Environment(20, set(), [(20, 0)], []))
    expect_error(lambda: Environment(20, set(), [(0, -1)], []))
    expect_error(lambda: Environment(20, {(3, 3)}, [(3, 3)], []))


def test_environment_rejects_bad_sizes_rates_and_duplicate_initial_tasks():
    expect_error(lambda: Environment(0, set(), [(0, 0)], []))
    expect_error(lambda: Environment(20, set(), [(0, 0)], [], task_rate=1.1))
    expect_error(lambda: Environment(20, set(), [(0, 0)], [(2, 2), (2, 2)]))


def test_moving_obstacle_start_must_be_valid():
    expect_error(lambda: Environment(20, set(), [(0, 0)], [], [((25, 3), (0, 1))]))
    expect_error(lambda: Environment(20, {(4, 4)}, [(0, 0)], [], [((4, 4), (0, 1))]))
    expect_error(lambda: Environment(20, set(), [(0, 0)], [], [((0, 0), (0, 1))]))


def test_moving_obstacles_need_unique_cells_and_cardinal_directions():
    expect_error(lambda: Environment(20, set(), [(0, 0)], [],
                                    [((5, 5), (0, 1)), ((5, 5), (1, 0))]))
    expect_error(lambda: Environment(20, set(), [(0, 0)], [], [((5, 5), (1, 1))]))
    expect_error(lambda: Environment(20, set(), [(0, 0)], [], [((5, 5), (0, 0))]))


def test_a_task_scheduled_for_turn_zero_is_rejected():
    expect_error(lambda: Environment(20, set(), [(0, 0)], [], None, {0: (5, 5)}))
    env = Environment(20, set(), [(0, 0)], [], None, {1: (5, 5)})
    env.step([4])
    assert env.tasks == [(5, 5)], "Turn 1 is the earliest valid turn"


# ---------- priorities are cleaned up ----------

def test_priority_is_forgotten_when_a_task_completes():
    env = Environment(20, set(), [(0, 0)], [(0, 1)], None, None, {(0, 1): 3})
    assert env.priority_of((0, 1)) == 3
    env.step([3])
    assert env.completed == 1
    assert env.priority_of((0, 1)) == 1, "No leftover priority for that cell"


def test_a_later_task_on_the_same_cell_does_not_inherit_old_priority():
    env = Environment(20, set(), [(0, 0)], [(0, 1)], None, {3: (0, 1)}, {(0, 1): 3})
    env.step([3])                      # robot completes the first task
    env.step([2])
    env.step([4])                      # turn 3: same cell is scheduled again
    assert env.tasks == [(0, 1)]
    assert env.priority_of((0, 1)) == 1


def test_reset_brings_the_original_priorities_back():
    env = Environment(20, set(), [(0, 0)], [(0, 1)], None, None, {(0, 1): 3})
    env.step([3])
    env.reset()
    assert env.priority_of((0, 1)) == 3


# ---------- what collisions_avoided counts ----------

def test_three_robots_for_one_cell_count_two_robots_turned_back():
    env = Environment(20, set(), [(2, 2), (2, 4), (1, 3)], [])
    env.step([3, 2, 1])
    assert env.robots == [(2, 3), (2, 4), (1, 3)], "Only robot 0 gets the cell"
    assert env.collisions_avoided == 2, "One winner, two robots turned back"


# ---------- priority decides real cell conflicts ----------

def two_robots_for_one_cell(priority_a, priority_b):
    tasks = [(8, 8), (9, 9)]
    env = Environment(20, set(), [(2, 2), (2, 4)], tasks, None, None,
                      {(8, 8): priority_a, (9, 9): priority_b})
    env.assignments = [(8, 8), (9, 9)]
    env.step([3, 2])                   # both want (2, 3)
    return env


def test_higher_priority_task_wins_a_cell_even_with_a_higher_robot_number():
    env = two_robots_for_one_cell(1, 3)
    assert env.robots == [(2, 2), (2, 3)], "Robot 1 carries the urgent task"


def test_equal_priority_cell_conflict_goes_to_the_lower_robot_number():
    env = two_robots_for_one_cell(2, 2)
    assert env.robots == [(2, 3), (2, 4)]


def test_working_robot_beats_an_idle_robot_for_a_cell():
    env = Environment(20, set(), [(2, 2), (2, 4)], [(9, 9)])
    env.assignments = [None, (9, 9)]
    env.step([3, 2])
    assert env.robots == [(2, 2), (2, 3)], "The idle robot gives way"


def test_standing_robot_keeps_its_cell_whatever_the_priorities():
    env = Environment(20, set(), [(2, 2), (2, 3)], [(8, 8), (9, 9)], None, None,
                      {(8, 8): 1, (9, 9): 5})
    env.assignments = [(8, 8), (9, 9)]
    env.step([3, 4])
    assert env.robots == [(2, 2), (2, 3)], "Nobody can push a standing robot"


# ---------- unreachable tasks ----------

def test_unreachable_task_is_never_assigned():
    env = Environment(20, {(0, 1), (1, 0)}, [(0, 0)], [(5, 5)])
    assert run_auction(env, (5, 5)) is None
    assign_waiting_tasks(env)
    assert env.assignments == [None]
    assert env.waiting_tasks() == [(5, 5)]


# ---------- one task per cell ----------

def test_random_things_never_land_on_a_cell_reserved_for_a_scheduled_task():
    reserved = {(r, c) for r in range(20) for c in range(20)} - {(0, 0), (1, 1)}
    schedule = {50 + n: cell for n, cell in enumerate(sorted(reserved))}
    env = Environment(20, set(), [(0, 0)], [], None, schedule, seed=3,
                      task_rate=1.0, random_obstacles=1)
    for cell, direction in env.moving_obstacles:
        assert cell not in reserved, "Obstacle spawned on a reserved cell"
    env.step([4])
    for task in env.tasks:
        assert task not in reserved, "Random task spawned on a reserved cell"


def test_a_scheduled_task_on_an_open_task_is_merged_not_duplicated():
    env = Environment(20, set(), [(0, 0)], [(5, 5)], None, {2: (5, 5)})
    env.step([4])
    env.step([4])
    assert env.tasks == [(5, 5)], "Still one task in that cell"
    assert env.task_arrival[(5, 5)] == 0, "It keeps its original arrival time"


# ---------- extra metrics ----------

def test_open_tasks_show_up_in_the_metrics():
    env = Environment(20, set(), [(0, 0)], [(0, 1), (9, 9)])
    env.step([3])                      # completes (0, 1)
    env.step([4])
    results = env.metrics()
    assert results["tasks_completed"] == 1
    assert results["tasks_unfinished"] == 1
    assert results["completion_rate"] == 0.5
    assert results["oldest_open_task"] == 2


def test_completion_rate_is_none_when_there_were_no_tasks():
    env = Environment(20, set(), [(0, 0)], [])
    assert env.metrics()["completion_rate"] is None
    assert env.metrics()["oldest_open_task"] is None


if __name__ == "__main__":
    count = 0
    for name, function in list(globals().items()):
        if name.startswith("test_"):
            function()
            print("ok:", name)
            count += 1
    print(count, "tests passed")


# ---------- stuck robots give their task up ----------

from allocation import STALL_LIMIT, COOLDOWN_TURNS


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


# ---------- safety rules in conflict resolution ----------

def test_robot_about_to_be_hit_wins_a_cell_conflict():
    # Both want (2, 2); robot 1 would normally lose, but an obstacle is about to hit it
    env = Environment(5, set(), [(2, 1), (2, 3)], [], moving_obstacles=[((0, 3), (1, 0))])
    env.step([3, 2])
    assert env.robots == [(2, 1), (2, 2)]


def test_robot_collisions_are_reported_in_the_metrics():
    env = Environment(10, set(), [(0, 0)], [])
    env.step([4])
    assert env.metrics()["robot_collisions"] == 0


# ---------- swapping tasks between robots ----------

from allocation import swap_tasks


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


# ---------- obstacle lanes ----------

from obstacles import obstacle_lane
from scenarios import make_random_scenario


def test_lane_of_an_obstacle_trapped_in_a_short_dead_end():
    # Wall above (0, 3) and the grid edge below: it bounces between rows 1 and 3
    lane = obstacle_lane(((2, 3), (1, 0)), 4, walls={(0, 3)})
    assert lane == {(1, 3), (2, 3), (3, 3)}


def test_new_tasks_never_appear_in_an_obstacle_lane():
    env = Environment(6, set(), [(0, 0)], [], moving_obstacles=[((3, 1), (0, 1))],
                      seed=1, task_rate=1.0)
    for _ in range(30):
        env.step([4])
    assert env.tasks, "tasks should still appear elsewhere"
    assert not set(env.tasks) & {(3, c) for c in range(6)}


def test_random_worlds_keep_obstacle_lanes_off_the_tasks():
    for seed in range(20):
        env = make_random_scenario(seed=seed, n_tasks=6, n_moving=6)
        assert not env.lanes & set(env.tasks)
        assert set(env.tasks) <= env.open_area, "no task is cut off behind a lane"


def test_new_tasks_never_appear_behind_an_obstacle_lane():
    # Column 2 is a wall except row 4, and an obstacle sweeps row 4: the right side
    # can only be reached through the lane
    walls = {(0, 2), (1, 2), (2, 2), (3, 2)}
    env = Environment(5, walls, [(0, 0)], [], moving_obstacles=[((4, 3), (0, 1))],
                      seed=1, task_rate=1.0)
    for _ in range(30):
        env.step([4])
    assert env.tasks, "tasks should still appear on the robot's side"
    assert all(col < 2 for _, col in env.tasks)


# ---------- per-robot events (RL rewards) ----------

def test_events_record_a_delivery_with_its_priority():
    env = Environment(5, set(), [(0, 0)], [(0, 1)], priorities={(0, 1): 3})
    env.step([3])
    assert env.events == [{"hit": False, "turned_back": False, "delivered": 3}]


def test_events_record_the_robot_turned_back():
    env = Environment(20, set(), [(2, 2), (2, 4)], [])
    env.step([3, 2])
    assert [e["turned_back"] for e in env.events] == [False, True]


def test_events_record_an_obstacle_hit_and_reset_next_turn():
    env = Environment(5, set(), [(0, 1)], [], moving_obstacles=[((0, 0), (0, 1))])
    env.step([4])
    assert env.events[0]["hit"] and env.obstacle_hits == 1
    env.step([1])
    assert not env.events[0]["hit"]
