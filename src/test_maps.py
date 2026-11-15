from maps import parse_map, load_map
from evaluate import run
import os


def expect_error(text):
    try:
        parse_map(text)
    except ValueError:
        return
    raise AssertionError("expected ValueError")


def test_map_characters_become_walls_robots_tasks_and_obstacles():
    env = parse_map(
        "R.#\n"
        ".3>\n"
        "T.R\n"
    )
    assert env.grid_size == 3
    assert env.walls == {(0, 2)}
    assert env.robots == [(0, 0), (2, 2)], "Robots are numbered in reading order"
    assert sorted(env.tasks) == [(1, 1), (2, 0)]
    assert env.priority_of((1, 1)) == 3
    assert env.priority_of((2, 0)) == 1
    assert env.moving_obstacles == [((1, 2), (0, 1))]


def test_comment_and_blank_lines_are_ignored():
    env = parse_map("; a note\n\nR.\n.T\n")
    assert env.grid_size == 2


def test_bad_maps_are_rejected():
    expect_error("")                    # empty
    expect_error("R..\n...\n")          # not square
    expect_error("R?\n..\n")            # unknown character


def test_the_example_warehouse_map_runs_without_collisions():
    path = os.path.join(os.path.dirname(__file__), "..", "maps", "warehouse.txt")
    env = load_map(path, seed=0, task_rate=0.1)
    metrics = run(env, 100)
    assert metrics["tasks_completed"] > 0
    assert metrics["robot_collisions"] == 0
