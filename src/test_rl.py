import torch

from environment import Environment
from evaluate import run
from rl import (ASIDE, FOLLOW, N_INPUTS, WAIT, QNetwork, choose, danger_cells,
                observe, reward, to_action)
from scenarios import make_world
from train import train


def test_observation_has_the_expected_size_and_marks_the_edge_as_wall():
    env = Environment(10, set(), [(0, 0)], [(5, 5)])
    env.assignments = [(5, 5)]
    obs = observe(env, 0, 1, set())
    assert len(obs) == N_INPUTS
    assert obs[0] == 1.0, "the top-left window cell is outside the grid"
    assert obs[12] == 0.0, "the robot's own cell is free"


def test_choices_map_onto_moves():
    # An obstacle is about to come down column 2 onto the robot
    env = Environment(5, set(), [(2, 2)], [], moving_obstacles=[((0, 2), (1, 0))])
    danger = danger_cells(env)
    assert to_action(env, 0, FOLLOW, 3, danger) == 3
    assert to_action(env, 0, WAIT, 3, danger) == 4
    move = to_action(env, 0, ASIDE, 3, danger)
    assert move != 4 and env.desired_position(0, move) not in danger, "steps to a safe cell"


def test_reward_follows_the_events():
    env = Environment(5, set(), [(0, 0)], [(0, 1)], priorities={(0, 1): 2})
    env.step([3])
    assert reward(env, 0, had_task=True) == 20 - 0.1


def test_rl_run_works_on_every_world_type():
    net = QNetwork()
    for kind in ("normal", "maze", "crowded", "hard"):
        metrics = run(make_world(kind, 1000), 20, net=net)
        assert metrics["robot_collisions"] == 0


def test_choose_returns_one_move_per_robot():
    env = make_world("crowded", 1000)
    actions, observations, choices = choose(env, QNetwork(), epsilon=1.0)
    assert len(actions) == len(observations) == len(choices) == 8


def test_short_training_run_returns_a_network():
    net = train(episodes=2)
    assert net(torch.zeros(1, N_INPUTS)).shape == (1, 3)
