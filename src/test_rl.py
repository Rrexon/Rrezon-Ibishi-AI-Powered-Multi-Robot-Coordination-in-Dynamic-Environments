import torch

from environment import Environment
from navigation import plan_actions
from evaluate import run
import rl
from rl import N_INPUTS, N_MOVES, QNetwork, choose, observe, reward, team_rewards
from scenarios import make_world
from train import train


def test_observation_has_the_expected_size_and_marks_the_edge_as_wall():
    env = Environment(10, set(), [(0, 0)], [(5, 5)])
    env.assignments = [(5, 5)]
    obs = observe(env, 0, 1, set())
    assert len(obs) == N_INPUTS
    assert obs[0] == 1.0, "the top-left window cell is outside the grid"
    assert obs[12] == 0.0, "the robot's own cell is free"


def test_reward_follows_the_events():
    env = Environment(5, set(), [(0, 0)], [(0, 1)], priorities={(0, 1): 2})
    env.step([3])
    assert reward(env, 0, had_task=True) == 20 - 0.1


def test_team_reward_shares_a_delivery_with_the_whole_team(monkeypatch):
    monkeypatch.setattr(rl, "TEAM_SHARE", 0.5)
    assert team_rewards([10, 0]) == [7.5, 2.5], "the robot that did not deliver gains too"
    monkeypatch.setattr(rl, "TEAM_SHARE", 0.0)
    assert team_rewards([10, 0]) == [10, 0], "with no team share each robot keeps its own"


def test_rl_run_works_on_every_world_type():
    net = QNetwork()
    for kind in ("normal", "maze", "crowded", "hard"):
        metrics = run(make_world(kind, 1000), 20, net=net)
        assert metrics["robot_collisions"] == 0


def test_choose_returns_one_move_per_robot():
    env = make_world("crowded", 1000)
    env.assignments[0] = env.tasks[0]
    actions, observations = choose(env, QNetwork(), epsilon=1.0)
    assert len(actions) == len(observations) == 8
    assert all(0 <= move < N_MOVES for move in actions)
    rules = plan_actions(env, env.assignments)
    assert actions[1:] == rules[1:], "idle robots move by the rules"


def test_short_training_run_returns_a_network():
    net = train(episodes=2)
    assert net(torch.zeros(1, N_INPUTS)).shape == (1, N_MOVES)
