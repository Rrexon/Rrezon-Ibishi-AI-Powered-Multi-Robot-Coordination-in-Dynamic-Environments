"""Reinforcement learning on top of A* and the auction: one Q-network, shared by all
robots, picks the move of every robot that has a task. The A* move is one of its inputs."""

import random

import torch
from torch import nn

from navigation import plan_actions

N_MOVES = 5               # the moves 0-4: up, down, left, right, stay (environment.ACTIONS)

# Reward structure (brief, input c)
DELIVERY_REWARD = 10      # per delivery, times the task priority (1-3)
HIT_PENALTY = -50         # hit by a moving obstacle (tried -5, -20, -50)
TURNED_BACK_PENALTY = -1  # lost a conflict with another robot
TURN_COST = -0.1          # each turn spent on a task, so faster is better
TEAM_SHARE = 0.0          # share of each reward that is the team average (0.5 tried: worse)

VIEW = 2                  # the window reaches 2 cells each way: 5x5
N_INPUTS = 4 * (2 * VIEW + 1) ** 2 + 5 + 2   # 4 layers, A* move one-hot, distance, priority


def observe(env, i, astar_action, danger):
    """The numbers robot i sees: a 5x5 window and facts about its task."""
    row, col = env.robots[i]
    moving = {position for position, _ in env.moving_obstacles}
    others = {cell for j, cell in enumerate(env.robots) if j != i}
    layers = [[], [], [], []]
    for d_row in range(-VIEW, VIEW + 1):
        for d_col in range(-VIEW, VIEW + 1):
            cell = (row + d_row, col + d_col)
            inside = 0 <= cell[0] < env.grid_size and 0 <= cell[1] < env.grid_size
            layers[0].append(float(not inside or cell in env.walls))  # outside counts as wall
            layers[1].append(float(cell in moving))
            layers[2].append(float(cell in others))
            layers[3].append(float(cell in danger))
    move = [0.0] * 5
    move[astar_action] = 1.0
    task = env.assignments[i]
    if task is None:
        facts = [1.0, 0.0]
    else:
        distance = env.path_distance(task, env.robots[i])
        facts = [min(distance / env.grid_size, 1.0), env.priority_of(task) / 3]
    return sum(layers, []) + move + facts


def danger_cells(env):
    """Cells an obstacle will be on after its next one or two moves."""
    after_one, after_two = env.obstacle_forecast(2)
    return after_one | after_two


def reward(env, i, had_task):
    """Reward for robot i after env.step, from its recorded events."""
    events = env.events[i]
    total = DELIVERY_REWARD * events["delivered"]
    if events["hit"]:
        total += HIT_PENALTY
    if events["turned_back"]:
        total += TURNED_BACK_PENALTY
    if had_task:
        total += TURN_COST
    return total


def team_rewards(own):
    """Mix each robot's own reward with the team average, so helping the others pays."""
    average = sum(own) / len(own)
    return [(1 - TEAM_SHARE) * r + TEAM_SHARE * average for r in own]


class QNetwork(nn.Module):
    """Observation in, one Q-value (expected future reward) per move out."""

    def __init__(self):
        super().__init__()
        self.layers = nn.Sequential(
            nn.Linear(N_INPUTS, 64), nn.ReLU(),
            nn.Linear(64, 64), nn.ReLU(),
            nn.Linear(64, N_MOVES),
        )

    def forward(self, x):
        return self.layers(x)


def choose(env, net, epsilon=0.0, rng=random):
    """One move for every robot. Returns (actions, observations).
    The network moves robots that have a task; idle robots wait, dodge or give way
    by the rules. With probability epsilon a robot picks a random move (exploration)."""
    astar_actions = plan_actions(env, env.assignments)
    danger = danger_cells(env)
    observations = [observe(env, i, astar_actions[i], danger)
                    for i in range(len(env.robots))]
    with torch.no_grad():
        q_values = net(torch.tensor(observations))
    actions = []
    for i, q in enumerate(q_values):
        if env.assignments[i] is None:
            actions.append(astar_actions[i])
        elif rng.random() < epsilon:
            actions.append(rng.randrange(N_MOVES))
        else:
            actions.append(int(q.argmax()))
    return actions, observations


def load_policy(path):
    net = QNetwork()
    net.load_state_dict(torch.load(path))
    net.eval()
    return net
