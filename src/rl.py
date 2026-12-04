"""Reinforcement learning on top of A*: a shared Q-network picks, for each robot,
whether to follow A*, wait, or step aside."""

import random

import torch
from torch import nn

from navigation import plan_actions, safe_neighbor, action_toward

# The three choices the policy can make for a robot
FOLLOW, WAIT, ASIDE = 0, 1, 2
N_CHOICES = 3

# Reward structure (brief, input c)
DELIVERY_REWARD = 10      # per delivery, times the task priority (1-3)
HIT_PENALTY = -50         # hit by a moving obstacle (tried -5, -20, -50)
TURNED_BACK_PENALTY = -1  # lost a conflict with another robot
TURN_COST = -0.1          # each turn spent on a task, so faster is better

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


def to_action(env, i, choice, astar_action, danger):
    """Turn a choice (follow / wait / aside) into a move 0-4."""
    if choice == FOLLOW:
        return astar_action
    if choice == ASIDE:
        cell = safe_neighbor(env, i, danger)
        if cell is not None:
            return action_toward(env.robots[i], cell)
    return 4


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


class QNetwork(nn.Module):
    """Observation in, one Q-value (expected future reward) per choice out."""

    def __init__(self):
        super().__init__()
        self.layers = nn.Sequential(
            nn.Linear(N_INPUTS, 64), nn.ReLU(),
            nn.Linear(64, 64), nn.ReLU(),
            nn.Linear(64, N_CHOICES),
        )

    def forward(self, x):
        return self.layers(x)


def choose(env, net, epsilon=0.0, rng=random):
    """One turn for all robots. Returns (actions, observations, choices).
    With probability epsilon a robot picks a random choice (exploration)."""
    astar_actions = plan_actions(env, env.assignments)
    danger = danger_cells(env)
    observations = [observe(env, i, astar_actions[i], danger)
                    for i in range(len(env.robots))]
    with torch.no_grad():
        q_values = net(torch.tensor(observations))
    choices = [rng.randrange(N_CHOICES) if rng.random() < epsilon
               else int(q.argmax()) for q in q_values]
    actions = [to_action(env, i, c, astar_actions[i], danger)
               for i, c in enumerate(choices)]
    return actions, observations, choices


def load_policy(path):
    net = QNetwork()
    net.load_state_dict(torch.load(path))
    net.eval()
    return net
