"""Train the shared Q-network with Deep Q-Learning and save it.

    python train.py                     # full run, saves ../models/rl_policy.pt
    python train.py --episodes 20       # quick check
"""

import argparse
import os
import random
import time
from collections import deque

import torch
from torch import nn

from allocation import assign_waiting_tasks
from rl import QNetwork, choose, reward, team_rewards
from scenarios import WORLD_TYPES, make_world

TURNS = 100            # turns per training episode
TRAIN_SEEDS = 500      # worlds 0-499; testing uses 1000+
GAMMA = 0.95           # how much a future reward counts compared with an immediate one
BATCH = 64             # transitions per learning step
BUFFER = 50_000        # replay buffer size
LEARNING_RATE = 1e-3
TARGET_SYNC = 500      # learning steps between target network copies
EPSILON_START, EPSILON_END = 1.0, 0.05
MODEL_PATH = os.path.join(os.path.dirname(__file__), "..", "models", "rl_policy.pt")


def learn(net, target, optimizer, buffer):
    """One gradient step on a random batch from the replay buffer."""
    batch = random.sample(buffer, BATCH)
    obs, action, rew, next_obs = zip(*batch)
    obs, action = torch.tensor(obs), torch.tensor(action)
    rew, next_obs = torch.tensor(rew), torch.tensor(next_obs)

    q = net(obs).gather(1, action.unsqueeze(1)).squeeze(1)
    with torch.no_grad():
        # Bellman target: reward now plus the discounted best value of the next state
        goal = rew + GAMMA * target(next_obs).max(1).values
    loss = nn.functional.smooth_l1_loss(q, goal)
    optimizer.zero_grad()
    loss.backward()
    optimizer.step()


def train(episodes, seed=0):
    random.seed(seed)
    torch.manual_seed(seed)
    net = QNetwork()
    target = QNetwork()
    target.load_state_dict(net.state_dict())
    optimizer = torch.optim.Adam(net.parameters(), lr=LEARNING_RATE)
    buffer = deque(maxlen=BUFFER)
    kinds = list(WORLD_TYPES)
    steps = 0
    start = time.time()

    for episode in range(episodes):
        # Exploration falls linearly over the first 60% of training
        epsilon = max(EPSILON_END, EPSILON_START - episode / (0.6 * episodes))
        env = make_world(kinds[episode % len(kinds)], episode % TRAIN_SEEDS)
        pending = None             # last turn's (observations, actions, rewards)
        total_reward = 0.0

        for _ in range(TURNS):
            assign_waiting_tasks(env)
            actions, observations = choose(env, net, epsilon)
            if pending is not None:
                # The next observation is known only now, after this turn's allocation
                for item in zip(*pending, observations):
                    buffer.append(item)
            had_task = [task is not None for task in env.assignments]
            env.step(actions)
            rewards = team_rewards([reward(env, i, had_task[i]) for i in range(len(env.robots))])
            total_reward += sum(rewards)
            pending = (observations, actions, rewards)

            if len(buffer) >= 1000:
                learn(net, target, optimizer, buffer)
                steps += 1
                if steps % TARGET_SYNC == 0:
                    target.load_state_dict(net.state_dict())

        if episode % 50 == 0 or episode == episodes - 1:
            m = env.metrics()
            print(f"episode {episode:5d}  eps {epsilon:.2f}  reward {total_reward:7.1f}  "
                  f"done {m['tasks_completed']:3d}  hits {m['obstacle_hits']}  "
                  f"{time.time() - start:6.0f}s", flush=True)
    return net


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--episodes", type=int, default=2000)
    parser.add_argument("--out", default=MODEL_PATH)
    args = parser.parse_args()
    net = train(args.episodes)
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    torch.save(net.state_dict(), args.out)
    print("saved", args.out)


if __name__ == "__main__":
    main()
