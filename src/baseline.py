"""Run the A* + auction baseline over many seeds and report the mean of each
metric. The RL agent should be compared on the same seeds and settings.

    python baseline.py                      # 100 seeds, 60 turns, 3 random obstacles
    python baseline.py --scenario random --task-rate 0.08 --obstacles 4
    python baseline.py --seeds 20 --csv out.csv
    python baseline.py --scenario crowded --first-seed 1000 --turns 200 --rl
"""

import argparse
import csv
import statistics

from evaluate import run
from scenarios import make_main_scenario, make_random_scenario, make_world


def run_seeds(seeds, turns, random_obstacles, task_rate, scenario="main",
              first_seed=0, net=None):
    rows = []
    for seed in range(first_seed, first_seed + seeds):
        if scenario in ("maze", "crowded", "hard"):
            env = make_world(scenario, seed)
        elif scenario == "random":
            env = make_random_scenario(seed=seed, n_moving=random_obstacles,
                                       task_rate=task_rate)
        else:
            env = make_main_scenario(seed=seed, random_obstacles=random_obstacles,
                                     task_rate=task_rate)
        metrics = run(env, turns, net)
        metrics["seed"] = seed
        rows.append(metrics)
    return rows


def summarise(rows):
    summary = {}
    for name in rows[0]:
        if name == "seed":
            continue
        values = [row[name] for row in rows if row[name] is not None]
        if values:
            summary[name] = (statistics.mean(values), statistics.pstdev(values), len(values))
        else:
            summary[name] = (None, None, 0)
    return summary


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--seeds", type=int, default=100)
    parser.add_argument("--turns", type=int, default=60)
    parser.add_argument("--first-seed", type=int, default=0,
                        help="RL trains on seeds 0-499, so test it from 1000")
    parser.add_argument("--scenario", choices=["main", "random", "maze", "crowded", "hard"],
                        default="main",
                        help="main = the fixed map plus random obstacles; "
                             "random = a new random world for every seed; "
                             "maze / crowded / hard = the RL world types (fixed settings)")
    parser.add_argument("--obstacles", type=int, default=3,
                        help="random moving obstacles per run")
    parser.add_argument("--task-rate", type=float, default=0.0,
                        help="chance per turn that a random task appears")
    parser.add_argument("--csv", help="also write one row per seed to this file")
    parser.add_argument("--rl", action="store_true",
                        help="let the trained policy (models/rl_policy.pt) pick the moves")
    args = parser.parse_args()

    net = None
    if args.rl:
        from rl import load_policy
        from train import MODEL_PATH
        net = load_policy(MODEL_PATH)
    rows = run_seeds(args.seeds, args.turns, args.obstacles, args.task_rate,
                     args.scenario, args.first_seed, net)
    if args.scenario in ("maze", "crowded", "hard"):
        # These world types have their own settings, so the two options are not used
        settings = "settings from scenarios.WORLD_TYPES (--obstacles, --task-rate ignored)"
    else:
        settings = f"{args.obstacles} obstacles, task rate {args.task_rate}"
    print(f"{args.scenario} scenario, {'RL' if args.rl else 'rule-based'}, "
          f"seeds {args.first_seed}-{args.first_seed + args.seeds - 1}, {args.turns} turns, "
          f"{settings}")
    for name, (mean, std, n) in summarise(rows).items():
        if mean is None:
            print(f"{name:22s} no data")
        else:
            print(f"{name:22s} mean {mean:8.3f}  std {std:7.3f}  (n={n})")

    if args.csv:
        with open(args.csv, "w", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        print("wrote", args.csv)


if __name__ == "__main__":
    main()
