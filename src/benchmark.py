"""Measure how the simulation's runtime grows with grid size, robots and tasks.

Run from src: python benchmark.py --sizes 10 20 30 40 --robots 4 --tasks 6 --csv ../daa_results/grid.csv
"""

import argparse
import csv
import statistics
from time import perf_counter

from evaluate import run
from scenarios import make_random_scenario


def benchmark(seeds, turns, grid_sizes, robot_counts, task_counts, obstacles, repetitions=1):
    """Time full runs on seeded random worlds; world generation is not timed."""
    rows = []
    for size in grid_sizes:
        for robots in robot_counts:
            for tasks in task_counts:
                for seed in range(seeds):
                    for repetition in range(repetitions):
                        env = make_random_scenario(seed=seed, grid_size=size, n_robots=robots,
                                                   n_tasks=tasks, n_moving=obstacles)
                        started = perf_counter()
                        metrics = run(env, turns)
                        elapsed = perf_counter() - started
                        rows.append({"seed": seed, "repetition": repetition, "grid_size": size,
                                     "robots": robots, "initial_tasks": tasks,
                                     "moving_obstacles": obstacles, "turns": turns,
                                     "runtime_seconds": elapsed, **metrics})
    return rows


def summarize(rows):
    """Average the runs of each grid / robots / tasks setting."""
    fields = ("grid_size", "robots", "initial_tasks")
    output = []
    for key in sorted({tuple(row[field] for field in fields) for row in rows}):
        group = [row for row in rows if tuple(row[field] for field in fields) == key]
        summary = dict(zip(fields, key))
        summary.update({
            "runs": len(group),
            "mean_runtime_seconds": statistics.mean(r["runtime_seconds"] for r in group),
            "median_runtime_seconds": statistics.median(r["runtime_seconds"] for r in group),
            "runtime_std_seconds": statistics.pstdev(r["runtime_seconds"] for r in group),
            "mean_tasks_completed": statistics.mean(r["tasks_completed"] for r in group),
            "mean_completion_rate": statistics.mean(
                r["completion_rate"] for r in group if r["completion_rate"] is not None),
            "mean_obstacle_hits": statistics.mean(r["obstacle_hits"] for r in group),
        })
        output.append(summary)
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", type=int, default=10)
    parser.add_argument("--repetitions", type=int, default=5)
    parser.add_argument("--turns", type=int, default=200)
    parser.add_argument("--sizes", type=int, nargs="+", default=[10, 20, 30])
    parser.add_argument("--robots", type=int, nargs="+", default=[2, 4, 8])
    parser.add_argument("--tasks", type=int, nargs="+", default=[3, 6, 12])
    parser.add_argument("--obstacles", type=int, default=4)
    parser.add_argument("--csv", default="benchmark.csv")
    args = parser.parse_args()
    if min(args.seeds, args.repetitions, args.turns) < 1 or args.obstacles < 0:
        parser.error("seeds, repetitions, and turns must be positive; obstacles non-negative")

    rows = benchmark(args.seeds, args.turns, args.sizes, args.robots,
                     args.tasks, args.obstacles, args.repetitions)
    summary = summarize(rows)
    with open(args.csv, "w", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(summary[0]))
        writer.writeheader()
        writer.writerows(summary)
    print(f"wrote {args.csv} (averages of {len(rows)} runs)")
    for row in summary:
        print(f"  grid {row['grid_size']:3d}  robots {row['robots']:2d}  tasks {row['initial_tasks']:2d}"
              f"  {row['mean_runtime_seconds']:.4f} s/run")


if __name__ == "__main__":
    main()
