"""How far the greedy auction is from the best possible assignment.

    python optimality.py

Each world starts with as many tasks as robots; an assignment costs the robots' total
path length. Brute force tries all n! ways to match robots to tasks: exact, but slow.
"""

import itertools
from time import perf_counter

from allocation import assign_task, bid, swap_tasks
from scenarios import make_random_scenario


def cost_table(env):
    """cost[i][k]: robot i's path length to task k, the same number it would bid."""
    return [[bid(env, i, task) for task in env.tasks] for i in range(len(env.robots))]


def optimal_cost(cost):
    """Lowest total over every way to give each task to a different robot."""
    return min(sum(cost[r][k] for k, r in enumerate(robots))
               for robots in itertools.permutations(range(len(cost)), len(cost[0])))


def auction_costs(env, cost):
    """Total path length after the auction alone, then after task swapping."""
    def total():
        return sum(cost[i][env.tasks.index(task)]
                   for i, task in enumerate(env.assignments) if task is not None)
    for task in sorted(env.tasks, key=env.priority_of, reverse=True):
        assign_task(env, task)
    auction = total()
    swap_tasks(env)
    return auction, total()


WORLDS = 100   # random worlds per team size


def main():
    print("robots  auction alone  after swap  optimal after swap  brute force  auction")
    for n in range(2, 9):
        gap = swap_gap = optimal = brute_time = auction_time = 0
        for seed in range(WORLDS):
            env = make_random_scenario(seed=seed, n_robots=n, n_tasks=n)
            start = perf_counter()
            cost = cost_table(env)
            best = optimal_cost(cost)
            brute_time += perf_counter() - start
            start = perf_counter()
            auction, swapped = auction_costs(env, cost)
            auction_time += perf_counter() - start
            gap += (auction - best) / best
            swap_gap += (swapped - best) / best
            optimal += swapped == best
        # Averages per world: gaps and optimal share in percent, times in milliseconds
        print(f"{n:6d}  {100 * gap / WORLDS:12.1f}%  {100 * swap_gap / WORLDS:9.1f}%"
              f"  {100 * optimal / WORLDS:17.0f}%  {1000 * brute_time / WORLDS:8.2f} ms"
              f"  {1000 * auction_time / WORLDS:4.2f} ms")


if __name__ == "__main__":
    main()
