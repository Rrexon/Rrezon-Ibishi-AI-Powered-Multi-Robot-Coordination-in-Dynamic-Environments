# DAA analysis

This document analyzes the non-learning simulator. The benchmark compares the
original repeated-A* auction with an allocator that computes one shortest-path
distance map per bidding robot and reuses distances for task bids. Robot movement
planning still uses A* in both modes.

## Complexity

Let `V` be the number of free grid cells, `E` the number of adjacent free-cell
pairs, `R` the number of robots, and `K` the number of waiting tasks. A binary
heap implementation of A* has worst-case time `O((V + E) log V)` and space
`O(V)`. On this four-neighbor grid, `E = O(V)`, so this is `O(V log V)` time.

The original auction can run one A* search for each eligible robot/task bid.
In a round with up to `R` robots and `K` tasks, its worst-case allocation time is
`O(R K V log V)`. Priority pre-emption can add bids for assigned robots, still
bounded by `O(R K)` searches. Navigation adds up to a constant number of A*
searches per robot, or `O(R V log V)` per turn. These are worst-case bounds;
searches often stop before visiting the whole grid.

The distance-map allocator runs Dijkstra once for each robot that bids. Its
worst-case allocation time is `O(R (V + E) log V + R K)`, simplified to
`O(R V log V + R K)` on this grid. It uses `O(R V)` extra space to retain maps
for all bidders during the allocation round. This trades memory and full-map
search work for fewer searches when there are many candidate tasks. With few
tasks, ordinary A* can be faster because it stops when it reaches its goal.

**Task swapping.** After the auction, every pair of working robots is checked:
if exchanging their tasks shortens the two trips in total by at least 2 moves,
they swap. There are `O(R^2)` pairs. Each pair is first tested against a lower
bound, the Manhattan distance, which costs `O(1)` and can never overestimate a
path length; only pairs that pass it need A*. Path lengths are cached per
(robot, task), so at most `O(R^2)` searches run, `O(R^2 V log V)` in the worst
case. In practice the bound rejects almost every pair, and the main cost is one
search per working robot for its current trip, `O(R V log V)`.

**Trap check.** Before a robot near a moving obstacle commits to a move, a
breadth-first search over (cell, turn) states checks that it can still keep out
of every obstacle's way for the next `H = 4` turns. After `k` turns the robot can
only be within `k` cells of where it started, so a layer holds `O(k^2)` cells and
the whole search `O(H^3)`. It is repeated for at most 5 candidate moves, and only
for robots with an obstacle within `H + 2` cells. With `H` fixed this is constant
per robot, `O(R)` per turn, plus one obstacle forecast of `O(H M)` for `M` moving
obstacles.

## Reproducible experiments

`benchmark.py` runs both allocation methods on identical seeds and settings. It
times the simulation (scenario generation is excluded), repeats configurations,
and records allocation search counts along with runtime and task/safety metrics.
The raw CSV retains each run; the summary CSV groups only identical grid, robot,
task, and allocator settings.

For a controlled grid-size sweep, hold robot/task counts fixed:

```powershell
python benchmark.py --sizes 10 20 30 40 --robots 4 --tasks 6 --seeds 10 --repetitions 5 --turns 200 --csv ../daa_results/grid.csv
```

For robot-count and task-count sweeps, vary only the corresponding option while
holding the others at one value:

```powershell
python benchmark.py --sizes 20 --robots 1 2 4 8 --tasks 6 --seeds 10 --repetitions 5 --turns 200 --csv ../daa_results/robots.csv
python benchmark.py --sizes 20 --robots 4 --tasks 1 3 6 12 --seeds 10 --repetitions 5 --turns 200 --csv ../daa_results/tasks.csv
```

Compare the two allocators within each matching workload. Check runtime and
search counts together with completion rate, completion time, efficiency, and
obstacle hits. Do not infer a speedup from a single run; Python and operating
system scheduling add timing noise, especially on small grids. Keep the actual
CSV outputs with the report so numerical claims can be traced to measured runs.

## Measured results

All three sweeps were run on this machine with 10 seeds, 5 timing repetitions
and 200 turns per run (4 moving obstacles; 4 robots and 6 initial tasks unless
that is the variable). Each row is 50 runs. Runtime is the whole simulation,
allocation and movement planning together. Both allocators produced exactly the
same task and safety metrics in every matched run, so they differ only in cost.
"Searches/run" counts the shortest-path searches made for allocation (bids,
pre-emption and the task-swap check) over the whole 200-turn run.

### Grid size

| Grid | Repeated A* mean (median) | Distance map mean (median) | A* searches/run | Distance maps/run | Completion rate |
|---:|---:|---:|---:|---:|---:|
| 10x10 | 0.090 s (0.083) | 0.098 s (0.088) | 383 | 284 | 0.93 |
| 20x20 | 0.058 s (0.059) | 0.197 s (0.193) | 178 | 151 | 0.98 |
| 30x30 | 0.086 s (0.085) | 0.745 s (0.787) | 323 | 279 | 0.95 |
| 40x40 | 0.125 s (0.102) | 1.608 s (1.645) | 364 | 326 | 0.94 |

### Number of robots (20x20 grid)

| Robots | Repeated A* mean (median) | Distance map mean (median) | A* searches/run | Distance maps/run | Completion rate |
|---:|---:|---:|---:|---:|---:|
| 1 | 0.042 s (0.042) | 0.058 s (0.058) | 17 | 17 | 0.66 |
| 2 | 0.062 s (0.059) | 0.251 s (0.240) | 217 | 187 | 0.95 |
| 4 | 0.062 s (0.060) | 0.209 s (0.213) | 178 | 151 | 0.98 |
| 8 | 0.110 s (0.111) | 0.305 s (0.316) | 243 | 200 | 0.97 |

### Number of initial tasks (20x20 grid)

| Initial tasks | Repeated A* mean (median) | Distance map mean (median) | A* searches/run | Distance maps/run | Completion rate |
|---:|---:|---:|---:|---:|---:|
| 1 | 0.058 s (0.058) | 0.155 s (0.152) | 101 | 93 | 0.95 |
| 3 | 0.064 s (0.062) | 0.202 s (0.191) | 159 | 136 | 0.95 |
| 6 | 0.064 s (0.063) | 0.218 s (0.216) | 178 | 151 | 0.98 |
| 12 | 0.077 s (0.073) | 0.289 s (0.283) | 261 | 209 | 0.96 |

### What the numbers show

- **Fewer searches is not the same as faster.** The distance-map allocator always
  made fewer searches (8-26% fewer; equal with a single robot) but was slower everywhere, and the gap
  grows with the grid: about 1.1x slower on 10x10 and 13x slower on 40x40. A
  distance map is a Dijkstra search over every reachable cell, `O(V log V)` each
  time, while A* stops as soon as it reaches the task. Doubling the side of the
  grid gives 4x the cells, so each map costs about 4x more, while an A* search
  only grows with the length of the trip. Repeated A* stays the default.
- **Repeated A* scales gently.** Going from 1 to 8 robots raised the runtime from
  0.04 s to 0.11 s per 200-turn run, and from 1 to 12 tasks from 0.06 s to 0.08 s.
- **Small grids are not the cheapest.** 10x10 cost more than 20x20 with repeated A*:
  four robots on 100 cells meet each other and the obstacles constantly, so there
  are more conflicts, re-plans and swap checks per turn. Runtime depends on
  crowding, not only on grid size.
- **One robot cannot keep up.** With a single robot only 66% of tasks were done
  by the end of the run; two robots reached 95%.

These timings are machine-dependent; the medians sit close to the means, so a
few slow runs do not distort the averages. Treat the ratios as evidence for
these settings, not as universal constants. The raw runs are in
`daa_results/grid.csv`, `daa_results/robots.csv` and `daa_results/tasks.csv`,
with per-configuration averages in the matching `*_summary.csv` files.
