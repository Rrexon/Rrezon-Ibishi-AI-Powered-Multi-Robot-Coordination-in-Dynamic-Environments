# DAA analysis

This document analyses the algorithms in the simulator: what each one costs in theory,
and what was measured when the grid, the team and the workload grow.

## Complexity

Let `V` be the number of free grid cells, `R` the number of robots, `K` the number of
waiting tasks and `M` the number of moving obstacles.

**A\* path planning** (`astar.py`). A* with a binary heap takes `O((V + E) log V)` time
and `O(V)` space in the worst case. On a four-neighbour grid every cell has at most four
edges, so `E = O(V)` and the bound is `O(V log V)`. The heuristic is the Manhattan
distance, which never overestimates the real distance on this grid, so the path A*
returns is always a shortest one. In practice a search stops as soon as it reaches its
goal and visits far fewer than `V` cells.

**Auction** (`allocation.py`). Tasks are auctioned most urgent first. Every free robot
bids the length of its A* path and the lowest bid wins. One round makes at most `R K`
bids, so its worst case is `O(R K V log V)`. Pre-emption (an urgent task taking a robot
from a less urgent one) adds at most another `R K` bids, which does not change the bound.
The auction is greedy: it never revisits a decision, so it is fast but not always optimal.

**Task swapping** (`allocation.py`). After the auction, every pair of working robots is
checked: if exchanging their tasks shortens the two trips in total by at least 2 moves,
they swap. There are `O(R^2)` pairs. Each pair is first tested with the Manhattan
distance, an `O(1)` lower bound on the path length; only pairs that pass need A*. Path
lengths are cached, so the worst case is `O(R^2 V log V)`, but the bound rejects almost
every pair and the usual cost is one search per working robot, `O(R V log V)`.

**Move planning** (`navigation.py`). Each robot runs A* once towards its task, and once
more only when its first step is unsafe, so planning is `O(R V log V)` per turn. The
obstacle forecast moves each obstacle two steps ahead, `O(M)`.

**Conflict resolution** (`environment.py`). All pairs of robots are compared, `O(R^2)`,
and the check is repeated after each robot that is turned back, at most `R` times, so
`O(R^3)` in the worst case. Conflicts are rare, so the usual cost is `O(R^2)`.

**Progress tracking** (`environment.py`). To notice a robot that is stuck, the
environment keeps the real path distance from every cell to each task. This is one
Dijkstra search per task, `O(V log V)`, done once when the task is first assigned, and
an `O(1)` lookup per robot per turn after that. It uses `O(K V)` memory.

**Obstacle lanes** (`obstacles.py`). An obstacle's movement is fully predictable and
repeats, so the set of cells it will ever pass through (its lane) is found by moving it
until it returns to a position and direction it has had before. There are at most `4V`
such states, so this is `O(V)` per obstacle, `O(M V)` once per world. New tasks are never
placed in a lane: an obstacle that keeps returning to a cell can make that cell
permanently unsafe to enter, and a task there could never be delivered.

**One turn in total:** `O(R K V log V)` for allocation plus `O(R V log V)` for planning.
Allocation dominates when many tasks are waiting.

## Experiments

`benchmark.py` times complete runs on seeded random worlds. The same seed always gives
the same world, so every number here can be reproduced. World generation is not timed.
Each setting below is 50 runs (10 seeds, 5 repetitions) of 200 turns with 4 moving
obstacles; only one quantity changes per table.

```powershell
python benchmark.py --sizes 10 20 30 40 --robots 4 --tasks 6 --csv ../daa_results/grid.csv
python benchmark.py --sizes 20 --robots 1 2 4 8 --tasks 6 --csv ../daa_results/robots.csv
python benchmark.py --sizes 20 --robots 4 --tasks 1 3 6 12 --csv ../daa_results/tasks.csv
python charts.py
```

### Grid size (4 robots, 6 initial tasks)

| Grid | Mean runtime | Median | Tasks completed | Completion rate | Obstacle hits |
|---:|---:|---:|---:|---:|---:|
| 10x10 | 0.039 s | 0.027 s | 19.6 | 0.94 | 0.00 |
| 20x20 | 0.049 s | 0.046 s | 21.4 | 0.97 | 0.00 |
| 30x30 | 0.098 s | 0.093 s | 20.1 | 0.95 | 0.00 |
| 40x40 | 0.175 s | 0.189 s | 21.5 | 0.96 | 0.00 |

![Runtime vs grid size](daa_results/grid.svg)

### Number of robots (20x20 grid, 6 initial tasks)

| Robots | Mean runtime | Median | Tasks completed | Completion rate | Obstacle hits |
|---:|---:|---:|---:|---:|---:|
| 1 | 0.035 s | 0.035 s | 14.9 | 0.74 | 0.10 |
| 2 | 0.053 s | 0.054 s | 19.8 | 0.94 | 0.00 |
| 4 | 0.047 s | 0.044 s | 21.4 | 0.97 | 0.00 |
| 8 | 0.055 s | 0.057 s | 22.7 | 0.98 | 0.00 |

![Runtime vs robots](daa_results/robots.svg)

### Number of initial tasks (20x20 grid, 4 robots)

| Initial tasks | Mean runtime | Median | Tasks completed | Completion rate | Obstacle hits |
|---:|---:|---:|---:|---:|---:|
| 1 | 0.034 s | 0.034 s | 15.5 | 0.95 | 0.00 |
| 3 | 0.036 s | 0.033 s | 16.0 | 0.99 | 0.00 |
| 6 | 0.047 s | 0.044 s | 21.4 | 0.97 | 0.00 |
| 12 | 0.057 s | 0.058 s | 27.8 | 0.98 | 0.00 |

![Runtime vs tasks](daa_results/tasks.svg)

## What the numbers show

- **Runtime grows much more slowly than the worst case.** From 20x20 to 40x40 the grid
  has 4 times as many cells and the runtime grows about 3.6 times, close to the
  `V log V` bound for a single search. But 8 robots cost only 1.6 times as much as one,
  and 12 tasks 1.7 times as much as one, far below the `R K` factor in the bound,
  because most searches stop early and most swap pairs are rejected without a search.
- **Bigger grids cost more mainly because trips are longer.** Each A* search has more
  cells to cover, while the number of tasks completed stays about the same (20-21).
- **Obstacle hits are almost zero.** Across all three tests there was one hit per ten
  runs, only with a single robot.
- **One robot cannot keep up.** A single robot finishes only 74% of the tasks in the
  run; two robots reach 94%.
- **The system is fast enough for real time.** A 200-turn run takes well under a second,
  about 0.2-0.9 ms per turn at these sizes.

Timings depend on the machine; the medians are close to the means, so a few slow runs do
not distort the averages. Compare the ratios, not the absolute values. The averages are
in `daa_results/*.csv`; the commands above reproduce them.

## Limitations

- The auction is greedy, so its assignment is not guaranteed to be optimal; task swapping
  improves on it but does not guarantee the best assignment either.
- Robots look one move ahead at obstacles. A robot in a dead end, or boxed in by other
  robots, can still be hit.
- New tasks are kept out of obstacle lanes, but an area that can only be reached by
  crossing a lane can still take robots a while to reach. Robots that make no progress
  for 12 turns give the task up and another robot retries later.
