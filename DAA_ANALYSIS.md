# DAA analysis

This document analyses the algorithms in the simulator: what each one costs in theory,
what was measured when the grid, the team and the workload grow, how close the task
allocation is to the best possible one, and what the reinforcement learning adds.

## Complexity

Let `V` be the number of free grid cells, `R` the number of robots, `K` the number of
waiting tasks and `M` the number of moving obstacles. Every move costs 1, and each cell
has at most four neighbours, so the number of edges is `O(V)`.

**A\* path planning** (`astar.py`). A* with a binary heap takes `O(V log V)` time and
`O(V)` space in the worst case. The heuristic is the Manhattan distance. It never
overestimates the real distance (each move changes the row or the column by 1) and it is
consistent, so the first path A* finds to the goal is a shortest one. In practice a search
stops as soon as it reaches its goal and visits far fewer than `V` cells. A* answers a
one-to-one question: how far is this robot from this cell.

**Distance maps** (`astar.distances_from`). Breadth-first search from one cell gives the
distance to every reachable cell in `O(V)`. Because every move costs 1, cells leave the
queue in order of distance, so BFS gives exactly what Dijkstra's algorithm would, without
the heap. This answers a one-to-many question, and `O(V)` is the lower bound for it: every
cell has to be looked at once.

**Auction** (`allocation.py`). Waiting tasks are auctioned most urgent first; each free
robot bids the length of its shortest path to the task and the lowest bid wins (ties go
to the lower robot number). All bids for one task come from a single BFS outward from the
task, in which other robots and obstacles count as walls: a robot's bid is 1 plus the
smallest distance among its free neighbours, because its shortest path must leave through
one of them. One round costs `O(K V)`, one search per task. An earlier version ran one A*
per robot per task, `O(R K V log V)`; the results are identical (checked on 650 runs and
by a test that compares every bid with A*), and 40 robots on a 50x50 grid went from about
10 to about 4 ms per turn. Pre-emption (an urgent task taking a robot from a less urgent
one) uses the same search, so the bound does not change. The auction is greedy: it never
revisits a decision, so it is fast but not always optimal (see below).

**Task swapping** (`allocation.py`). After the auction, every pair of working robots is
checked: if exchanging their tasks shortens the two trips in total by at least 2 moves,
they swap. There are `O(R^2)` pairs. Each pair is first tested with the Manhattan
distance, an `O(1)` lower bound on the path length; only pairs that pass need A*. Path
lengths are cached, so the worst case is `O(R^2 V log V)`, but the bound rejects almost
every pair and the usual cost is one search per working robot, `O(R V log V)`. Each swap
lowers the total trip length, a whole number, by at least 2, so robots can never swap
back and forth for ever.

**Move planning** (`navigation.py`). Each robot runs A* once towards its task, and once
more only when its first step is unsafe, so planning is `O(R V log V)` per turn. The
obstacle forecast moves each obstacle two steps ahead, `O(M)`.

**Conflict resolution** (`environment.py`). All pairs of robots are compared, `O(R^2)`,
and the check is repeated after each robot that is turned back, at most `R` times, so
`O(R^3)` in the worst case. Conflicts are rare, so the usual cost is `O(R^2)`. A hash map
of target cells would make one pass `O(R)`; it is under 1% of the run time, so the simpler
version is kept.

**Progress tracking** (`environment.py`). To notice a robot that is stuck, the
environment keeps the real path distance from every cell to each task: one BFS per task,
`O(V)`, done once when the task is first assigned, then an `O(1)` lookup per robot per
turn. It uses `O(K V)` memory.

**Obstacle lanes** (`obstacles.py`). An obstacle's movement is fully predictable, so the
set of cells it will ever pass through (its lane) is found by moving it until it returns
to a position and direction it has had before. There are at most `4V` such states, so this
is `O(V)` per obstacle, `O(M V)` once per world. New tasks are only placed in cells the
robots can reach without crossing a lane (one more `O(V)` search), because a task inside
or behind a lane may never be safe to reach.

**Reinforcement learning** (`rl.py`). Each robot with a task builds a fixed-size
observation (a 5x5 window around it in 4 layers, plus 7 numbers about its task: 107 in
all) and the network does about 11,000 multiply-adds (107x64 + 64x64 + 64x5). That is
constant per robot, `O(R)` per turn, whatever the grid size.

**One turn in total:** `O(K V)` for the auction plus `O(R V log V)` for planning in the
usual case; task swapping is `O(R^2 V log V)` only in the worst case.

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
| 10x10 | 0.025 s | 0.024 s | 20.5 | 0.99 | 0.00 |
| 20x20 | 0.055 s | 0.053 s | 21.9 | 0.99 | 0.00 |
| 30x30 | 0.131 s | 0.124 s | 20.5 | 0.95 | 0.00 |
| 40x40 | 0.232 s | 0.230 s | 21.1 | 0.95 | 0.00 |

![Runtime vs grid size](daa_results/grid.svg)

### Number of robots (20x20 grid, 6 initial tasks)

| Robots | Mean runtime | Median | Tasks completed | Completion rate | Obstacle hits |
|---:|---:|---:|---:|---:|---:|
| 1 | 0.043 s | 0.044 s | 15.0 | 0.75 | 0.00 |
| 2 | 0.062 s | 0.060 s | 19.5 | 0.94 | 0.00 |
| 4 | 0.050 s | 0.048 s | 21.9 | 0.99 | 0.00 |
| 8 | 0.053 s | 0.054 s | 22.5 | 0.98 | 0.00 |

![Runtime vs robots](daa_results/robots.svg)

### Number of initial tasks (20x20 grid, 4 robots)

| Initial tasks | Mean runtime | Median | Tasks completed | Completion rate | Obstacle hits |
|---:|---:|---:|---:|---:|---:|
| 1 | 0.038 s | 0.038 s | 15.5 | 0.98 | 0.00 |
| 3 | 0.040 s | 0.036 s | 16.1 | 0.99 | 0.00 |
| 6 | 0.050 s | 0.048 s | 21.9 | 0.99 | 0.00 |
| 12 | 0.069 s | 0.072 s | 28.3 | 0.99 | 0.00 |

![Runtime vs tasks](daa_results/tasks.svg)

### A large team

`python benchmark.py --sizes 50 --robots 40 --tasks 40 --seeds 5 --repetitions 1` (40
robots on a 50x50 grid): 0.71 s per 200-turn run, about 3.5 ms per turn. Every task was
completed (58 per run on average) and there were no obstacle hits.

## How far the auction is from the optimum

`optimality.py` gives each of 100 random worlds as many tasks as robots and compares the
total path length chosen by the auction with the best possible assignment, found by brute
force over every way to match robots to tasks (`n!` matchings for `n` robots). Both use
the same path lengths.

```powershell
python optimality.py
```

| Robots | Auction alone | After swapping | Optimal after swapping | Brute force | Auction |
|---:|---:|---:|---:|---:|---:|
| 2 | +5.2% | +0.0% | 100% | 0.47 ms | 1.49 ms |
| 3 | +9.7% | +1.1% | 93% | 1.12 ms | 2.34 ms |
| 4 | +9.1% | +1.4% | 91% | 2.10 ms | 3.27 ms |
| 5 | +13.5% | +1.6% | 84% | 3.24 ms | 4.03 ms |
| 6 | +14.8% | +1.9% | 78% | 5.30 ms | 4.74 ms |
| 7 | +16.0% | +2.2% | 72% | 11.75 ms | 5.30 ms |
| 8 | +14.5% | +1.6% | 74% | 57.56 ms | 6.16 ms |

The greedy auction alone is 5-16% above the optimum: it fixes the most urgent task first
and never changes its mind. Task swapping, a local repair, brings it within 0-2.2%, and to
the exact optimum in 72-100% of worlds. Both timing columns include the path searches,
which dominate small teams (the auction's BFS covers the whole grid once per task, brute
force runs `n^2` short A* searches). From 7 robots the `n!` matchings take over: brute
force grows about 5 times per extra robot, while the auction stays polynomial. The
Hungarian algorithm would find the optimum in `O(n^3)`, but the brief asks for an auction,
and allocation runs again every turn as tasks arrive.

## Reinforcement learning

**What it does.** One Q-network, shared by all robots, picks the move (up, down, left,
right or stay) of every robot that has a task. Its input includes the move A* suggests,
so it is combined with path planning rather than replacing it. The auction still assigns
tasks, idle robots keep the rule-based behaviour (wait, dodge, give way), and the
conflict rules in `env.step` still prevent robot collisions whatever the network picks.

**Training.** Deep Q-learning (`train.py`): replay buffer of 50,000 transitions, batches
of 64, discount 0.95, Adam with learning rate 0.001, target network copied every 500
learning steps, exploration falling from 100% to 5% random moves over the first 60% of
2000 episodes of 100 turns. Episodes rotate through four world types on seeds 0-499. One
training run took about 15 minutes on a laptop CPU. The reward is +10 x priority per
delivery, -50 per obstacle hit, -1 for losing a conflict with another robot and -0.1 per
turn spent on a task.

**Method.** The final design and reward were chosen on validation worlds (seeds
500-599); the results below are on test worlds (seeds 1000-1099), which were never used
for any decision. Each world type is 100 worlds of 200 turns:

- normal: 20x20, 3 robots, 8 wall segments, 4 moving obstacles (all types start with 3
  tasks, and a new task appears with probability 0.08 per turn)
- maze: as normal with 30 wall segments
- crowded: 10x10, 8 robots, 4 wall segments, 3 moving obstacles
- hard: 12x12, 8 robots, 8 wall segments, 6 moving obstacles

```powershell
python baseline.py --scenario hard --first-seed 1000 --seeds 100 --turns 200
python baseline.py --rl --scenario hard --first-seed 1000 --seeds 100 --turns 200
```

| World | Rules: done / hits | Trained network | Untrained network | Random moves |
|---|---:|---:|---:|---:|
| normal | 18.60 / 0.00 | 18.54 / 0.04 | 0.11 / 2.70 | 4.66 / 7.26 |
| maze | 18.26 / 0.00 | 18.12 / 0.17 | 0.12 / 3.70 | 4.52 / 7.18 |
| crowded | 18.26 / 0.51 | 18.23 / 0.55 | 1.42 / 25.45 | 14.36 / 20.50 |
| hard | 19.78 / 1.49 | 19.77 / 1.64 | 1.07 / 39.86 | 14.66 / 34.61 |

"Done" is tasks completed per run and "hits" obstacle hits per run. The rules and
trained-network rows are reproduced by `baseline.py`; the untrained and random rows were
measured once with a short script that is not part of the project.

**What it shows.** Training is what makes the network work: untrained, it almost never
delivers; trained, it completes as many tasks as the rule-based robots on every world
type (within 0.8%), with nearly the same completion rate. Its move differs from the A*
move in about 5-14% of turns, so it is not simply copying A*. It does not beat the rules: it has
slightly more obstacle hits (0.17 against 0.00 per run on mazes, 1.64 against 1.49 on hard
worlds, where the difference is within the variation between worlds).

**Experiments that were not kept.**

- An earlier design let the network choose only between following A*, waiting and
  stepping aside. An untrained network then did as well as the trained one (hard worlds:
  19.77 against 19.79 tasks done), so the learning added nothing measurable.
- Letting the network move idle robots too made them wander into obstacles (hard
  validation worlds: 6.58 hits per run against 0.84 for the rules). An idle robot has no
  deliveries to learn from, only rare hit penalties.
- A shared team reward, where half of each robot's reward is the team average, was
  trained and validated. It was slightly worse than individual rewards (maze 17.53
  against 17.81 tasks done, hard 1.06 against 0.81 hits, lower efficiency on all four
  types), so `TEAM_SHARE` is 0.
- Hit penalties of -5, -20 and -50 were compared on the earlier design; none was clearly
  better and -50 was kept.

## What the numbers show

- **Runtime grows as the analysis predicts.** From 20x20 to 40x40 the grid has 4 times
  as many cells and the runtime grows 4.2 times, close to linear in `V`: every auction
  and distance map is one `O(V)` BFS.
- **More robots cost almost nothing.** 8 robots take only 1.24 times as long as one,
  because the auction makes one search per task, not one per robot. Two robots are slower
  than four because both are busy almost all the time, so the swap check runs A* for both
  trips every turn (185 A* searches per run against 91 with four robots).
- **More tasks cost a little more.** 12 initial tasks take 1.8 times as long as one.
- **No obstacle hits** in any of the 600 benchmark runs.
- **One robot cannot keep up.** A single robot finishes 75% of the tasks; two reach 94%.
- **It is fast enough for real time.** About 0.1-1.2 ms per turn at these sizes, and
  about 3.5 ms per turn with 40 robots on a 50x50 grid.
- **The allocation is close to optimal.** Within 0-2.2% of the best assignment after
  task swapping, at a fraction of the cost of finding the optimum.

Timings depend on the machine; the medians are close to the means, so a few slow runs do
not distort the averages. Compare the ratios, not the absolute values. The averages are
in `daa_results/*.csv`; the commands above reproduce them.

## Limitations

- The auction is greedy, so its assignment is not guaranteed to be optimal; task swapping
  brings it within about 2% but does not guarantee the best assignment either.
- Robots look one move ahead at obstacles. A robot in a dead end, or boxed in by other
  robots, can still be hit; this causes nearly all hits on crowded maps.
- The reinforcement learning matches the rule-based robots but does not beat them, and
  each robot is rewarded for its own results: cooperation comes mainly from the auction
  and the conflict rules.
- Tasks written in a hand-made map file are not checked for reachability, so a badly
  designed map can still cut a task off.
