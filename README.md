# AI-Powered Multi-Robot Coordination in Dynamic Environments

A team of robots delivers packages on a grid with walls and moving obstacles. New tasks
appear during the run and have priorities (1 routine, 2 important, 3 urgent). The robots
share out the tasks with an auction, plan their routes with A*, avoid the moving
obstacles, settle conflicts by priority, and a reinforcement learning (DQN) policy can
choose the moves of the robots that are working on a task.

The complexity analysis and the measured results are in [DAA_ANALYSIS.md](DAA_ANALYSIS.md).

## How it works

Every turn has three steps (`evaluate.run`):

1. **Allocation** (`allocation.py`). Waiting tasks are auctioned, most urgent first. Each
   free robot bids its path length to the task and the lowest bid wins. An urgent task can
   take a robot away from a less urgent one (pre-emption). Two robots swap tasks when that
   makes their trips at least 2 moves shorter in total. A robot that has not got closer to
   its task for 12 turns gives it up, so another robot can try.
2. **Planning** (`navigation.py`, `astar.py`). Each working robot runs A* to its task and
   takes the first step. Obstacles move in a fixed pattern, so the planner knows where they
   will be in the next two turns and never steps into their path. Idle robots wait, step
   out of a working robot's way, or dodge an oncoming obstacle. With `--rl`, the trained
   Q-network (`rl.py`) picks the move of every robot that has a task, with the A* move as
   one of its inputs.
3. **Step** (`environment.py`). Obstacles move, new tasks may appear, then all robots move
   at once. When two robots want the same cell (or want to swap cells):
   1. a robot that is standing still keeps its cell;
   2. otherwise a robot about to be hit by an obstacle goes first;
   3. otherwise the robot with the higher-priority task goes first (idle counts as 0);
   4. on equal priority the lower robot number goes first.

   The other robot waits that turn.

## Project layout

```
src/
  environment.py   the world: robots, tasks, obstacles, conflict rules, metrics
  allocation.py    auction, pre-emption, task swapping, release of stuck tasks
  navigation.py    one move per robot: A* route, obstacle forecast, giving way
  astar.py         A*, breadth-first distance maps, reachability
  obstacles.py     how a moving obstacle moves, and the lane it patrols
  rl.py            RL: observation, reward, Q-network, move choice
  train.py         DQN training; saves models/rl_policy.pt
  scenarios.py     random worlds, the fixed demo world, the RL world types
  maps.py          load a world from a text map file
  evaluate.py      run(env, turns): the loop every script uses
  main.py          the live viewer (viewer.py draws it)
  baseline.py      average metrics over many worlds
  benchmark.py     runtime as the grid, robots and tasks grow
  charts.py        SVG charts from the benchmark results
  optimality.py    the auction compared with the best possible assignment
  test_*.py        tests, one file per module
maps/warehouse.txt example map
models/rl_policy.pt trained RL policy
daa_results/       benchmark results (CSV) and charts (SVG)
```

## Setup

Python 3 (tested with 3.12).

```
pip install pygame pytest
pip install torch --index-url https://download.pytorch.org/whl/cpu
```

The CPU build of PyTorch is enough. `pip install -r requirements.txt` also works, but
may download the much larger GPU build. PyTorch is only needed for the RL options.

All commands below are run from the `src` folder.

## Running the viewer

```
python main.py                      # a new random world every run
python main.py --seed 42            # replay a world (the seed is shown in the side panel)
python main.py --rl                 # moves of working robots chosen by the trained policy
python main.py --map ../maps/warehouse.txt --task-rate 0.1
python main.py --size 30 --robots 6 --obstacles 8 --task-rate 0.15
python main.py --fixed              # the fixed demo world with scheduled tasks
```

Other options: `--tasks`, `--walls`, `--corners` (robots start near the corners), `--fps`.

Keys: **Space** pause, **N** one step, **R** new world, **+/-** speed, **P** show paths,
**D** show danger zones, **Esc** quit.

## Running the experiments

```
python baseline.py --scenario random --seeds 100        # average metrics, rule-based robots
python baseline.py --scenario hard --first-seed 1000 --seeds 100 --turns 200 --rl
python benchmark.py --sizes 10 20 30 40 --robots 4 --tasks 6 --csv ../daa_results/grid.csv
python charts.py                    # redraw the charts in daa_results/
python optimality.py                # auction vs brute-force optimal assignment
python train.py                     # retrain the RL policy (about 15-25 minutes on a CPU)
python -m pytest                    # all tests
```

`baseline.py --scenario` takes `main` (fixed map plus random obstacles), `random`, or one
of the RL world types `maze`, `crowded`, `hard`. The policy was trained on seeds 0-499,
so test it on seeds from 1000. The exact benchmark commands behind each table are in
`DAA_ANALYSIS.md`.

## Inputs

- **Random worlds** (`scenarios.make_random_scenario`): walls, robot starts, tasks,
  priorities and moving obstacles all come from a seed, so the same seed gives the same
  world.
- **Map files** (`maps.py`): a square text grid, one character per cell. `.` floor,
  `#` wall, `R` robot, `T` task, `1`-`3` task with that priority, `>` `<` `^` `v` moving
  obstacle and its direction. Lines starting with `;` are comments.
- **Reward structure** (constants at the top of `rl.py`): +10 x priority per delivery,
  -50 when hit by an obstacle, -1 when turned back by another robot, -0.1 per turn spent
  on a task.

## Metrics

| Metric | Meaning |
|--------|---------|
| `tasks_completed` | Tasks delivered. |
| `avg_completion_time` | Average turns from a task appearing to its delivery. |
| `slowest_task` | Longest completion time. |
| `completion_rate` | Delivered / (delivered + still open). |
| `tasks_unfinished` | Tasks still open at the end. |
| `oldest_open_task` | Age in turns of the longest-waiting open task. |
| `tasks_per_turn` | Throughput. |
| `efficiency` | Share of turns in which a robot with a task actually moved. |
| `collisions_avoided` | Robot conflicts settled by making one robot wait. |
| `robot_collisions` | Two robots ending a turn on the same cell (always 0). |
| `obstacle_hits` | Times a robot was hit by a moving obstacle. |
| `tasks_released` | Tasks given up by a stuck robot. |
| `tasks_swapped` | Task swaps between robots. |
