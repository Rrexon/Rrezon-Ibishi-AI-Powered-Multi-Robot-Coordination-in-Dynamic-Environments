"""Load a world from a plain-text map file.

One character per cell, one line per row; the map must be square.

    .        free floor
    #        wall
    R        robot start (robots are numbered in reading order)
    T        task, priority 1
    1 2 3    task with that priority
    > < ^ v  moving obstacle and the direction it starts moving in

Blank lines and lines starting with ';' are ignored, so a map can carry notes.
"""

from environment import Environment

OBSTACLE_DIRECTIONS = {">": (0, 1), "<": (0, -1), "^": (-1, 0), "v": (1, 0)}
TASK_PRIORITIES = {"T": 1, "1": 1, "2": 2, "3": 3}


def parse_map(text, seed=None, task_rate=0.0):
    rows = [line.rstrip("\r\n") for line in text.splitlines()]
    rows = [line for line in rows if line.strip() and not line.lstrip().startswith(";")]
    if not rows:
        raise ValueError("The map is empty")
    size = len(rows)
    if any(len(line) != size for line in rows):
        raise ValueError(f"The map must be square: {size} rows, so every row needs {size} cells")

    walls, robots, tasks, priorities, moving = set(), [], [], {}, []
    for r, line in enumerate(rows):
        for c, char in enumerate(line):
            cell = (r, c)
            if char == ".":
                continue
            if char == "#":
                walls.add(cell)
            elif char == "R":
                robots.append(cell)
            elif char in TASK_PRIORITIES:
                tasks.append(cell)
                priorities[cell] = TASK_PRIORITIES[char]
            elif char in OBSTACLE_DIRECTIONS:
                moving.append((cell, OBSTACLE_DIRECTIONS[char]))
            else:
                raise ValueError(f"Unknown map character {char!r} at row {r}, column {c}")

    return Environment(size, walls, robots, tasks, moving, None, priorities,
                       seed=seed, task_rate=task_rate)


def load_map(path, seed=None, task_rate=0.0):
    with open(path, encoding="utf-8") as handle:
        return parse_map(handle.read(), seed=seed, task_rate=task_rate)
