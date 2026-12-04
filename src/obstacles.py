from astar import reachable

DIRECTIONS = [(0, 1), (0, -1), (1, 0), (-1, 0)]   # right, left, down, up: how obstacles move


def is_blocked(cell, grid_size, walls):
    row, col = cell
    if not (0 <= row < grid_size and 0 <= col < grid_size):
        return True
    return cell in walls


def move_obstacle(obstacle, grid_size, walls=()):
    position, direction = obstacle
    row, col = position
    d_row, d_col = direction

    if is_blocked((row + d_row, col + d_col), grid_size, walls):
        d_row = -d_row
        d_col = -d_col

    next_cell = (row + d_row, col + d_col)
    if is_blocked(next_cell, grid_size, walls):
        next_cell = position

    return (next_cell, (d_row, d_col))

def obstacle_lane(obstacle, grid_size, walls=()):
    """Every cell an obstacle will ever pass through; its movement repeats, so this ends."""
    seen, lane = set(), set()
    while obstacle not in seen:
        seen.add(obstacle)
        lane.add(obstacle[0])
        obstacle = move_obstacle(obstacle, grid_size, walls)
    return lane


def lane_allowed(lane, lanes, tasks, robots, grid_size, walls):
    """A new lane must not cross a task or cut one off from every robot:
    a task reachable only through a lane may never be safe to reach."""
    if lane & tasks:
        return False
    return tasks <= reachable(robots, walls | lanes | lane, grid_size)
