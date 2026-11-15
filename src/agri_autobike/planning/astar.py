from heapq import heappop, heappush
from itertools import count, pairwise

from agri_autobike.planning.grid import OccupancyGrid

_NEIGHBORS = (
    (-1, 0, 1.0),
    (1, 0, 1.0),
    (0, -1, 1.0),
    (0, 1, 1.0),
    (-1, -1, 2**0.5),
    (-1, 1, 2**0.5),
    (1, -1, 2**0.5),
    (1, 1, 2**0.5),
)


def _heuristic(a: tuple[int, int], b: tuple[int, int]) -> float:
    dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
    return max(dx, dy) + (2**0.5 - 1) * min(dx, dy)


def _line_cells(a: tuple[int, int], b: tuple[int, int]) -> list[tuple[int, int]]:
    x0, y0 = a
    x1, y1 = b
    dx, dy = abs(x1 - x0), abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    error = dx - dy
    cells = []
    while True:
        cells.append((x0, y0))
        if (x0, y0) == (x1, y1):
            return cells
        doubled = 2 * error
        if doubled > -dy:
            error -= dy
            x0 += sx
        if doubled < dx:
            error += dx
            y0 += sy


def _visible(grid: OccupancyGrid, a: tuple[int, int], b: tuple[int, int]) -> bool:
    cells = _line_cells(a, b)
    if not all(grid.contains(cell) and not grid.occupied[cell[1], cell[0]] for cell in cells):
        return False
    for first, second in pairwise(cells):
        dx, dy = second[0] - first[0], second[1] - first[1]
        if dx and dy and (
            grid.occupied[first[1], first[0] + dx]
            or grid.occupied[first[1] + dy, first[0]]
        ):
            return False
    return True


def _smooth(grid: OccupancyGrid, cells: list[tuple[int, int]]) -> list[tuple[int, int]]:
    if len(cells) < 3:
        return cells
    smoothed = [cells[0]]
    anchor = 0
    while anchor < len(cells) - 1:
        candidate = len(cells) - 1
        while candidate > anchor + 1 and not _visible(grid, cells[anchor], cells[candidate]):
            candidate -= 1
        smoothed.append(cells[candidate])
        anchor = candidate
    return smoothed


def astar_path(
    grid: OccupancyGrid,
    start_m: tuple[float, float],
    goal_m: tuple[float, float],
) -> list[tuple[float, float]] | None:
    start, goal = grid.world_to_cell(*start_m), grid.world_to_cell(*goal_m)
    if not grid.contains(start) or not grid.contains(goal):
        return None
    if grid.occupied[start[1], start[0]] or grid.occupied[goal[1], goal[0]]:
        return None

    sequence = count()
    frontier: list[tuple[float, int, tuple[int, int]]] = []
    heappush(frontier, (_heuristic(start, goal), next(sequence), start))
    came_from: dict[tuple[int, int], tuple[int, int] | None] = {start: None}
    cost = {start: 0.0}
    while frontier:
        _, _, current = heappop(frontier)
        if current == goal:
            cells = []
            cursor: tuple[int, int] | None = goal
            while cursor is not None:
                cells.append(cursor)
                cursor = came_from[cursor]
            cells.reverse()
            return [grid.cell_to_world(cell) for cell in _smooth(grid, cells)]

        for dx, dy, step_cost in _NEIGHBORS:
            neighbor = current[0] + dx, current[1] + dy
            if not grid.contains(neighbor) or grid.occupied[neighbor[1], neighbor[0]]:
                continue
            if dx and dy and (
                grid.occupied[current[1], current[0] + dx]
                or grid.occupied[current[1] + dy, current[0]]
            ):
                continue
            new_cost = cost[current] + step_cost
            if new_cost >= cost.get(neighbor, float("inf")):
                continue
            cost[neighbor] = new_cost
            came_from[neighbor] = current
            priority = new_cost + _heuristic(neighbor, goal)
            heappush(frontier, (priority, next(sequence), neighbor))
    return None
