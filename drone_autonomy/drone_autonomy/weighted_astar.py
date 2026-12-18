import heapq
import math
from typing import List, Optional, Tuple


class GridMap:
    """Обгортка над OccupancyGrid (0 - вільно, 100 - зайнято, -1 - невідомо)."""

    def __init__(
        self,
        width: int,
        height: int,
        resolution: float,
        origin_x: float,
        origin_y: float,
        data: List[int],
    ):
        self.width = width
        self.height = height
        self.resolution = resolution
        self.origin_x = origin_x
        self.origin_y = origin_y
        self.data = data

    def world_to_grid(self, x: float, y: float) -> Tuple[int, int]:
        col = math.floor((x - self.origin_x) / self.resolution)
        row = math.floor((y - self.origin_y) / self.resolution)
        return col, row

    def grid_to_world(self, col: int, row: int) -> Tuple[float, float]:
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (row + 0.5) * self.resolution
        return x, y

    def in_bounds(self, col: int, row: int) -> bool:
        return 0 <= col < self.width and 0 <= row < self.height

    def is_occupied(self, col: int, row: int) -> bool:
        if not self.in_bounds(col, row):
            return True
        val = self.data[row * self.width + col]
        return val >= 50  # 100 - зайнято

    def inflate(self, margin_m: float) -> "GridMap":
        """Розширення зайнятих клітинок на безпечний відступ (м)."""
        radius = max(0, math.ceil(margin_m / self.resolution))
        new_data = list(self.data)
        for r in range(self.height):
            for c in range(self.width):
                if self.data[r * self.width + c] >= 50:
                    for dr in range(-radius, radius + 1):
                        for dc in range(-radius, radius + 1):
                            if dr * dr + dc * dc <= radius * radius:
                                nr, nc = r + dr, c + dc
                                if 0 <= nr < self.height and 0 <= nc < self.width:
                                    new_data[nr * self.width + nc] = 100
        return GridMap(
            self.width, self.height, self.resolution,
            self.origin_x, self.origin_y, new_data,
        )


def diagonal_heuristic(a: Tuple[int, int], b: Tuple[int, int]) -> float:
    """Діагональна (октільна) евристика для 8-зв'язної сітки."""
    dx = abs(a[0] - b[0])
    dy = abs(a[1] - b[1])
    return (dx + dy) + (math.sqrt(2.0) - 2.0) * min(dx, dy)


def weighted_astar(
    grid: GridMap,
    start: Tuple[int, int],
    goal: Tuple[int, int],
    weight: float = 1.5,
) -> Tuple[Optional[List[Tuple[int, int]]], int]:
    """
    Weighted A* (алгоритм C: 8 сусідів, діагональна евристика, w=1.5).
    Повертає (шлях_у_клітинках, кількість_розгорнутих_клітин).
    """
    if not grid.in_bounds(*start) or not grid.in_bounds(*goal):
        return None, 0
    if grid.is_occupied(*goal):
        return None, 0

    neighbors = [
        (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
        (1, 1, math.sqrt(2.0)), (1, -1, math.sqrt(2.0)),
        (-1, 1, math.sqrt(2.0)), (-1, -1, math.sqrt(2.0)),
    ]

    open_heap: List[Tuple[float, Tuple[int, int]]] = []
    heapq.heappush(open_heap, (0.0, start))
    came_from = {}
    g_score = {start: 0.0}
    closed = set()
    expanded = 0

    while open_heap:
        _, current = heapq.heappop(open_heap)
        if current in closed:
            continue
        closed.add(current)
        expanded += 1

        if current == goal:
            path = []
            while current in came_from:
                path.append(current)
                current = came_from[current]
            path.append(start)
            path.reverse()
            return path, expanded

        for dc, dr, cost in neighbors:
            nc, nr = current[0] + dc, current[1] + dr
            if not grid.in_bounds(nc, nr) or grid.is_occupied(nc, nr):
                continue
            # Заборона діагонального переходу крізь кут двох зайнятих клітин
            if dc != 0 and dr != 0:
                if grid.is_occupied(current[0] + dc, current[1]) and grid.is_occupied(current[0], current[1] + dr):
                    continue
            nxt = (nc, nr)
            tentative_g = g_score[current] + cost
            if tentative_g < g_score.get(nxt, float("inf")):
                came_from[nxt] = current
                g_score[nxt] = tentative_g
                f_val = tentative_g + weight * diagonal_heuristic(nxt, goal)
                heapq.heappush(open_heap, (f_val, nxt))

    return None, expanded


def simplify_path(path: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
    """Згладжування: видалення зайвих проміжних точок на одній прямій."""
    if len(path) <= 2:
        return path
    result = [path[0]]
    for i in range(1, len(path) - 1):
        dx1 = path[i][0] - result[-1][0]
        dy1 = path[i][1] - result[-1][1]
        dx2 = path[i + 1][0] - path[i][0]
        dy2 = path[i + 1][1] - path[i][1]
        if dx1 * dy2 != dy1 * dx2:
            result.append(path[i])
    result.append(path[-1])
    return result
