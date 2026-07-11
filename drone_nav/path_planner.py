import heapq
import math
import time
from config import GRID_RESOLUTION, OBSTACLE_THRESHOLD, OCCUPANCY_TIMEOUT, GEOFENCE


class OccupancyGrid:
    def __init__(self):
        self.resolution = GRID_RESOLUTION
        self.obstacle_threshold = OBSTACLE_THRESHOLD
        self._grid = {}
        self._timestamps = {}

    def world_to_grid(self, x, y):
        return (int(round(x / self.resolution)), int(round(y / self.resolution)))

    def grid_to_world(self, gx, gy):
        return (gx * self.resolution, gy * self.resolution)

    def update(self, x, y, occupied):
        gx, gy = self.world_to_grid(x, y)
        key = (gx, gy)
        self._grid[key] = occupied
        self._timestamps[key] = time.time()

    def is_occupied(self, x, y):
        gx, gy = self.world_to_grid(x, y)
        key = (gx, gy)
        if key not in self._grid:
            return False
        now = time.time()
        if now - self._timestamps.get(key, 0) > OCCUPANCY_TIMEOUT:
            del self._grid[key]
            return False
        return self._grid[key]

    def is_collision(self, x, y, z):
        if not (GEOFENCE["x_min"] <= x <= GEOFENCE["x_max"]):
            return True
        if not (GEOFENCE["y_min"] <= y <= GEOFENCE["y_max"]):
            return True
        if z > GEOFENCE["z_max"]:
            return True
        return self.is_occupied(x, y)


class DStarLite:
    def __init__(self, grid):
        self.grid = grid
        self.km = 0.0

    def plan(self, start, goal):
        sx, sy = self.grid.world_to_grid(start[0], start[1])
        gx, gy = self.grid.world_to_grid(goal[0], goal[1])
        open_set = []
        g_score = {}
        f_score = {}
        came_from = {}
        start_key = (sx, sy)
        goal_key = (gx, gy)
        g_score[start_key] = 0.0
        f_score[start_key] = self._heuristic(start_key, goal_key)
        heapq.heappush(open_set, (f_score[start_key], start_key))
        while open_set:
            _, current = heapq.heappop(open_set)
            if current == goal_key:
                return self._reconstruct_path(came_from, current)
            for neighbor in self._neighbors(current):
                tx, ty = self.grid.grid_to_world(neighbor[0], neighbor[1])
                if self.grid.is_collision(tx, ty, 0):
                    continue
                tentative_g = g_score[current] + self._cost(current, neighbor)
                if tentative_g < g_score.get(neighbor, float("inf")):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f = tentative_g + self._heuristic(neighbor, goal_key)
                    heapq.heappush(open_set, (f, neighbor))
        return [goal]

    def _heuristic(self, a, b):
        return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2)

    def _cost(self, a, b):
        return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) * self.grid.resolution

    def _neighbors(self, node):
        x, y = node
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                yield (x + dx, y + dy)

    def _reconstruct_path(self, came_from, current):
        path = []
        while current in came_from:
            path.append(self.grid.grid_to_world(current[0], current[1]))
            current = came_from[current]
        path.append(self.grid.grid_to_world(current[0], current[1]))
        path.reverse()
        return path
