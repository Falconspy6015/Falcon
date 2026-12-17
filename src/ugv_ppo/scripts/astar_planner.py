#!/usr/bin/env python3
import heapq
import math
from typing import List, Tuple

import numpy as np


OBSTACLES = [
    (-3.8, -6.2, 6.2, 3.8), (-1.3, -2.7, 4.7, -0.2), (-0.3, -4.2, 2.7, 1.3),
    (-0.8, -4.2, -2.3, -4.2), (-1.3, -3.7, -0.8, -2.7), (4.2, 0.8, -1.8, -3.2),
    (4, 2.5, 0.7, -3.2), (6.2, 3.8, -3.3, -4.2), (4.2, 1.3, 3.7, 1.5), (-3.0, -7.2, 0.5, -1.5),
]


def check_pos(x: float, y: float) -> bool:
    if any(x1 > x > x2 and y1 > y > y2 for x1, x2, y1, y2 in OBSTACLES) or not (-4.5 <= x <= 4.5 and -4.5 <= y <= 4.5):
        return False
    return True


class GridAStarPlanner:
    """Lightweight 2D A* sub-goal planner for guiding reactive PPO around large obstacles."""

    def __init__(self, x_min: float = -4.5, x_max: float = 4.5, res: float = 0.15, inflate: float = 0.15):
        self.x_min = x_min
        self.x_max = x_max
        self.res = res
        self.size = int(round((x_max - x_min) / res)) + 1
        self.grid = np.zeros((self.size, self.size), dtype=bool)
        self._cached_path: List[Tuple[float, float]] = []
        self._cached_goal: Tuple[float, float] = (None, None)
        self._wp_idx: int = 0

        offsets = [(dx, dy) for dx in (-inflate, 0.0, inflate) for dy in (-inflate, 0.0, inflate)]
        for ix in range(self.size):
            wx = self.x_min + ix * self.res
            for iy in range(self.size):
                wy = self.x_min + iy * self.res
                if any(not check_pos(wx + ox, wy + oy) for ox, oy in offsets):
                    self.grid[ix, iy] = True

    def _to_grid(self, x: float, y: float) -> Tuple[int, int]:
        ix = int(np.clip(round((x - self.x_min) / self.res), 0, self.size - 1))
        iy = int(np.clip(round((y - self.x_min) / self.res), 0, self.size - 1))
        return ix, iy

    def _to_world(self, ix: int, iy: int) -> Tuple[float, float]:
        return self.x_min + ix * self.res, self.x_min + iy * self.res

    def plan(self, sx: float, sy: float, gx: float, gy: float) -> List[Tuple[float, float]]:
        start = self._to_grid(sx, sy)
        goal = self._to_grid(gx, gy)
        if start == goal:
            return [(gx, gy)]

        neighbors = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                     (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
        open_set = [(0.0, start)]
        came_from = {}
        g_score = {start: 0.0}

        while open_set:
            _, cur = heapq.heappop(open_set)
            if cur == goal:
                path = []
                while cur in came_from:
                    path.append(self._to_world(*cur))
                    cur = came_from[cur]
                path.reverse()
                return path if path else [(gx, gy)]

            for dx, dy, cost in neighbors:
                nx, ny = cur[0] + dx, cur[1] + dy
                if not (0 <= nx < self.size and 0 <= ny < self.size):
                    continue
                if self.grid[nx, ny] and (nx, ny) != goal and (nx, ny) != start:
                    continue
                tentative = g_score[cur] + cost
                if tentative < g_score.get((nx, ny), float("inf")):
                    came_from[(nx, ny)] = cur
                    g_score[(nx, ny)] = tentative
                    h = math.hypot(goal[0] - nx, goal[1] - ny)
                    heapq.heappush(open_set, (tentative + h, (nx, ny)))

        return [(gx, gy)]

    def reset_path(self):
        self._cached_path = []
        self._cached_goal = (None, None)
        self._wp_idx = 0

    def get_subgoal(
        self, rx: float, ry: float, gx: float, gy: float, lookahead_dist: float = 1.2
    ) -> Tuple[float, float]:
        if not self._cached_path or self._cached_goal != (gx, gy):
            full_path = self.plan(rx, ry, gx, gy)
            self._cached_path = full_path + [(gx, gy)]
            self._cached_goal = (gx, gy)
            self._wp_idx = 0

        # Never backtrack: jump to the closest waypoint ahead, then look ahead along the path
        dists = [math.hypot(px - rx, py - ry) for px, py in self._cached_path[self._wp_idx:]]
        if dists:
            self._wp_idx += int(np.argmin(dists))
        while self._wp_idx < len(self._cached_path) - 1:
            wx, wy = self._cached_path[self._wp_idx]
            if math.hypot(wx - rx, wy - ry) < lookahead_dist:
                self._wp_idx += 1
            else:
                break
        return self._cached_path[self._wp_idx]
