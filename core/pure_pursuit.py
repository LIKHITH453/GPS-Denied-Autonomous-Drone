import math
import numpy as np
import config


class PurePursuit:
    def __init__(self):
        self.lookahead = config.LOOKAHEAD_MIN
        self.min_lookahead = config.LOOKAHEAD_MIN
        self.max_lookahead = config.LOOKAHEAD_MAX
        self.lookahead_gain = config.LOOKAHEAD_GAIN
        self.linear_vel = 2.0
        self.max_angular_vel = 1.0
        self.current_idx = 0

    def compute(self, x, y, heading, path, current_idx=None):
        if current_idx is not None:
            self.current_idx = current_idx
        if not path or len(path) == 0:
            return 0.0, 0.0, 0.0, self.current_idx

        goal = path[-1]
        goal_dist = math.sqrt((goal[0] - x) ** 2 + (goal[1] - y) ** 2)

        adaptive_lookahead = np.clip(
            self.lookahead + self.lookahead_gain * self.linear_vel,
            self.min_lookahead,
            self.max_lookahead,
        )
        adaptive_lookahead = min(adaptive_lookahead, goal_dist)

        lookahead_point = self._find_lookahead_point(x, y, path, adaptive_lookahead)
        if lookahead_point is None:
            return 0.0, 0.0, 0.0, self.current_idx

        dx = lookahead_point[0] - x
        dy = lookahead_point[1] - y

        cos_theta = math.cos(-heading)
        sin_theta = math.sin(-heading)
        target_x = dx * cos_theta - dy * sin_theta
        target_y = dx * sin_theta + dy * cos_theta

        lookahead_dist = math.sqrt(target_x**2 + target_y**2)
        if lookahead_dist < 0.01:
            return 0.0, 0.0, 0.0, self.current_idx

        curvature = 2.0 * target_y / (lookahead_dist**2)
        v = self.linear_vel
        w = curvature * v
        w = np.clip(w, -self.max_angular_vel, self.max_angular_vel)

        if abs(w) > 0.5:
            v *= 1.0 - abs(w) / self.max_angular_vel

        vx = v * math.cos(heading)
        vy = v * math.sin(heading)

        return vx, vy, w, self.current_idx

    def _find_lookahead_point(self, x, y, path, lookahead_dist):
        closest_idx = self.current_idx
        min_dist = float("inf")
        for i in range(self.current_idx, len(path)):
            d = math.sqrt((path[i][0] - x) ** 2 + (path[i][1] - y) ** 2)
            if d < min_dist:
                min_dist = d
                closest_idx = i
        self.current_idx = closest_idx

        for i in range(closest_idx, len(path)):
            d = math.sqrt((path[i][0] - x) ** 2 + (path[i][1] - y) ** 2)
            if d >= lookahead_dist:
                return (path[i][0], path[i][1])

        return (path[-1][0], path[-1][1])

    def reset(self):
        self.current_idx = 0
