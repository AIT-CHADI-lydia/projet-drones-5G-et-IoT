# navigation.py — Gestion des waypoints et des trajectoires fluides

import numpy as np
import config


class Navigator:
    def __init__(self, drone_name: str):
        self.name = drone_name
        self.waypoints = config.PATROL_ROUTES.get(drone_name, config.DEFAULT_ROUTE)
        self.wp_index = 0
        self.wp_reached_since = None
        self.prev_vel = np.zeros(3, dtype=float)

    def reset(self):
        self.wp_index = 0
        self.wp_reached_since = None
        self.prev_vel = np.zeros(3, dtype=float)

    def update_goal_xy(self, current_pos: np.ndarray, sim_t: float):
        goal_x, goal_y = float(current_pos[0]), float(current_pos[1])

        if not config.ENABLE_PATROL or len(self.waypoints) == 0:
            return goal_x, goal_y

        reach_radius = max(float(getattr(config, "WAYPOINT_REACH_RADIUS", 1.5)), 1.5)
        hold_s = float(getattr(config, "WAYPOINT_HOLD_S", 0.15))

        goal_x, goal_y = self.waypoints[self.wp_index]
        dist_to_goal = float(np.hypot(goal_x - current_pos[0], goal_y - current_pos[1]))

        if dist_to_goal <= reach_radius:
            if self.wp_reached_since is None:
                self.wp_reached_since = sim_t
            elif (sim_t - self.wp_reached_since) >= hold_s:
                self.wp_index = (self.wp_index + 1) % len(self.waypoints)
                self.wp_reached_since = None
                goal_x, goal_y = self.waypoints[self.wp_index]
        else:
            self.wp_reached_since = None

        return float(goal_x), float(goal_y)

    def _blended_target_xy(self, current_pos: np.ndarray, goal_x: float, goal_y: float):
        """Mélange légèrement le waypoint courant avec le suivant à l'approche pour arrondir les virages."""
        if len(self.waypoints) < 2 or self.wp_reached_since is not None:
            return goal_x, goal_y

        reach_radius = max(float(getattr(config, "WAYPOINT_REACH_RADIUS", 1.5)), 1.5)
        dist_xy = float(np.hypot(goal_x - current_pos[0], goal_y - current_pos[1]))
        blend_radius = max(reach_radius * 1.6, 2.2)

        if dist_xy >= blend_radius:
            return goal_x, goal_y

        next_idx = (self.wp_index + 1) % len(self.waypoints)
        next_x, next_y = self.waypoints[next_idx]

        proximity = 1.0 - max(0.0, dist_xy / blend_radius)
        weight = 0.25 * proximity

        blended_x = (1.0 - weight) * goal_x + weight * next_x
        blended_y = (1.0 - weight) * goal_y + weight * next_y
        return float(blended_x), float(blended_y)

    def compute_patrol_velocity(
        self,
        current_pos: np.ndarray,
        goal_x: float,
        goal_y: float,
        dt: float,
    ) -> np.ndarray:
        safe_dt = max(dt, 1e-6)
        eff_x, eff_y = self._blended_target_xy(current_pos, goal_x, goal_y)

        dx = eff_x - float(current_pos[0])
        dy = eff_y - float(current_pos[1])
        dist_xy = float(np.hypot(dx, dy))

        if dist_xy <= 1e-4:
            desired_vel = np.zeros(3, dtype=float)
        else:
            slow_down_radius = 1.2
            speed_factor = max(0.65, min(1.0, dist_xy / slow_down_radius))
            target_speed = max(0.85, config.MOVE_SPEED * speed_factor)
            step_speed = min(target_speed, dist_xy / safe_dt)
            desired_vel = np.array([
                (dx / dist_xy) * step_speed,
                (dy / dist_xy) * step_speed,
                0.0,
            ], dtype=float)

        max_accel = max(float(getattr(config, "MAX_ACCEL", 2.5)), 4.0)
        max_dv = max_accel * safe_dt
        dv = desired_vel - self.prev_vel
        dv_norm = float(np.linalg.norm(dv))
        if dv_norm > max_dv and dv_norm > 1e-9:
            desired_vel = self.prev_vel + (dv / dv_norm) * max_dv

        self.prev_vel = desired_vel.copy()
        return desired_vel