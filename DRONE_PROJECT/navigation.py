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

        goal_x, goal_y = self.waypoints[self.wp_index]
        dist_xy = float(np.hypot(goal_x - current_pos[0], goal_y - current_pos[1]))

        if dist_xy <= config.WAYPOINT_REACH_RADIUS:
            if self.wp_reached_since is None:
                self.wp_reached_since = sim_t
            elif (sim_t - self.wp_reached_since) >= config.WAYPOINT_HOLD_S:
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

        dist_xy = float(np.hypot(goal_x - current_pos[0], goal_y - current_pos[1]))
        blend_radius = max(config.WAYPOINT_REACH_RADIUS * 3.0, 1.2)

        if dist_xy >= blend_radius:
            return goal_x, goal_y

        next_idx = (self.wp_index + 1) % len(self.waypoints)
        next_x, next_y = self.waypoints[next_idx]

        # Poids maximal de 0.35 juste avant d'arriver au waypoint courant
        proximity = 1.0 - max(0.0, dist_xy / blend_radius)
        weight = 0.35 * proximity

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

        target_pos = np.array([eff_x, eff_y, config.TARGET_Z], dtype=float)
        delta = target_pos - current_pos
        dist_3d = float(np.linalg.norm(delta))

        if dist_3d <= 1e-4:
            desired_vel = np.zeros(3, dtype=float)
        else:
            # Rampe de décélération douce quand on s'approche de la cible
            slow_down_radius = max(config.WAYPOINT_REACH_RADIUS * 2.5, 1.0)
            speed_factor = min(1.0, dist_3d / slow_down_radius)
            min_approach_speed = 0.15 if dist_3d > config.WAYPOINT_REACH_RADIUS else 0.0
            target_speed = max(min_approach_speed, config.MOVE_SPEED * speed_factor)
            max_step_speed = min(target_speed, dist_3d / safe_dt)
            desired_vel = (delta / dist_3d) * max_step_speed

        # Limitation d'accélération pour éviter les changements brusques de direction
        max_accel = getattr(config, "MAX_ACCEL", 2.5)
        max_dv = max_accel * safe_dt
        dv = desired_vel - self.prev_vel
        dv_norm = float(np.linalg.norm(dv))
        if dv_norm > max_dv and dv_norm > 1e-9:
            desired_vel = self.prev_vel + (dv / dv_norm) * max_dv

        self.prev_vel = desired_vel.copy()
        return desired_vel