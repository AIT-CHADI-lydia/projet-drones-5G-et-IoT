
# navigation.py
# Gestion des waypoints, trajectoires et navigation dynamique

import numpy as np
import config


class Navigator:

    def __init__(self, drone_name: str):

        self.name = drone_name

        self.role = config.DRONE_ROLES.get(
            drone_name, "UNKNOWN"
        )

        self.zone = config.DRONE_ZONES.get(
            drone_name, "unknown"
        )

        self.waypoints = config.PATROL_ROUTES.get(
            drone_name,
            config.DEFAULT_ROUTE
        )

        self.wp_index = 0
        self.wp_reached_since = None

        self.prev_vel = np.zeros(3, dtype=float)

        self.mode = "PATROL"
        self.mission_id = None
        self.target_id = None
        self.dynamic_target = None

        self.mission_speed = config.MISSION_MOVE_SPEED

        self.saved_wp_index = 0

        self.flight_bounds = config.DRONE_FLIGHT_BOUNDS.get(
            drone_name,
            {
                "x": config.SAFE_X_BOUNDS,
                "y": config.SAFE_Y_BOUNDS,
            }
        )

    # ========================================================
    # REINITIALISATION
    # ========================================================

    def reset(self):

        self.wp_index = 0
        self.wp_reached_since = None

        self.prev_vel = np.zeros(3, dtype=float)

        self.mode = "PATROL"

        self.mission_id = None
        self.target_id = None
        self.dynamic_target = None

        self.saved_wp_index = 0

    # ========================================================
    # VALIDATION D'UNE POSITION
    # ========================================================

    @staticmethod
    def _valid_position(position):

        if position is None:
            return False

        try:

            pos = np.asarray(
                position,
                dtype=float
            )

            return (
                pos.shape in {(2,), (3,)}
                and np.all(np.isfinite(pos))
            )

        except (TypeError, ValueError):

            return False

    # ========================================================
    # LIMITATION DE LA CIBLE A LA ZONE DE VOL
    # ========================================================

    def _clamp_target(self, position):

        if not self._valid_position(position):
            return None

        x_min, x_max = self.flight_bounds["x"]
        y_min, y_max = self.flight_bounds["y"]

        margin = config.MISSION_BOUNDARY_MARGIN_M

        x = float(np.clip(
            position[0],
            x_min + margin,
            x_max - margin
        ))

        y = float(np.clip(
            position[1],
            y_min + margin,
            y_max - margin
        ))

        return np.array(
            [x, y, config.TARGET_Z],
            dtype=float
        )

    # ========================================================
    # VERIFICATION DES ZONES INTERDITES AU VOL
    # ========================================================

    @staticmethod
    def _is_safe_target(position):

        if position is None:
            return False

        for cx, cy, radius in config.FORBIDDEN_ZONES:

            distance = np.hypot(
                position[0] - cx,
                position[1] - cy
            )

            if distance <= radius + 0.5:
                return False

        return True

    # ========================================================
    # CHANGEMENT DU MODE DE NAVIGATION
    # ========================================================

    def set_navigation_command(self, command):

        if not isinstance(command, dict):
            return False

        new_mode = command.get(
            "mode", "PATROL"
        )

        valid_modes = {
            "PATROL",
            "FOLLOW_TARGET",
            "VERIFY_ZONE",
            "MONITOR_ACCESS",
            "INTERCEPT",
            "RETURN_TO_PATROL",
            "HOLD",
            "EMERGENCY",
        }

        if new_mode not in valid_modes:
            return False

        previous_mode = self.mode

        # Memoriser le waypoint avant une mission

        if (
            previous_mode == "PATROL"
            and new_mode != "PATROL"
        ):

            self.saved_wp_index = self.wp_index

            self.wp_reached_since = None

        # Reprise de la patrouille

        if new_mode in {
            "PATROL",
            "RETURN_TO_PATROL"
        }:

            if previous_mode != "PATROL":

                if self.waypoints:

                    self.wp_index = (
                        self.saved_wp_index
                        % len(self.waypoints)
                    )

                self.wp_reached_since = None

            self.mode = "PATROL"

            self.mission_id = None
            self.target_id = None
            self.dynamic_target = None

        # Maintien de position ou urgence

        elif new_mode in {
            "HOLD",
            "EMERGENCY"
        }:

            self.mode = new_mode

            self.mission_id = command.get(
                "mission_id"
            )

            self.target_id = command.get(
                "target_id"
            )

            self.dynamic_target = None

        # Navigation dynamique pendant une mission

        else:

            position = command.get(
                "target_position"
            )

            target = self._clamp_target(
                position
            )

            if not self._is_safe_target(target):

                self.mode = "HOLD"
                self.dynamic_target = None

                return False

            self.mode = new_mode

            self.dynamic_target = target

            self.mission_id = command.get(
                "mission_id"
            )

            self.target_id = command.get(
                "target_id"
            )

            try:

                speed = float(command.get(
                    "speed",
                    config.MISSION_MOVE_SPEED
                ))

                if not np.isfinite(speed):

                    speed = config.MISSION_MOVE_SPEED

            except (TypeError, ValueError):

                speed = config.MISSION_MOVE_SPEED

            self.mission_speed = float(np.clip(
                speed,
                0.0,
                config.MAX_PID_SPEED
            ))

        if previous_mode != self.mode:

            print(
                f"[{self.name}][NAV] "
                f"{previous_mode} -> {self.mode}"
            )

        return True

    # ========================================================
    # MISE A JOUR DU WAYPOINT DE PATROUILLE
    # ========================================================

    def update_goal_xy(
        self,
        current_pos: np.ndarray,
        sim_t: float
    ):

        goal_x = float(current_pos[0])
        goal_y = float(current_pos[1])

        if (
            not config.ENABLE_PATROL
            or len(self.waypoints) == 0
        ):

            return goal_x, goal_y

        reach_radius = max(
            float(config.WAYPOINT_REACH_RADIUS),
            1.5
        )

        hold_s = config.WAYPOINT_HOLD_S

        goal_x, goal_y = self.waypoints[
            self.wp_index
        ]

        dist_to_goal = float(np.hypot(
            goal_x - current_pos[0],
            goal_y - current_pos[1]
        ))

        if dist_to_goal <= reach_radius:

            if self.wp_reached_since is None:

                self.wp_reached_since = sim_t

            elif (
                sim_t - self.wp_reached_since
                >= hold_s
            ):

                self.wp_index = (
                    self.wp_index + 1
                ) % len(self.waypoints)

                self.wp_reached_since = None

                goal_x, goal_y = self.waypoints[
                    self.wp_index
                ]

        else:

            self.wp_reached_since = None

        return float(goal_x), float(goal_y)

    # ========================================================
    # LISSAGE DES TRAJECTOIRES DE PATROUILLE
    # ========================================================

    def _blended_target_xy(
        self,
        current_pos,
        goal_x,
        goal_y
    ):

        if (
            len(self.waypoints) < 2
            or self.wp_reached_since is not None
        ):

            return goal_x, goal_y

        reach_radius = max(
            float(config.WAYPOINT_REACH_RADIUS),
            1.5
        )

        dist_xy = float(np.hypot(
            goal_x - current_pos[0],
            goal_y - current_pos[1]
        ))

        blend_radius = max(
            reach_radius * 1.6,
            2.2
        )

        if dist_xy >= blend_radius:

            return goal_x, goal_y

        next_idx = (
            self.wp_index + 1
        ) % len(self.waypoints)

        next_x, next_y = self.waypoints[
            next_idx
        ]

        proximity = 1.0 - max(
            0.0,
            dist_xy / blend_radius
        )

        weight = 0.25 * proximity

        blended_x = (
            (1.0 - weight) * goal_x
            + weight * next_x
        )

        blended_y = (
            (1.0 - weight) * goal_y
            + weight * next_y
        )

        return (
            float(blended_x),
            float(blended_y)
        )

    # ========================================================
    # LIMITATION DE L'ACCELERATION
    # ========================================================

    def _limit_acceleration(
        self,
        desired_vel,
        dt
    ):

        safe_dt = max(float(dt), 1e-6)

        max_accel = float(config.MAX_ACCEL)

        max_dv = max_accel * safe_dt

        dv = desired_vel - self.prev_vel

        dv_norm = float(
            np.linalg.norm(dv)
        )

        if dv_norm > max_dv and dv_norm > 1e-9:

            desired_vel = (
                self.prev_vel
                + (dv / dv_norm) * max_dv
            )

        desired_vel[2] = 0.0

        speed = float(
            np.linalg.norm(desired_vel[:2])
        )

        if speed > config.MAX_PID_SPEED:

            desired_vel[:2] *= (
                config.MAX_PID_SPEED / speed
            )

        self.prev_vel = desired_vel.copy()

        return desired_vel

    # ========================================================
    # CALCUL DE LA VITESSE DE PATROUILLE
    # ========================================================

    def compute_patrol_velocity(
        self,
        current_pos: np.ndarray,
        goal_x: float,
        goal_y: float,
        dt: float
    ) -> np.ndarray:

        if not config.ENABLE_PATROL:

            return self.compute_hold_velocity(dt)

        safe_dt = max(dt, 1e-6)

        eff_x, eff_y = self._blended_target_xy(
            current_pos,
            goal_x,
            goal_y
        )

        dx = eff_x - float(current_pos[0])
        dy = eff_y - float(current_pos[1])

        dist_xy = float(
            np.hypot(dx, dy)
        )

        if dist_xy <= 1e-4:

            desired_vel = np.zeros(
                3, dtype=float
            )

        else:

            slow_down_radius = 1.2

            speed_factor = max(
                0.65,
                min(
                    1.0,
                    dist_xy / slow_down_radius
                )
            )

            target_speed = (
                config.MOVE_SPEED * speed_factor
            )

            step_speed = min(
                target_speed,
                dist_xy / safe_dt
            )

            desired_vel = np.array([
                (dx / dist_xy) * step_speed,
                (dy / dist_xy) * step_speed,
                0.0,
            ], dtype=float)

        return self._limit_acceleration(
            desired_vel,
            dt
        )

    # ========================================================
    # CALCUL DE LA VITESSE PENDANT UNE MISSION
    # ========================================================

    def compute_mission_velocity(
        self,
        current_pos,
        dt
    ):

        if self.dynamic_target is None:

            return self.compute_hold_velocity(dt)

        safe_dt = max(float(dt), 1e-6)

        current_pos = np.asarray(
            current_pos,
            dtype=float
        )

        delta = (
            self.dynamic_target[:2]
            - current_pos[:2]
        )

        distance = float(
            np.linalg.norm(delta)
        )

        # Arret progressif a proximite de la cible

        if self.mode == "FOLLOW_TARGET":

            reach_radius = 0.20

        else:

            reach_radius = min(
                config.MISSION_REACH_RADIUS_M,
                0.30
            )

        if distance <= reach_radius:

            return self.compute_hold_velocity(dt)

        direction = delta / distance

        slow_down_radius = 2.0

        speed_factor = min(
            1.0,
            distance / slow_down_radius
        )

        target_speed = (
            self.mission_speed * speed_factor
        )

        # Limitation de la vitesse selon la distance
        # disponible pour freiner

        braking_speed = np.sqrt(
            2.0
            * config.MAX_ACCEL
            * max(0.0, distance - reach_radius)
        )

        target_speed = min(
            target_speed,
            braking_speed,
            distance / safe_dt
        )

        desired_vel = np.array([
            direction[0] * target_speed,
            direction[1] * target_speed,
            0.0,
        ], dtype=float)

        return self._limit_acceleration(
            desired_vel,
            dt
        )

    # ========================================================
    # MAINTIEN DE POSITION
    # ========================================================

    def compute_hold_velocity(self, dt):

        desired_vel = np.zeros(
            3, dtype=float
        )

        return self._limit_acceleration(
            desired_vel,
            dt
        )

    # ========================================================
    # ARRET D'URGENCE
    # ========================================================

    def compute_emergency_velocity(self):

        self.prev_vel = np.zeros(
            3, dtype=float
        )

        return self.prev_vel.copy()

    # ========================================================
    # LIMITATION PREDICTIVE AUX FRONTIERES
    # ========================================================

    def _limit_velocity_to_zone(
        self,
        current_pos,
        velocity,
        dt
    ):

        safe_dt = max(float(dt), 1e-6)

        velocity = np.asarray(
            velocity,
            dtype=float
        ).copy()

        for axis, key in enumerate(["x", "y"]):

            lower, upper = self.flight_bounds[key]

            position = float(
                current_pos[axis]
            )

            if position < lower:

                velocity[axis] = max(
                    0.0,
                    velocity[axis]
                )

            elif position > upper:

                velocity[axis] = min(
                    0.0,
                    velocity[axis]
                )

            else:

                velocity[axis] = np.clip(
                    velocity[axis],
                    (lower - position) / safe_dt,
                    (upper - position) / safe_dt
                )

        velocity[2] = 0.0

        return velocity

    # ========================================================
    # BOUCLE PRINCIPALE DE NAVIGATION
    # ========================================================

    def compute_velocity(
        self,
        current_pos,
        sim_t,
        dt,
        navigation_command=None
    ):

        if not self._valid_position(current_pos):

            return self.compute_emergency_velocity()

        if navigation_command is not None:

            self.set_navigation_command(
                navigation_command
            )

        # Patrouille normale

        if self.mode == "PATROL":

            goal_x, goal_y = self.update_goal_xy(
                current_pos,
                sim_t
            )

            velocity = self.compute_patrol_velocity(
                current_pos,
                goal_x,
                goal_y,
                dt
            )

        # Navigation pendant une mission

        elif self.mode in {
            "FOLLOW_TARGET",
            "VERIFY_ZONE",
            "MONITOR_ACCESS",
            "INTERCEPT"
        }:

            velocity = self.compute_mission_velocity(
                current_pos,
                dt
            )

        # Attente ou perte temporaire de la cible

        elif self.mode == "HOLD":

            velocity = self.compute_hold_velocity(
                dt
            )

        # Arret d'urgence

        else:

            velocity = (
                self.compute_emergency_velocity()
            )

        # Respect des limites individuelles

        velocity = self._limit_velocity_to_zone(
            current_pos,
            velocity,
            dt
        )

        self.prev_vel = velocity.copy()

        return velocity

    # ========================================================
    # RECHERCHE DU WAYPOINT LE PLUS PROCHE
    # ========================================================

    def find_nearest_waypoint(self, current_pos):

        if not self.waypoints:
            return 0

        return min(
            range(len(self.waypoints)),

            key=lambda index: np.hypot(
                self.waypoints[index][0]
                - current_pos[0],

                self.waypoints[index][1]
                - current_pos[1]
            )
        )

    # ========================================================
    # REPRISE DE LA PATROUILLE
    # ========================================================

    def resume_patrol(
        self,
        current_pos=None,
        nearest=False
    ):

        self.mode = "PATROL"

        self.mission_id = None
        self.target_id = None
        self.dynamic_target = None

        self.wp_reached_since = None

        if nearest and current_pos is not None:

            self.wp_index = (
                self.find_nearest_waypoint(
                    current_pos
                )
            )

        elif self.waypoints:

            self.wp_index = (
                self.saved_wp_index
                % len(self.waypoints)
            )

    # ========================================================
    # VERIFICATION DE L'ARRIVEE A LA CIBLE
    # ========================================================

    def is_target_reached(self, current_pos):

        if self.dynamic_target is None:
            return False

        position = np.asarray(
            current_pos,
            dtype=float
        )

        distance = float(np.linalg.norm(
            self.dynamic_target[:2]
            - position[:2]
        ))

        return (
            distance
            <= config.MISSION_REACH_RADIUS_M
        )

    # ========================================================
    # INFORMATIONS DE NAVIGATION
    # ========================================================

    def get_mode(self):

        return self.mode

    def get_target_position(self):

        if self.dynamic_target is None:
            return None

        return self.dynamic_target.tolist()

    def get_navigation_status(self):

        return {
            "drone": self.name,
            "role": self.role,
            "zone": self.zone,

            "mode": self.mode,

            "wp_index": self.wp_index,

            "mission_id": self.mission_id,
            "target_id": self.target_id,

            "target_position": (
                self.get_target_position()
            ),

            "velocity": self.prev_vel.tolist(),

            "speed": float(
                np.linalg.norm(
                    self.prev_vel[:2]
                )
            ),
        }
