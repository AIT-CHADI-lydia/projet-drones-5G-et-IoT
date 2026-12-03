# swarm_manager.py — Coordination collective, fusion des vitesses et gestion des alertes

import numpy as np
import config


class SwarmManager:
    def __init__(self, drone_name: str, navigator, collision_avoidance, communicator):
        self.name = drone_name
        self.navigator = navigator
        self.collision_avoidance = collision_avoidance
        self.communicator = communicator
        self.last_alert_print_t = {}
        self.latest_alert = None
        self.last_published_sig = None
        self.last_published_t = -999.0

    def get_mqtt_alert_adjustment(self, current_pos: np.ndarray, sim_t: float):
        """Retourne (mqtt_state, alert_vel, alert_reason) selon la dernière alerte MQTT."""
        ttl_s = float(getattr(config, "ALERT_TTL_S", 6.0))
        avoid_radius = float(getattr(config, "AVOID_RADIUS_M", 6.0))
        max_range_m = float(getattr(config, "ALERT_MAX_RANGE_M", 15.0))
        offset_x = float(getattr(config, "AVOID_LATERAL_OFFSET_X", 2.0))

        if self.latest_alert is None:
            return "NORMAL", np.zeros(3, dtype=float), ""

        age_s = sim_t - float(self.latest_alert.get("t", sim_t))
        if age_s > ttl_s:
            self.latest_alert = None
            return "NORMAL", np.zeros(3, dtype=float), ""

        a_pos = self.latest_alert.get("pos", [0.0, 0.0, 0.0])
        ax = float(a_pos[0])
        ay = float(a_pos[1])
        dist = float(np.hypot(float(current_pos[0]) - ax, float(current_pos[1]) - ay))

        if dist > max_range_m:
            return "NORMAL", np.zeros(3, dtype=float), ""

        sender = self.latest_alert.get("drone", "peer")

        if dist < avoid_radius:
            side = 1.0 if self.name == "drone_1" else -1.0
            desired_x = 16.0 + side * offset_x
            dx = desired_x - float(current_pos[0])
            vx = float(np.clip(dx * 1.2, -config.MOVE_SPEED, config.MOVE_SPEED))
            return "AVOIDANCE", np.array([vx, 0.0, 0.0], dtype=float), f"MQTT {sender} d={dist:.1f}m"

        return "WARNING", np.zeros(3, dtype=float), f"MQTT {sender} d={dist:.1f}m"
    def compute_command_velocity(self, current_pos: np.ndarray, sim_t: float, dt: float):
        """Calcule la vitesse totale (patrouille + répulsion) et retourne (total_vel, wp_index, avoid_info)."""
        goal_x, goal_y = self.navigator.update_goal_xy(current_pos, sim_t)
        patrol_vel = self.navigator.compute_patrol_velocity(current_pos, goal_x, goal_y, dt)

        repulsion_vel, avoid_info = self.collision_avoidance.compute_repulsion_velocity(
            current_pos,
            sim_t,
            self.communicator.peer_telemetry,
        )
        self.collision_avoidance.log_avoidance_if_needed(sim_t, avoid_info)

        total_vel = patrol_vel + repulsion_vel
        total_speed = float(np.linalg.norm(total_vel))
        max_allowed_speed = config.MOVE_SPEED + config.MAX_REPULSION_SPEED

        if total_speed > max_allowed_speed and total_speed > 1e-6:
            total_vel = (total_vel / total_speed) * max_allowed_speed

        return total_vel, self.navigator.wp_index, avoid_info

    def _filter_detections(self, detections: list) -> list:
        min_conf = float(getattr(config, "ALERT_MIN_CONF", 0.50))
        filtered = []
        for det in detections:
            conf = float(det.get("conf", 0.0))
            if conf >= min_conf:
                filtered.append(det)
        return filtered

    def share_detections(self, sim_t: float, pos: np.ndarray, detections: list) -> None:
        if not detections:
            return

        valid_dets = self._filter_detections(detections)
        if not valid_dets:
            return

        dedup_s = float(getattr(config, "MQTT_ALERT_DEDUP_S", 3.0))
        sig = tuple(sorted(str(d.get("label", "")) for d in valid_dets))

        if sig == self.last_published_sig and (sim_t - self.last_published_t) < dedup_s:
            return

        self.last_published_sig = sig
        self.last_published_t = sim_t
        self.communicator.publish_detections(sim_t, pos, valid_dets)

    def process_incoming_alerts(self, sim_t: float) -> None:
        for alert in self.communicator.pop_alerts():
            sender = alert.get("drone", "peer")
            a_pos = alert.get("pos", [0.0, 0.0, 0.0])
            self.latest_alert = {
                "drone": sender,
                "pos": [float(a_pos[0]), float(a_pos[1]), float(a_pos[2]) if len(a_pos) > 2 else 5.0],
                "detections": alert.get("detections", []),
                "t": sim_t,
            }

            last_t = self.last_alert_print_t.get(sender, -999.0)
            if (sim_t - last_t) < config.ALERT_LOG_COOLDOWN_S:
                continue

            self.last_alert_print_t[sender] = sim_t
            a_dets = alert.get("detections", [])
            det_str = ", ".join(
                f"{d.get('label')} ({float(d.get('conf', 0.0)):.2f})" for d in a_dets
            )
            print(
                f"[{self.name}][MQTT ALERT rx {sender} @ ({float(a_pos[0]):.2f},{float(a_pos[1]):.2f})] "
                f"Détecté : {det_str}"
            )