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

    def share_detections(self, sim_t: float, pos: np.ndarray, detections: list) -> None:
        if detections:
            self.communicator.publish_detections(sim_t, pos, detections)

    def process_incoming_alerts(self, sim_t: float) -> None:
        for alert in self.communicator.pop_alerts():
            sender = alert.get("drone", "peer")
            last_t = self.last_alert_print_t.get(sender, -999.0)
            if (sim_t - last_t) < config.ALERT_LOG_COOLDOWN_S:
                continue

            self.last_alert_print_t[sender] = sim_t
            a_pos = alert.get("pos", [0.0, 0.0, 0.0])
            a_dets = alert.get("detections", [])
            det_str = ", ".join(
                f"{d.get('label')} ({float(d.get('conf', 0.0)):.2f})" for d in a_dets
            )
            print(
                f"[{self.name}][MQTT ALERT rx {sender} @ ({float(a_pos[0]):.2f},{float(a_pos[1]):.2f})] "
                f"Détecté : {det_str}"
            )