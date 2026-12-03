# collision_avoidance.py — Évitement inter-drones par champ de répulsion

import numpy as np
import config


class CollisionAvoidance:
    def __init__(self, drone_name: str):
        self.name = drone_name
        self.last_avoid_log_t = -2.0

    def compute_repulsion_velocity(self, current_pos: np.ndarray, sim_t: float, peer_telemetry: dict):
        if not config.ENABLE_COLLISION_AVOIDANCE or not peer_telemetry:
            return np.zeros(3, dtype=float), None

        repulsion = np.zeros(3, dtype=float)
        closest_info = None

        for peer_name, data in peer_telemetry.items():
            if peer_name == self.name:
                continue

            peer_t = float(data.get("t", sim_t))
            if abs(sim_t - peer_t) > config.PEER_TIMEOUT_S:
                continue

            peer_pos_raw = data.get("pos")
            if not peer_pos_raw or len(peer_pos_raw) < 3:
                continue

            peer_pos = np.array(peer_pos_raw[:3], dtype=float)
            if np.any(np.isnan(peer_pos)):
                continue

            diff = current_pos - peer_pos
            dist = float(np.linalg.norm(diff))

            if dist < config.COLLISION_AVOID_RADIUS:
                if dist > 1e-4:
                    direction = diff / dist
                else:
                    direction = np.array([1.0, 0.0, 0.0], dtype=float)

                strength = config.REPULSION_GAIN * (
                    (config.COLLISION_AVOID_RADIUS - dist) / config.COLLISION_AVOID_RADIUS
                )
                repulsion += direction * strength

                if closest_info is None or dist < closest_info[1]:
                    closest_info = (peer_name, dist)

        rep_norm = float(np.linalg.norm(repulsion))
        if rep_norm > config.MAX_REPULSION_SPEED and rep_norm > 1e-6:
            repulsion = (repulsion / rep_norm) * config.MAX_REPULSION_SPEED

        return repulsion, closest_info

    def log_avoidance_if_needed(self, sim_t: float, avoid_info) -> None:
        if avoid_info is None:
            return
        if (sim_t - self.last_avoid_log_t) >= config.AVOID_LOG_INTERVAL_S:
            self.last_avoid_log_t = sim_t
            peer_id, peer_dist = avoid_info
            print(
                f"[{self.name}][AVOID t={sim_t:.2f}s] "
                f"Distance avec {peer_id}: {peer_dist:.2f}m (< {config.COLLISION_AVOID_RADIUS:.2f}m)"
            )