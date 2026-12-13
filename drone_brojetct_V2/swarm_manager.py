# swarm_manager.py — Coordination collective, fusion des vitesses et gestion des alertes

import json
import time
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

    def _publier_mqtt(self, topic: str, payload: dict, qos: int = 1) -> None:
        raw = json.dumps(payload)
        for attr in ("client", "mqtt_client", "_client"):
            cli = getattr(self.communicator, attr, None)
            if cli is not None and hasattr(cli, "publish"):
                cli.publish(topic, raw, qos=qos)
                return
        if hasattr(self.communicator, "publish"):
            try:
                self.communicator.publish(topic, payload)
            except TypeError:
                self.communicator.publish(topic, raw)

    def get_mqtt_alert_adjustment(self, current_pos: np.ndarray, sim_t: float):
        """Retourne (mqtt_state, alert_vel, alert_reason) selon la dernière alerte MQTT."""
        ttl_s = float(getattr(config, "ALERT_TTL_S", 6.0))
        avoid_radius = float(getattr(config, "AVOID_RADIUS_M", 8.0))
        max_range_m = float(getattr(config, "ALERT_MAX_RANGE_M", 15.0))
        offset_x = float(
            getattr(config, "AVOID_LATERAL_OFFSET_X", getattr(config, "AVOID_LATERAL_OFFSET_Y", 1.5))
        )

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
            base_x = (
                float(getattr(config, "DRONE1_ZONE_X", 20.5))
                if self.name == "drone_1"
                else float(getattr(config, "DRONE2_ZONE_X", 19.5))
            )
            side = -1.0 if self.name == "drone_1" else 1.0
            desired_x = base_x + side * min(offset_x, 1.0)
            dx = desired_x - float(current_pos[0])
            vx = float(np.clip(dx * 0.8, -0.5 * config.MOVE_SPEED, 0.5 * config.MOVE_SPEED))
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

        px = float(pos[0])
        py = float(pos[1])
        pz = float(pos[2]) if len(pos) > 2 else float(getattr(config, "TARGET_Z", 5.0))
        id_alerte = f"{self.name}-{int(time.time() * 1000)}"
        alerte_payload = {
            "id_alerte": id_alerte,
            "source": self.name,
            "drone": self.name,
            "timestamp": time.time(),
            "t": float(sim_t),
            "position_voiture": {"x": px, "y": py, "z": pz},
            "zone": "interdite" if py >= 0.0 else "autorisee",
            "alerte": ", ".join(
                f"{d.get('label')} ({float(d.get('conf', 0.0)):.2f})" for d in valid_dets
            ),
            "detections": valid_dets,
            "g5": {"slice": "eMBB", "latency_ms": 28.0, "status": "ACTIF"},
        }
        self._publier_mqtt("mission/alerte", alerte_payload, qos=1)

    def process_incoming_alerts(self, sim_t: float) -> None:
        for alert in self.communicator.pop_alerts():
            sender = alert.get("drone") or alert.get("source") or "peer"
            if str(sender) == self.name:
                continue

            a_pos = alert.get("pos") or alert.get("position_voiture") or [0.0, 0.0, 5.0]
            if isinstance(a_pos, dict):
                ax = float(a_pos.get("x", 0.0))
                ay = float(a_pos.get("y", 0.0))
                az = float(a_pos.get("z", float(getattr(config, "TARGET_Z", 5.0))))
            else:
                ax = float(a_pos[0]) if len(a_pos) > 0 else 0.0
                ay = float(a_pos[1]) if len(a_pos) > 1 else 0.0
                az = float(a_pos[2]) if len(a_pos) > 2 else float(getattr(config, "TARGET_Z", 5.0))

            self.latest_alert = {
                "drone": sender,
                "pos": [ax, ay, az],
                "detections": alert.get("detections", []),
                "t": sim_t,
            }

            id_alerte = alert.get("id_alerte") or f"{sender}-{int(float(alert.get('t', sim_t)) * 1000)}"
            conf_payload = {
                "id_alerte": str(id_alerte),
                "confirmateur": self.name,
                "source": self.name,
                "timestamp": time.time(),
                "position_voiture": {"x": ax, "y": ay},
                "g5": {"slice": "URLLC", "latency_ms": 12.0, "status": "ACTIF"},
            }
            self._publier_mqtt("mission/confirmation", conf_payload, qos=1)

            last_t = self.last_alert_print_t.get(sender, -999.0)
            if (sim_t - last_t) < config.ALERT_LOG_COOLDOWN_S:
                continue

            self.last_alert_print_t[sender] = sim_t
            a_dets = alert.get("detections", [])
            det_str = ", ".join(
                f"{d.get('label')} ({float(d.get('conf', 0.0)):.2f})" for d in a_dets
            )
            print(
                f"[{self.name}][MQTT ALERT rx {sender} @ ({ax:.2f},{ay:.2f})] "
                f"Détecté : {det_str}"
            )