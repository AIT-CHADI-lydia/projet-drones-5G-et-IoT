# safety_manager.py — Gestionnaire de sécurité, limites de vol et machine à états

import math
import numpy as np
import config


STATE_NORMAL = "NORMAL"
STATE_WARNING = "WARNING"
STATE_AVOIDANCE = "AVOIDANCE"
STATE_EMERGENCY = "EMERGENCY"


class SafetyManager:
    def __init__(self, drone_name: str):
        self.name = drone_name
        self.state = STATE_NORMAL
        self.last_reason = ""
        self.emergency_active = False

        default_z = getattr(config, "TARGET_Z", 5.0)
        safe_map = getattr(config, "SAFE_POSE", {})
        default_safe = getattr(config, "DEFAULT_SAFE_POSE", (22.0, 1.5, default_z))
        self.safe_pose = np.array(safe_map.get(drone_name, default_safe), dtype=float)

    def reset(self):
        self.state = STATE_NORMAL
        self.last_reason = ""
        self.emergency_active = False

    def _check_critical_bounds(self, pos: np.ndarray) -> str:
        x, y, z = float(pos[0]), float(pos[1]), float(pos[2])

        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            return "NaN/Inf position"

        max_abs = getattr(config, "MAX_COORD_ABS", 500.0)
        if abs(x) > max_abs or abs(y) > max_abs or abs(z) > max_abs:
            return f"Coord divergence ({x:.1f}, {y:.1f}, {z:.1f})"

        min_z = getattr(config, "MIN_SAFE_Z", 0.5)
        max_z = getattr(config, "MAX_SAFE_Z", 10.0)
        if z < min_z or z > max_z:
            return f"Altitude out of bounds (z={z:.2f}, allowed=[{min_z}, {max_z}])"

        x_min, x_max = getattr(config, "SAFE_X_BOUNDS", (-1e6, 1e6))
        y_min, y_max = getattr(config, "SAFE_Y_BOUNDS", (-1e6, 1e6))
        margin = 0.5
        if x < (x_min - margin) or x > (x_max + margin) or y < (y_min - margin) or y > (y_max + margin):
            return f"Outside flight envelope ({x:.2f}, {y:.2f})"

        for cx, cy, radius in getattr(config, "FORBIDDEN_ZONES", []):
            dist = math.hypot(x - cx, y - cy)
            if dist < max(0.2, radius * 0.75):
                return f"Inside forbidden zone ({cx:.1f}, {cy:.1f}, r={radius:.1f})"

        return ""

    def _check_warning_conditions(self, pos: np.ndarray, peers: dict, sim_t: float) -> str:
        x, y, z = float(pos[0]), float(pos[1]), float(pos[2])
        warnings = []

        min_z = getattr(config, "MIN_SAFE_Z", 0.5)
        max_z = getattr(config, "MAX_SAFE_Z", 10.0)
        if z < min_z + 0.5 or z > max_z - 0.5:
            warnings.append(f"Near Z limit ({z:.2f}m)")

        x_min, x_max = getattr(config, "SAFE_X_BOUNDS", (-1e6, 1e6))
        y_min, y_max = getattr(config, "SAFE_Y_BOUNDS", (-1e6, 1e6))
        edge_margin = 0.75
        if abs(x - x_min) < edge_margin or abs(x - x_max) < edge_margin or abs(y - y_min) < edge_margin or abs(y - y_max) < edge_margin:
            warnings.append("Near XY boundary")

        for cx, cy, radius in getattr(config, "FORBIDDEN_ZONES", []):
            dist = math.hypot(x - cx, y - cy)
            if dist < radius + 1.0:
                warnings.append(f"Near forbidden zone (d={dist:.2f}m)")

        timeout_s = getattr(config, "PEER_TIMEOUT_S", 2.0)
        for peer_id, info in (peers or {}).items():
            last_seen = info.get("last_seen", info.get("timestamp", None))
            if last_seen is not None and (sim_t - float(last_seen)) > timeout_s:
                warnings.append(f"Stale telemetry from {peer_id}")

        return "; ".join(warnings)

    def _forbidden_zone_repulsion(self, pos: np.ndarray) -> np.ndarray:
        rep = np.zeros(3, dtype=float)
        x, y = float(pos[0]), float(pos[1])
        gain = getattr(config, "REPULSION_GAIN", 1.40)
        max_rep = getattr(config, "MAX_REPULSION_SPEED", 1.20)

        for cx, cy, radius in getattr(config, "FORBIDDEN_ZONES", []):
            influence = radius + 1.25
            dx = x - cx
            dy = y - cy
            dist = math.hypot(dx, dy)
            if 1e-6 < dist < influence:
                strength = gain * ((1.0 / dist) - (1.0 / influence)) * (dist * dist)
                strength = min(max_rep, max(0.0, strength))
                rep[0] += (dx / dist) * strength
                rep[1] += (dy / dist) * strength

        norm = float(np.linalg.norm(rep))
        if norm > max_rep and norm > 1e-9:
            rep = (rep / norm) * max_rep
        return rep

    def _clamp_to_envelope_velocity(self, pos: np.ndarray, vel: np.ndarray) -> np.ndarray:
        out = vel.copy()
        x, y, z = float(pos[0]), float(pos[1]), float(pos[2])

        x_min, x_max = getattr(config, "SAFE_X_BOUNDS", (-1e6, 1e6))
        y_min, y_max = getattr(config, "SAFE_Y_BOUNDS", (-1e6, 1e6))
        min_z = getattr(config, "MIN_SAFE_Z", 0.5)
        max_z = getattr(config, "MAX_SAFE_Z", 10.0)

        if x <= x_min and out[0] < 0.0:
            out[0] = 0.0
        elif x >= x_max and out[0] > 0.0:
            out[0] = 0.0

        if y <= y_min and out[1] < 0.0:
            out[1] = 0.0
        elif y >= y_max and out[1] > 0.0:
            out[1] = 0.0

        if z <= min_z and out[2] < 0.0:
            out[2] = 0.0
        elif z >= max_z and out[2] > 0.0:
            out[2] = 0.0

        return out

    def evaluate_and_filter_velocity(
        self,
        pos: np.ndarray,
        nominal_vel: np.ndarray,
        avoidance_vel: np.ndarray,
        peers: dict,
        sim_t: float,
    ):
        """
        Retourne (safe_vel, state, reason).
        - EMERGENCY : retour progressif vers SAFE_POSE
        - AVOIDANCE : évitement inter-drones et/ou zone interdite actif
        - WARNING   : trajectoire conservée mais bornée à l'enveloppe avec alerte
        - NORMAL    : fonctionnement nominal
        """
        pos_arr = np.asarray(pos, dtype=float)
        nom_arr = np.asarray(nominal_vel, dtype=float)
        avd_arr = np.asarray(avoidance_vel, dtype=float)

        critical_reason = self._check_critical_bounds(pos_arr)
        if critical_reason:
            self.emergency_active = True
            self.state = STATE_EMERGENCY
            self.last_reason = critical_reason

            to_safe = self.safe_pose - pos_arr
            dist_safe = float(np.linalg.norm(to_safe))
            if dist_safe <= 0.25:
                self.emergency_active = False
                self.state = STATE_NORMAL
                self.last_reason = "Recovered at SAFE_POSE"
                return np.zeros(3, dtype=float), self.state, self.last_reason

            return_speed = min(getattr(config, "MOVE_SPEED", 1.2), max(0.4, dist_safe))
            emergency_vel = (to_safe / dist_safe) * return_speed
            return emergency_vel, self.state, self.last_reason

        # Si on était en EMERGENCY et qu'on est revenu dans les bornes, on finit le repli vers SAFE_POSE
        if self.emergency_active:
            to_safe = self.safe_pose - pos_arr
            dist_safe = float(np.linalg.norm(to_safe))
            if dist_safe > 0.35:
                self.state = STATE_EMERGENCY
                self.last_reason = f"Returning to SAFE_POSE (d={dist_safe:.2f}m)"
                return_speed = min(getattr(config, "MOVE_SPEED", 1.2), max(0.4, dist_safe))
                return (to_safe / dist_safe) * return_speed, self.state, self.last_reason
            self.emergency_active = False

        zone_rep = self._forbidden_zone_repulsion(pos_arr)
        has_avoidance = (float(np.linalg.norm(avd_arr)) > 1e-4) or (float(np.linalg.norm(zone_rep)) > 1e-4)
        warning_reason = self._check_warning_conditions(pos_arr, peers, sim_t)

        combined_vel = nom_arr + avd_arr + zone_rep
        safe_vel = self._clamp_to_envelope_velocity(pos_arr, combined_vel)

        if has_avoidance:
            self.state = STATE_AVOIDANCE
            self.last_reason = warning_reason or "Active collision/zone avoidance"
        elif warning_reason:
            self.state = STATE_WARNING
            self.last_reason = warning_reason
        else:
            self.state = STATE_NORMAL
            self.last_reason = ""

        return safe_vel, self.state, self.last_reason