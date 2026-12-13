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
        self.stale_peers = set()

        default_z = float(getattr(config, "TARGET_Z", 5.0))
        safe_map = getattr(config, "SAFE_POSE", {})
        default_safe = getattr(config, "DEFAULT_SAFE_POSE", (20.5, 2.0, default_z))
        self.safe_pose = np.array(safe_map.get(drone_name, default_safe), dtype=float)
        self.safe_pose[2] = default_z

    def reset(self):
        self.state = STATE_NORMAL
        self.last_reason = ""
        self.emergency_active = False
        self.stale_peers.clear()

    def monitor_peer_telemetry(self, sim_t: float, peers: dict) -> set:
        timeout_s = float(getattr(config, "PEER_TIMEOUT_S", 2.0))
        stale = set()
        for peer_id, info in (peers or {}).items():
            if not isinstance(info, dict):
                continue
            last_seen = info.get("t", info.get("last_seen", info.get("timestamp", None)))
            if last_seen is not None and (sim_t - float(last_seen)) > timeout_s:
                stale.add(peer_id)
        self.stale_peers = stale
        return stale

    def check_and_recover_pose(self, pos, sim_t: float):
        if pos is None:
            return pos
        pos_arr = np.asarray(pos, dtype=float)
        max_abs = float(getattr(config, "MAX_COORD_ABS", 500.0))
        if not np.all(np.isfinite(pos_arr)) or np.any(np.abs(pos_arr) > max_abs):
            return self.safe_pose.tolist()
        return pos

    def _check_critical_bounds(self, pos: np.ndarray) -> str:
        x, y, z = float(pos[0]), float(pos[1]), float(pos[2])

        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            return "NaN/Inf position"

        max_abs = float(getattr(config, "MAX_COORD_ABS", 500.0))
        if abs(x) > max_abs or abs(y) > max_abs or abs(z) > max_abs:
            return f"Coord divergence ({x:.1f}, {y:.1f}, {z:.1f})"

        min_z = float(getattr(config, "MIN_SAFE_Z", 0.5))
        max_z = float(getattr(config, "MAX_SAFE_Z", 10.0))
        if z < min_z or z > max_z:
            return f"Altitude out of bounds (z={z:.2f}, allowed=[{min_z}, {max_z}])"

        x_min, x_max = getattr(config, "SAFE_X_BOUNDS", (-1e6, 1e6))
        y_min, y_max = getattr(config, "SAFE_Y_BOUNDS", (-1e6, 1e6))
        margin = 0.5
        if x < (x_min - margin) or x > (x_max + margin) or y < (y_min - margin) or y > (y_max + margin):
            return f"Outside flight envelope ({x:.2f}, {y:.2f})"

        for cx, cy, radius in getattr(config, "FORBIDDEN_ZONES", []):
            dist = math.hypot(x - cx, y - cy)
            if dist < max(0.3, radius + 0.25):
                return f"Inside forbidden zone ({cx:.1f}, {cy:.1f}, r={radius:.1f})"

        return ""

    def _compute_recovery_vel(self, pos_arr: np.ndarray) -> np.ndarray:
        target = self.safe_pose.copy()
        target[2] = float(getattr(config, "TARGET_Z", 5.0))
        to_safe = target - pos_arr
        dist = float(np.linalg.norm(to_safe))
        if dist <= 1e-4:
            return np.zeros(3, dtype=float)
        max_spd = min(float(getattr(config, "MOVE_SPEED", 1.2)), 1.0)
        speed = min(max_spd, max(0.35, dist * 0.6))
        vel = (to_safe / dist) * speed
        vel[2] = float(np.clip(to_safe[2] * 1.0, -1.0, 1.0))
        return vel

    def _check_warning_conditions(self, pos: np.ndarray, peers: dict, sim_t: float) -> str:
        x, y, z = float(pos[0]), float(pos[1]), float(pos[2])
        warnings = []

        min_z = float(getattr(config, "MIN_SAFE_Z", 0.5))
        max_z = float(getattr(config, "MAX_SAFE_Z", 10.0))
        if z < min_z + 0.5 or z > max_z - 0.5:
            warnings.append(f"Near Z limit ({z:.2f}m)")

        x_min, x_max = getattr(config, "SAFE_X_BOUNDS", (-1e6, 1e6))
        y_min, y_max = getattr(config, "SAFE_Y_BOUNDS", (-1e6, 1e6))
        edge_margin = 0.75
        if abs(x - x_min) < edge_margin or abs(x - x_max) < edge_margin or abs(y - y_min) < edge_margin or abs(y - y_max) < edge_margin:
            warnings.append("Near XY boundary")

        for cx, cy, radius in getattr(config, "FORBIDDEN_ZONES", []):
            dist = math.hypot(x - cx, y - cy)
            if dist < radius + 1.5:
                warnings.append(f"Near forbidden zone (d={dist:.2f}m)")

        timeout_s = float(getattr(config, "PEER_TIMEOUT_S", 2.0))
        for peer_id, info in (peers or {}).items():
            if not isinstance(info, dict):
                continue
            last_seen = info.get("t", info.get("last_seen", info.get("timestamp", None)))
            if last_seen is not None and (sim_t - float(last_seen)) > timeout_s:
                warnings.append(f"Stale telemetry from {peer_id}")

        return "; ".join(warnings)

    def _forbidden_zone_repulsion(self, pos: np.ndarray) -> np.ndarray:
        rep = np.zeros(3, dtype=float)
        x, y = float(pos[0]), float(pos[1])
        gain = max(float(getattr(config, "REPULSION_GAIN", 1.40)), 2.0)
        max_rep = max(float(getattr(config, "MAX_REPULSION_SPEED", 1.20)), 1.5)

        for cx, cy, radius in getattr(config, "FORBIDDEN_ZONES", []):
            influence = radius + 2.5
            dx = x - cx
            dy = y - cy
            dist = math.hypot(dx, dy)
            if 1e-6 < dist < influence:
                ratio = (influence - dist) / max(influence - radius, 1e-6)
                strength = min(max_rep, gain * (ratio ** 1.4))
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
        min_z = float(getattr(config, "MIN_SAFE_Z", 0.5))
        max_z = float(getattr(config, "MAX_SAFE_Z", 10.0))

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
        pos_arr = np.asarray(pos, dtype=float)
        nom_arr = np.asarray(nominal_vel, dtype=float)
        avd_arr = np.asarray(avoidance_vel, dtype=float)

        critical_reason = self._check_critical_bounds(pos_arr)
        if critical_reason:
            self.emergency_active = True
            self.state = STATE_EMERGENCY
            self.last_reason = critical_reason
            return self._compute_recovery_vel(pos_arr), self.state, self.last_reason

        min_z = float(getattr(config, "MIN_SAFE_Z", 0.5))
        max_z = float(getattr(config, "MAX_SAFE_Z", 10.0))
        z_safe = (min_z + 0.4) <= float(pos_arr[2]) <= (max_z - 0.4)
        if self.emergency_active and z_safe:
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