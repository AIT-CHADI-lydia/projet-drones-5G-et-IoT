# safety_manager.py
# Gestion de la securite des drones et des missions
# Architecture a 3 drones : altitudes individuelles et deux voisins par drone.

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

        self.role = config.DRONE_ROLES.get(
            drone_name, "UNKNOWN"
        )

        self.zone = config.DRONE_ZONES.get(
            drone_name, "UNKNOWN"
        )

        bounds = config.DRONE_FLIGHT_BOUNDS.get(
            drone_name, {}
        )

        self.x_bounds = bounds.get(
            "x", config.SAFE_X_BOUNDS
        )

        self.y_bounds = bounds.get(
            "y", config.SAFE_Y_BOUNDS
        )

        self.state = STATE_NORMAL
        self.last_reason = ""
        self.emergency_active = False

        self.stale_peers = set()
        self.valid_peers = {}

        self.safe_pose = np.array(
            config.SAFE_POSE.get(
                drone_name,
                config.DEFAULT_SAFE_POSE
            ),
            dtype=float
        )

        # La pose de secours doit conserver l'altitude individuelle.
        self.target_z = float(
            getattr(config, "DRONE_TARGET_Z", {}).get(
                self.name, config.TARGET_Z
            )
        )
        if (not self._valid_vector(self.safe_pose)
                or not math.isfinite(self.target_z)
                or not config.MIN_SAFE_Z <= self.target_z <= config.MAX_SAFE_Z):
            raise ValueError(f"{self.name}: pose de securite ou altitude invalide")

        self.safe_pose[2] = self.target_z
        reason = self._check_critical_bounds(self.safe_pose)
        if reason:
            raise ValueError(f"{self.name}: pose de securite invalide : {reason}")

        self.battery_return_pose = np.array(
            getattr(config, "BATTERY_RETURN_POSES", {}).get(
                self.name, self.safe_pose
            ),
            dtype=float
        )
        if not self._valid_vector(self.battery_return_pose):
            raise ValueError(f"{self.name}: pose de retour batterie invalide")
        self.battery_return_pose[2] = self.target_z
        reason = self._check_critical_bounds(self.battery_return_pose)
        if reason:
            raise ValueError(f"{self.name}: pose de retour batterie invalide : {reason}")

        self.last_safe_velocity = np.zeros(3)

        self.closest_peer_distance = float("inf")
        self._reset_health()

        print(
            f"[{self.name}][SAFETY] "
            f"Role={self.role} | Zone={self.zone} | "
            f"X={self.x_bounds} | Y={self.y_bounds} | "
            f"Alt={self.target_z:.1f}m"
        )

    # ======================================================
    # REINITIALISATION
    # ======================================================

    def reset(self):

        self.state = STATE_NORMAL
        self.last_reason = ""
        self.emergency_active = False

        self.stale_peers.clear()
        self.valid_peers.clear()

        self.last_safe_velocity = np.zeros(3)

        self.closest_peer_distance = float("inf")
        self._reset_health()

    def _reset_health(self):
        self.battery_percent = float(config.BATTERY_INITIAL_PERCENT)
        self.health_state = "UNKNOWN"
        self.health_faults = []
        self._health_t = None
        self._health_pos = None
        self._motion_anchor = None
        self._motion_since = None
        self._healthy_since = None
        self.return_required = False
        self.immobilized = False
        self.peer_health = {}

    def update_health(self, sim_t, pos, commanded_velocity=None,
                      perception_health=None, peer_health=None):
        """Appeler une fois par pas, avec la commande finale du pas precedent."""
        if not config.ENABLE_HEALTH_MONITORING:
            self.health_state = "NORMAL"
            return self.get_health_status()
        if not math.isfinite(sim_t) or not self._valid_vector(pos):
            self.health_state = "UNAVAILABLE"
            self.health_faults = ["INVALID_POSE"]
            return self.get_health_status()
        pos = np.asarray(pos, dtype=float)
        if self._health_t is not None and sim_t < self._health_t:
            self._reset_health()
        dt = 0.0 if self._health_t is None else sim_t - self._health_t
        distance = 0.0 if self._health_pos is None else float(np.linalg.norm(pos-self._health_pos))
        if config.ENABLE_SIMULATED_BATTERY and dt > 0:
            self.battery_percent = max(0.0, self.battery_percent - dt*config.BATTERY_IDLE_DRAIN_PERCENT_S - distance*config.BATTERY_MOVE_DRAIN_PERCENT_PER_M)
        injected = {kind for drone, start, end, kind in config.FAULT_INJECTION_WINDOWS
                    if drone == self.name and start <= sim_t < end}
        if "LOW_BATTERY" in injected and config.ENABLE_SIMULATED_BATTERY:
            self.battery_percent = min(self.battery_percent, config.BATTERY_LOW_PERCENT)
        moving_command = self._valid_vector(commanded_velocity) and np.linalg.norm(np.asarray(commanded_velocity)[:2]) >= config.IMMOBILITY_MIN_COMMAND_SPEED_M_S
        if not moving_command or self._motion_anchor is None:
            self._motion_anchor = pos.copy()
            self._motion_since = sim_t
        elif np.linalg.norm(pos[:2]-self._motion_anchor[:2]) > config.IMMOBILITY_MAX_DISPLACEMENT_M:
            self._motion_anchor = pos.copy()
            self._motion_since = sim_t
        self.immobilized = "IMMOBILITY" in injected or (moving_command and sim_t-self._motion_since >= config.IMMOBILITY_TIMEOUT_S)
        faults = []
        ph = perception_health or {}
        if config.ENABLE_PERCEPTION:
            if "CAMERA_FAILURE" in injected or ph.get("camera_state") == "UNAVAILABLE":
                faults.append("CAMERA_FAILURE")
            elif ph.get("camera_state") == "DEGRADED":
                faults.append("CAMERA_DEGRADED")
            elif ph.get("camera_state") == "NORMAL" and ph.get("yolo_ok") is False:
                faults.append("YOLO_UNAVAILABLE")
        if self.immobilized:
            faults.append("IMMOBILITY")
        if config.ENABLE_SIMULATED_BATTERY and self.battery_percent <= config.BATTERY_LOW_PERCENT:
            self.return_required = True
            faults.append("BATTERY_CRITICAL" if self.battery_percent <= config.BATTERY_CRITICAL_PERCENT else "LOW_BATTERY")
        if self.return_required and "LOW_BATTERY" not in faults and "BATTERY_CRITICAL" not in faults:
            faults.append("RETURN_REQUIRED")
        unavailable = self.immobilized or self.return_required or "CAMERA_FAILURE" in faults or "YOLO_UNAVAILABLE" in faults
        if faults:
            self.health_state = "UNAVAILABLE" if unavailable else "DEGRADED"
            self._healthy_since = None
        else:
            if self._healthy_since is None:
                self._healthy_since = sim_t
            if self.health_state == "UNKNOWN" or sim_t-self._healthy_since >= config.HEALTH_RECOVERY_HOLD_S:
                self.health_state = "NORMAL"
        self.health_faults = faults
        self._health_t, self._health_pos = sim_t, pos.copy()
        self.peer_health = {name: dict(info) for name, info in (peer_health or {}).items() if isinstance(info, dict)}
        return self.get_health_status()

    def get_health_status(self):
        return {"drone": self.name, "health_state": self.health_state,
                "faults": list(self.health_faults), "battery_percent": round(self.battery_percent, 2),
                "return_required": self.return_required, "immobilized": self.immobilized,
                "available": self.health_state == "NORMAL" and not self.return_required,
                "t": self._health_t}

    def get_health_navigation_command(self):
        """Le retour doit passer par le Navigator et les filtres de securite."""
        if self.immobilized or self.battery_percent <= 0:
            return {"mode": "HOLD", "speed": 0.0}
        if self.return_required:
            return {
                "mode": "VERIFY_ZONE",
                "target_position": self.battery_return_pose.tolist(),
                "speed": config.MISSION_MOVE_SPEED,
            }
        if self.health_state == "UNAVAILABLE":
            return {"mode": "HOLD", "speed": 0.0}
        return None

    # ======================================================
    # VALIDATION DES VECTEURS
    # ======================================================

    @staticmethod
    def _valid_vector(vector):

        try:

            arr = np.asarray(
                vector,
                dtype=float
            )

            return (
                arr.shape == (3,)
                and np.all(np.isfinite(arr))
            )

        except (TypeError, ValueError):

            return False

    # ======================================================
    # SURVEILLANCE DE LA COMMUNICATION
    # ======================================================

    def monitor_peer_telemetry(
        self,
        sim_t,
        peers
    ):

        stale = set()
        valid = {}

        # Chaque drone verifie TOUS les autres drones, pas uniquement le maitre.
        for peer_id in config.DRONE_NAMES:

            if peer_id == self.name:
                continue

            info = (peers or {}).get(peer_id)

            if not isinstance(info, dict):

                stale.add(peer_id)
                continue

            try:

                last_seen = float(info["t"])

                age = sim_t - last_seen

            except (KeyError, TypeError, ValueError):

                stale.add(peer_id)
                continue

            if not (
                0 <= age <= config.PEER_TIMEOUT_S
            ):

                stale.add(peer_id)
                continue

            if not self._valid_vector(
                info.get("pos")
            ):

                stale.add(peer_id)
                continue

            valid[peer_id] = dict(info)

        self.stale_peers = stale
        self.valid_peers = valid

        return stale

    # ======================================================
    # VERIFICATION ET RECUPERATION DE LA POSITION
    # ======================================================

    def check_and_recover_pose(
        self,
        pos,
        sim_t
    ):

        if not self._valid_vector(pos):

            print(
                f"[{self.name}][SAFETY] "
                "Position invalide : reinitialisation"
            )

            return self.safe_pose.tolist()

        pos_arr = np.asarray(
            pos,
            dtype=float
        )

        if np.any(
            np.abs(pos_arr) > config.MAX_COORD_ABS
        ):

            print(
                f"[{self.name}][SAFETY] "
                "Divergence : retour position de securite"
            )

            return self.safe_pose.tolist()

        return pos

    # ======================================================
    # VERIFICATION DES LIMITES CRITIQUES
    # ======================================================

    def _check_critical_bounds(self, pos):

        if not self._valid_vector(pos):

            return "Position invalide"

        x, y, z = map(float, pos)

        if max(abs(x), abs(y), abs(z)) > config.MAX_COORD_ABS:

            return "Divergence des coordonnees"

        if not config.MIN_SAFE_Z <= z <= config.MAX_SAFE_Z:

            return f"Altitude hors limites : {z:.2f}m"

        x_min, x_max = self.x_bounds
        y_min, y_max = self.y_bounds

        if not x_min <= x <= x_max:

            return f"Sortie de zone X : {x:.2f}"

        if not y_min <= y <= y_max:

            return f"Sortie de zone Y : {y:.2f}"

        for cx, cy, radius in config.FORBIDDEN_ZONES:

            distance = math.hypot(
                x - cx,
                y - cy
            )

            if distance < radius + 0.25:

                return (
                    f"Zone interdite au vol : "
                    f"({cx:.1f}, {cy:.1f})"
                )

        return ""

    # ======================================================
    # VERIFICATION DE LA DISTANCE INTER-DRONES
    # ======================================================

    def _check_peer_separation(self, pos):

        self.closest_peer_distance = float("inf")

        closest_peer = None

        for peer_id, info in self.valid_peers.items():

            peer_pos = np.asarray(
                info["pos"],
                dtype=float
            )

            distance = float(
                np.linalg.norm(pos - peer_pos)
            )

            if distance < self.closest_peer_distance:

                self.closest_peer_distance = distance

                closest_peer = peer_id

        if (
            self.closest_peer_distance
            < config.MIN_DRONE_SEPARATION_M
        ):

            return (
                f"Distance critique avec {closest_peer} : "
                f"{self.closest_peer_distance:.2f}m"
            )

        return ""

    # ======================================================
    # REPULSION PRIORITAIRE INTER-DRONES
    # ======================================================

    def _coincident_peer_direction(self, peer_id):
        """Direction horizontale antisymetrique si deux drones sont superposes."""
        peer_zone = config.DRONE_ZONES.get(peer_id)
        if {self.zone, peer_zone} == {"autorisee", "interdite"}:
            # Deux zones opposees : les drones s'ecartent de la frontiere.
            return np.array([
                0.0, 1.0 if self.zone == "interdite" else -1.0
            ], dtype=float)

        # Meme zone : ordre stable des noms, donc directions opposees.
        # Contrairement a un test MASTER/SLAVE, ceci marche entre deux esclaves.
        return np.array([
            -1.0 if self.name < peer_id else 1.0, 0.0
        ], dtype=float)

    def _emergency_peer_repulsion(self, pos):

        velocity = np.zeros(3, dtype=float)

        for peer_id, info in self.valid_peers.items():

            peer_pos = np.asarray(
                info["pos"],
                dtype=float
            )

            delta = pos - peer_pos

            distance = float(
                np.linalg.norm(delta)
            )

            if distance >= config.MIN_DRONE_SEPARATION_M:

                continue

            # Separation horizontale :
            # l'altitude reste geree par FlightController.

            horizontal = delta[:2]

            norm_xy = np.linalg.norm(horizontal)

            if norm_xy < 1e-6:

                direction = self._coincident_peer_direction(peer_id)

            else:

                direction = horizontal / norm_xy

            velocity[:2] += (
                direction * config.MAX_PID_SPEED
            )

        return self._limit_speed(velocity)

    # ======================================================
    # RETOUR VERS UNE POSITION DE SECURITE
    # ======================================================

    def _compute_recovery_vel(self, pos):

        if not self._valid_vector(pos):

            return np.zeros(3)

        # Si le drone est dans une zone circulaire
        # interdite, sortir radialement en priorite.

        for cx, cy, radius in config.FORBIDDEN_ZONES:

            delta = pos[:2] - np.array([cx, cy])

            distance = np.linalg.norm(delta)

            if distance < radius + 0.25:

                if distance < 1e-6:

                    delta = self.safe_pose[:2] - pos[:2]

                    distance = np.linalg.norm(delta)

                if distance < 1e-6:

                    delta = np.array([1.0, 0.0])

                    distance = 1.0

                direction = delta / distance

                return np.array([
                    direction[0] * config.MOVE_SPEED,
                    direction[1] * config.MOVE_SPEED,
                    0.0
                ])

        # Si seule l'altitude est incorrecte, ne pas deplacer le drone
        # horizontalement. FlightController restaure sa consigne verticale.
        if (self.x_bounds[0] <= pos[0] <= self.x_bounds[1]
                and self.y_bounds[0] <= pos[1] <= self.y_bounds[1]):
            return np.zeros(3, dtype=float)

        # Retour horizontal vers la pose de securite individuelle.
        delta = self.safe_pose[:2] - pos[:2]
        distance = float(np.linalg.norm(delta))
        if distance <= 1e-4:
            return np.zeros(3, dtype=float)

        speed = min(config.MOVE_SPEED, distance * 0.6)
        return np.array([
            delta[0] / distance * speed,
            delta[1] / distance * speed,
            0.0
        ], dtype=float)

    # ======================================================
    # DETECTION DES AVERTISSEMENTS
    # ======================================================

    def _check_warning_conditions(
        self,
        pos,
        peers,
        sim_t
    ):

        x, y, z = map(float, pos)

        warnings = []

        x_min, x_max = self.x_bounds
        y_min, y_max = self.y_bounds

        edge_margin = 0.75

        if (
            z < config.MIN_SAFE_Z + 0.5
            or z > config.MAX_SAFE_Z - 0.5
        ):

            warnings.append(
                "Proche limite altitude"
            )

        if (
            abs(x - x_min) < edge_margin
            or abs(x - x_max) < edge_margin
        ):

            warnings.append(
                "Proche limite X"
            )

        if (
            abs(y - y_min) < edge_margin
            or abs(y - y_max) < edge_margin
        ):

            warnings.append(
                "Proche frontiere de zone"
            )

        for cx, cy, radius in config.FORBIDDEN_ZONES:

            distance = math.hypot(
                x - cx,
                y - cy
            )

            if distance < radius + 1.5:

                warnings.append(
                    f"Proche zone interdite : {distance:.2f}m"
                )

        if (
            self.closest_peer_distance
            < config.COLLISION_AVOID_RADIUS_M
        ):

            warnings.append(
                "Drone voisin proche"
            )

        for peer_id in sorted(self.stale_peers):

            warnings.append(
                f"Telemetrie indisponible : {peer_id}"
            )

        return "; ".join(warnings)

    # ======================================================
    # REPULSION DES ZONES INTERDITES AU VOL
    # ======================================================

    def _forbidden_zone_repulsion(self, pos):

        repulsion = np.zeros(3, dtype=float)

        gain = max(
            config.REPULSION_GAIN,
            2.0
        )

        max_rep = max(
            config.MAX_REPULSION_SPEED,
            1.5
        )

        for cx, cy, radius in config.FORBIDDEN_ZONES:

            delta = pos[:2] - np.array([cx, cy])

            distance = np.linalg.norm(delta)

            influence = radius + 2.5

            if 1e-6 < distance < influence:

                ratio = (
                    (influence - distance)
                    / (influence - radius)
                )

                strength = min(
                    max_rep,
                    gain * ratio ** 1.4
                )

                repulsion[:2] += (
                    delta / distance * strength
                )

        norm = np.linalg.norm(repulsion)

        if norm > max_rep:

            repulsion *= max_rep / norm

        return repulsion

    # ======================================================
    # LIMITATION DE LA VITESSE
    # ======================================================

    @staticmethod
    def _limit_speed(velocity):

        velocity = np.asarray(
            velocity,
            dtype=float
        ).copy()

        speed = np.linalg.norm(velocity)

        if speed > config.MAX_PID_SPEED:

            velocity *= (
                config.MAX_PID_SPEED / speed
            )

        return velocity

    # ======================================================
    # RESPECT PREDICTIF DES LIMITES INDIVIDUELLES
    # ======================================================

    def _clamp_to_envelope_velocity(
        self,
        pos,
        vel,
        dt=0.0
    ):

        out = np.asarray(
            vel,
            dtype=float
        ).copy()

        bounds = [
            self.x_bounds,
            self.y_bounds,
            (
                config.MIN_SAFE_Z,
                config.MAX_SAFE_Z
            ),
        ]

        for i, (lower, upper) in enumerate(bounds):

            coord = float(pos[i])

            if coord < lower:

                out[i] = max(0.0, out[i])

            elif coord > upper:

                out[i] = min(0.0, out[i])

            else:

                if dt > 0.0:

                    out[i] = np.clip(
                        out[i],
                        (lower - coord) / dt,
                        (upper - coord) / dt
                    )

                else:

                    if coord <= lower and out[i] < 0:

                        out[i] = 0.0

                    if coord >= upper and out[i] > 0:

                        out[i] = 0.0

            # Eviter de traverser toute la zone
            # pendant un seul pas de simulation.

            if dt > 0.0:

                if out[i] > 0 and coord < upper:

                    out[i] = min(
                        out[i],
                        (upper - coord) / dt
                    )

                elif out[i] < 0 and coord > lower:

                    out[i] = max(
                        out[i],
                        (lower - coord) / dt
                    )

        return out

    # ======================================================
    # DISTANCE MINIMALE ENTRE UN SEGMENT ET UN POINT
    # ======================================================

    @staticmethod
    def _segment_distance(start, end, center):

        delta = end - start

        norm_sq = float(
            np.dot(delta, delta)
        )

        if norm_sq < 1e-12:

            return float(
                np.linalg.norm(start - center)
            )

        alpha = float(
            np.clip(
                np.dot(center - start, delta)
                / norm_sq,
                0.0,
                1.0
            )
        )

        closest = start + alpha * delta

        return float(
            np.linalg.norm(closest - center)
        )

    # ======================================================
    # VERIFICATION PREDICTIVE DES ZONES CIRCULAIRES
    # ======================================================

    def _check_predicted_forbidden_zones(
        self,
        pos,
        velocity,
        dt
    ):

        start = pos[:2]

        end = start + velocity[:2] * dt

        for cx, cy, radius in config.FORBIDDEN_ZONES:

            center = np.array([cx, cy])

            safe_radius = radius + 0.25

            current_distance = np.linalg.norm(
                start - center
            )

            minimum_distance = self._segment_distance(
                start,
                end,
                center
            )

            # Si le drone est deja dans la zone,
            # autoriser uniquement une sortie sans
            # rapprochement supplementaire.

            if current_distance < safe_radius:

                if minimum_distance < current_distance - 1e-8:

                    return False

                continue

            if minimum_distance < safe_radius - 1e-8:

                return False

        return True

    # ======================================================
    # VERIFICATION PREDICTIVE INTER-DRONES
    # ======================================================

    def _check_predicted_peer_separation(
        self,
        pos,
        velocity,
        dt
    ):

        # Prediction a partir des dernieres positions
        # recues. Le voisin est suppose immobile
        # pendant ce pas de simulation.

        start = pos

        end = pos + velocity * dt

        min_distance = config.MIN_DRONE_SEPARATION_M

        for info in self.valid_peers.values():

            peer_pos = np.asarray(
                info["pos"],
                dtype=float
            )

            current_distance = np.linalg.norm(
                start - peer_pos
            )

            predicted_distance = self._segment_distance(
                start,
                end,
                peer_pos
            )

            if current_distance < min_distance:

                if predicted_distance < current_distance - 1e-8:

                    return False

            elif predicted_distance < min_distance - 1e-8:

                return False

        return True

    # ======================================================
    # VERIFICATION D'UNE COMMANDE PREDICTIVE
    # ======================================================

    def _is_predicted_velocity_safe(
        self,
        pos,
        velocity,
        dt
    ):

        return (
            self._check_predicted_forbidden_zones(
                pos,
                velocity,
                dt
            )

            and

            self._check_predicted_peer_separation(
                pos,
                velocity,
                dt
            )
        )

    # ======================================================
    # FILTRAGE FINAL DE LA COMMANDE
    # ======================================================

    def filter_final_velocity(
        self,
        pos,
        vel,
        dt
    ):

        if (
            not self._valid_vector(pos)
            or not self._valid_vector(vel)
            or not math.isfinite(dt)
            or dt <= 0.0
        ):

            self.state = STATE_EMERGENCY
            self.emergency_active = True

            self.last_reason = (
                "Commande ou position invalide"
            )

            self.last_safe_velocity = np.zeros(3)

            return self.last_safe_velocity.copy()

        pos = np.asarray(pos, dtype=float)

        if self.immobilized or (config.ENABLE_SIMULATED_BATTERY and self.battery_percent <= 0):
            self.last_safe_velocity = np.zeros(3)
            return self.last_safe_velocity.copy()

        # Les commandes fournies au FlightController sont horizontales.
        # Ne pas predire une vitesse verticale que ce controleur ignore.
        horizontal_vel = np.asarray(vel, dtype=float).copy()
        horizontal_vel[2] = 0.0
        velocity = self._limit_speed(horizontal_vel)

        velocity = self._clamp_to_envelope_velocity(
            pos,
            velocity,
            dt
        )

        if self._is_predicted_velocity_safe(
            pos,
            velocity,
            dt
        ):

            self.last_safe_velocity = velocity.copy()

            return velocity

        # Essayer une vitesse reduite si la commande
        # initiale risque de provoquer une collision.

        for factor in (0.75, 0.5, 0.25, 0.1):

            candidate = velocity * factor

            if self._is_predicted_velocity_safe(
                pos,
                candidate,
                dt
            ):

                if self.state != STATE_EMERGENCY:

                    self.state = STATE_AVOIDANCE

                    self.last_reason = (
                        "Ralentissement preventif"
                    )

                self.last_safe_velocity = candidate.copy()

                return candidate

        # Si aucune commande n'est acceptable,
        # bloquer le deplacement nominal.

        self.state = STATE_EMERGENCY
        self.emergency_active = True

        self.last_reason = (
            "Deplacement bloque par la securite"
        )

        self.last_safe_velocity = np.zeros(3)

        return self.last_safe_velocity.copy()

    # ======================================================
    # MACHINE A ETATS DE SECURITE
    # ======================================================

    def evaluate_and_filter_velocity(
        self,
        pos,
        nominal_vel,
        avoidance_vel,
        peers,
        sim_t,
        dt=0.0
    ):

        # Validation des donnees

        if (
            not self._valid_vector(pos)
            or not self._valid_vector(nominal_vel)
            or not self._valid_vector(avoidance_vel)
        ):

            self.state = STATE_EMERGENCY
            self.emergency_active = True

            self.last_reason = "Donnees invalides"

            return (
                np.zeros(3),
                self.state,
                self.last_reason
            )

        pos_arr = np.asarray(
            pos,
            dtype=float
        )

        nominal = np.asarray(
            nominal_vel,
            dtype=float
        ).copy()

        avoidance = np.asarray(
            avoidance_vel,
            dtype=float
        ).copy()

        # Le controle PD individuel gere z ; la securite filtre x et y.
        nominal[2] = 0.0
        avoidance[2] = 0.0

        self.monitor_peer_telemetry(
            sim_t,
            peers
        )

        critical_reason = self._check_critical_bounds(
            pos_arr
        )

        peer_reason = self._check_peer_separation(
            pos_arr
        )

        # --------------------------------------------------
        # ETAT EMERGENCY
        # --------------------------------------------------

        if critical_reason or peer_reason:

            self.state = STATE_EMERGENCY
            self.emergency_active = True

            self.last_reason = "; ".join(
                reason
                for reason in (
                    critical_reason,
                    peer_reason
                )
                if reason
            )

            if critical_reason:

                velocity = self._compute_recovery_vel(
                    pos_arr
                )

                # Si seul z necessite une correction, conserver la capacite
                # de separation horizontale en cas de voisin trop proche.
                if peer_reason and np.linalg.norm(velocity[:2]) <= 1e-8:
                    velocity = self._emergency_peer_repulsion(pos_arr)

            else:

                velocity = self._emergency_peer_repulsion(
                    pos_arr
                )

            velocity = self._limit_speed(velocity)

            velocity = self._clamp_to_envelope_velocity(
                pos_arr,
                velocity,
                dt
            )

            if dt > 0:

                velocity = self.filter_final_velocity(
                    pos_arr,
                    velocity,
                    dt
                )

            self.last_safe_velocity = velocity.copy()

            return (
                velocity,
                self.state,
                self.last_reason
            )

        self.emergency_active = False

        # --------------------------------------------------
        # EVITEMENT DES ZONES INTERDITES
        # --------------------------------------------------

        zone_repulsion = self._forbidden_zone_repulsion(
            pos_arr
        )

        has_avoidance = (
            np.linalg.norm(avoidance) > 1e-4
            or np.linalg.norm(zone_repulsion) > 1e-4
        )

        warning_reason = self._check_warning_conditions(
            pos_arr,
            peers,
            sim_t
        )

        # --------------------------------------------------
        # FUSION DES COMMANDES
        # --------------------------------------------------

        combined = (
            nominal
            + avoidance
            + zone_repulsion
        )

        combined = self._limit_speed(combined)

        # --------------------------------------------------
        # MISE A JOUR DE L'ETAT
        # --------------------------------------------------

        if has_avoidance:

            self.state = STATE_AVOIDANCE

            self.last_reason = (
                warning_reason
                or "Evitement actif"
            )

        elif warning_reason:

            self.state = STATE_WARNING

            self.last_reason = warning_reason

        else:

            self.state = STATE_NORMAL

            self.last_reason = ""

        # --------------------------------------------------
        # FILTRAGE DE SECURITE
        # --------------------------------------------------

        if dt > 0:

            safe_velocity = self.filter_final_velocity(
                pos_arr,
                combined,
                dt
            )

        else:

            safe_velocity = self._clamp_to_envelope_velocity(
                pos_arr,
                combined
            )

        self.last_safe_velocity = safe_velocity.copy()

        return (
            safe_velocity,
            self.state,
            self.last_reason
        )

    # ======================================================
    # AUTORISATION D'EXECUTION DES MISSIONS
    # ======================================================

    def can_execute_mission(self):

        return (
            self.state != STATE_EMERGENCY
            and not self.emergency_active
            and self.health_state not in ("UNAVAILABLE",)
            and not self.return_required
        )

    # ======================================================
    # INFORMATIONS DE SECURITE
    # ======================================================

    def get_state(self):

        return self.state

    def get_reason(self):

        return self.last_reason

    def get_safety_status(self):

        return {
            "drone": self.name,

            "role": self.role,

            "zone": self.zone,

            "state": self.state,

            "reason": self.last_reason,

            "emergency_active": self.emergency_active,

            "mission_allowed": self.can_execute_mission(),
            "health": self.get_health_status(),

            "closest_peer_distance": (
                self.closest_peer_distance
                if math.isfinite(
                    self.closest_peer_distance
                )
                else None
            ),

            "stale_peers": sorted(
                self.stale_peers
            ),

            "safe_velocity": (
                self.last_safe_velocity.tolist()
            ),

            "target_z": self.target_z,
            "safe_pose": self.safe_pose.tolist(),
            "flight_bounds": {
                "x": list(self.x_bounds),
                "y": list(self.y_bounds),
                "z": [float(config.MIN_SAFE_Z), float(config.MAX_SAFE_Z)],
            },
        }
