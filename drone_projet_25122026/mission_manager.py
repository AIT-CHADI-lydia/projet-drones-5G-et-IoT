# mission_manager.py
# Gestion des missions : maitre stationnaire, deux esclaves et relais coordonne

import math
import uuid
import numpy as np

import config


class MissionManager:

    def __init__(self, drone_name, communicator):

        self.name = drone_name
        self.communicator = communicator

        self.role = config.DRONE_ROLES.get(
            drone_name, "UNKNOWN"
        )

        self.zone = config.DRONE_ZONES.get(
            drone_name, "unknown"
        )

        self.enabled = config.ENABLE_MISSION_MANAGEMENT

        self.is_master = self.name == config.MASTER_DRONE
        self.is_slave = self.name in config.SLAVE_DRONES
        self.is_relay_source = self.name == config.HANDOVER_SOURCE_DRONE
        self.is_relay_receiver = self.name == config.HANDOVER_RECEIVER_DRONE
        self.state = "COORDINATING" if self.is_master else "PATROL"

        self.active_mission = None
        self.remote_missions = {}
        self.mission_history = {}

        self.last_assignment_t = -float("inf")
        self.assignment_times = {}
        self.suspended_missions = {}
        self.handover_request = {}

        self.target_position = None
        self.target_last_seen = None

        self.verification_start_t = None
        self.communication_lost_since = None
        self.autonomy_active = False
        self.autonomy_risk_manager = None
        self.last_autonomy_check_t = -float("inf")
        self.autonomy_attempts = {}
        self.pending_autonomy_results = {}
        self.local_safety_state = "NORMAL"

        # Historique borne : evite les doublons apres fin de mission.
        self._handover_closed = {}
        self._handover_ack_cache = {}
        self._cancelled_relay_missions = {}
        self._reset_handover()

    # ========================================================
    # IDENTIFIANT UNIQUE
    # ========================================================

    def _generate_mission_id(self):

        return (
            f"{self.name}-"
            f"{uuid.uuid4().hex[:12]}"
        )

    # ========================================================
    # CREATION D'UNE MISSION
    # ========================================================

    def create_mission(
        self,
        command,
        receiver,
        sim_t,
        target_id=None,
        target_position=None,
        priority=None,
        timeout=None,
        reason=""
    ):

        if command not in config.MISSION_TYPES:
            return None

        if receiver not in config.SLAVE_DRONES:
            return None

        if priority is None:

            priority = config.MISSION_PRIORITIES.get(
                command, 1
            )

        if timeout is None:

            timeout = config.MISSION_TIMEOUTS.get(
                command,
                config.MISSION_DEFAULT_TIMEOUT_S
            )

        return {
            "mission_id": self._generate_mission_id(),

            "sender": self.name,
            "receiver": receiver,

            "command": command,

            "target_id": target_id,

            "target_position": (
                list(target_position)
                if target_position is not None
                else None
            ),

            "priority": int(priority),
            "timeout": float(timeout),

            "reason": reason,

            "created_t": float(sim_t),

            "status": "PENDING",
        }

    # ========================================================
    # ATTRIBUTION D'UNE MISSION PAR LE MAITRE
    # ========================================================

    def assign_mission(
        self,
        receiver,
        command,
        sim_t,
        target_id=None,
        target_position=None,
        priority=None,
        timeout=None,
        reason=""
    ):

        if not self.enabled:
            return None

        if not self.is_master or receiver not in config.SLAVE_DRONES:
            return None

        # Une mission de suivi ordinaire appartient a l'esclave de la zone.
        if command == "FOLLOW_TARGET" and target_position is not None:
            if self.select_zone_drone(target_position) != receiver:
                return None
        if command == "HANDOVER" and receiver != config.HANDOVER_RECEIVER_DRONE:
            return None

        # Eviter l'attribution repetee de la meme mission

        for record in self.remote_missions.values():

            mission = record["mission"]

            if record["status"] in {
                "PENDING",
                "ACCEPTED",
                "EXECUTING", "SUSPENDED"
            }:

                if (
                    mission["receiver"] == receiver
                    and mission["command"] == command
                    and mission.get("target_id") == target_id
                ):

                    return mission["mission_id"]

        if (
            sim_t - self.assignment_times.get(receiver, -float("inf"))
            < config.MISSION_COOLDOWN_S
        ):
            return None

        mission = self.create_mission(
            command=command,
            receiver=receiver,
            sim_t=sim_t,
            target_id=target_id,
            target_position=target_position,
            priority=priority,
            timeout=timeout,
            reason=reason
        )

        if mission is None:
            return None

        mission_id = mission["mission_id"]

        # Toutes les missions mobiles sont distantes : le maitre reste en station.
        self.remote_missions[mission_id] = {
            "mission": mission,
            "status": "PENDING",
            "last_send_t": sim_t,
            "last_update_t": sim_t,
            "retries": 0,
        }

        self.communicator.publish_mission_command(
            receiver,
            mission
        )

        self.last_assignment_t = sim_t
        self.assignment_times[receiver] = sim_t

        return mission_id

    # ========================================================
    # VALIDATION D'UNE POSITION
    # ========================================================

    @staticmethod
    def _valid_position(position):

        if position is None:
            return False

        try:

            p = np.asarray(
                position,
                dtype=float
            )

            return (
                p.shape in {(2,), (3,)}
                and np.all(np.isfinite(p))
            )

        except (TypeError, ValueError):

            return False

    # ========================================================
    # LIMITATION D'UNE CIBLE A LA ZONE DE VOL
    # ========================================================

    @staticmethod
    def select_zone_drone(position):
        """Esclave responsable de la zone physique du point (y=0 autorise)."""
        if not MissionManager._valid_position(position):
            return None
        x, y = map(float, position[:2])
        zone = "interdite" if y > config.ZONE_BOUNDARY_Y else "autorisee"
        bounds = config.INDUSTRIAL_ZONES[zone]
        if (bounds["x_bounds"][0] <= x <= bounds["x_bounds"][1]
                and bounds["y_bounds"][0] <= y <= bounds["y_bounds"][1]):
            return config.ZONE_PATROL_DRONES[zone]
        return None

    def _boundary_position(self, position, drone_name):
        if not self._valid_position(position):
            return None
        bounds = config.DRONE_FLIGHT_BOUNDS[drone_name]
        margin = config.MISSION_BOUNDARY_MARGIN_M
        x_min, x_max = bounds["x"]
        y_min, y_max = bounds["y"]
        sign = 1 if config.DRONE_ZONES[drone_name] == "interdite" else -1
        x = float(np.clip(position[0], x_min + margin, x_max - margin))
        y = float(np.clip(config.ZONE_BOUNDARY_Y + sign * config.BOUNDARY_OBSERVATION_DISTANCE_M,
                          y_min + margin, y_max - margin))
        p = np.array([x, y, config.get_target_z(drone_name)], dtype=float)
        return p if self._is_safe_target(p) else None

    def _clamp_target(self, position):

        if not self._valid_position(position):
            return None

        bounds = config.DRONE_FLIGHT_BOUNDS.get(
            self.name,
            {
                "x": config.SAFE_X_BOUNDS,
                "y": config.SAFE_Y_BOUNDS,
            }
        )

        margin = config.MISSION_BOUNDARY_MARGIN_M

        x_min, x_max = bounds["x"]
        y_min, y_max = bounds["y"]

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
            [x, y, config.get_target_z(self.name)],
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

            distance = math.hypot(
                position[0] - cx,
                position[1] - cy
            )

            if distance <= radius + 0.5:

                return False

        return True

    # ========================================================
    # VALIDATION D'UNE MISSION
    # ========================================================

    def validate_mission(self, mission, *, local_autonomy=False):

        command = mission.get("command")

        if not self.is_slave:
            return False, "Maitre coordinateur stationnaire"

        if mission.get("receiver") != self.name:

            return False, "Destinataire incorrect"

        if local_autonomy:
            if not (
                self.is_slave
                and self.autonomy_active
                and getattr(config, "ENABLE_LOCAL_AUTONOMY", False)
                and mission.get("sender") == self.name
                and command == "VERIFY_ZONE"
            ):
                return False, "Autonomie locale non autorisee"
        elif mission.get("sender") != config.MASTER_DRONE:
            return False, "Emetteur non autorise"

        if command not in config.MISSION_TYPES:

            return False, "Commande inconnue"

        if not mission.get("mission_id"):
            return False, "Identifiant manquant"

        if command == "HANDOVER":
            if not self.is_relay_receiver:
                return False, "Receveur du relais incorrect"
            if mission["mission_id"] in self._cancelled_relay_missions:
                return False, "Relais deja annule"
            position = mission.get("target_position")
            if self.select_zone_drone(position) != self.name:
                return False, "Point de preparation hors zone"
            if not self._is_safe_target(self._clamp_target(position)):
                return False, "Point de preparation dangereux"
        if command == "FOLLOW_TARGET" and mission.get("target_position") is not None:
            if self.select_zone_drone(mission["target_position"]) != self.name:
                return False, "Cible hors zone de surveillance"

        try:

            timeout = float(mission["timeout"])
            priority = int(mission["priority"])

            if not math.isfinite(timeout) or timeout <= 0:

                return False, "Timeout invalide"

            if not 1 <= priority <= 5:

                return False, "Priorite invalide"

        except (KeyError, TypeError, ValueError, OverflowError):

            return False, "Parametres invalides"

        if command in {"FOLLOW_TARGET", "HANDOVER", "CROSS_CHECK", "ANTICIPATE_TARGET"}:

            if not mission.get("target_id"):

                return False, "Identifiant cible manquant"

        if command in {
            "VERIFY_ZONE",
            "MONITOR_ACCESS",
            "INTERCEPT", "CROSS_CHECK", "COVER_ZONE",
            "ANTICIPATE_TARGET", "REQUEST_ASSISTANCE"
        }:

            position = mission.get("target_position")

            if not self._valid_position(position):

                return False, "Position cible invalide"

            safe_position = self._clamp_target(
                position
            )

            if config.REJECT_UNSAFE_MISSIONS:

                if np.linalg.norm(np.asarray(position[:2], dtype=float) - safe_position[:2]) > config.MISSION_BOUNDARY_MARGIN_M + 1e-6:
                    return False, "Point hors zone de vol"

                if not self._is_safe_target(
                    safe_position
                ):

                    return False, "Position dangereuse"

        return True, "Mission valide"

    # ========================================================
    # PUBLICATION DE L'ETAT
    # ========================================================

    def _publish_status(
        self,
        mission,
        status,
        sim_t,
        reason="",
        force=True
    ):

        payload = {
            "mission_id": mission["mission_id"],
            "command": mission["command"],
            "target_id": mission.get("target_id"),

            "status": status,
            "drone_state": self.state,

            "reason": reason,

            "receiver": config.MASTER_DRONE,
            "origin": mission.get("origin", "MASTER"),
        }

        self.communicator.publish_mission_status(
            sim_t,
            payload,
            force=force
        )

    # ========================================================
    # ACCEPTATION D'UNE MISSION
    # ========================================================

    def accept_mission(self, mission, sim_t, *, local_autonomy=False):

        if not self.enabled:
            return False

        valid, reason = self.validate_mission(
            mission, local_autonomy=local_autonomy
        )

        if valid:
            try:
                age = sim_t - float(mission["created_t"])
                if not math.isfinite(age) or age < -0.5 or age > float(mission["timeout"]):
                    valid, reason = False, "Commande expiree"
            except (KeyError, TypeError, ValueError):
                valid, reason = False, "Horodatage invalide"
        if valid and self.local_safety_state == "EMERGENCY" and mission.get("command") not in {"CANCEL_MISSION", "RESUME_PATROL"}:
            valid, reason = False, "Drone indisponible : securite prioritaire"

        if not valid:

            if mission.get("mission_id") and mission.get("command"):

                self._publish_status(
                    mission,
                    "REJECTED",
                    sim_t,
                    reason
                )

            return False

        mission_id = mission["mission_id"]
        command = mission["command"]

        # Gestion des retransmissions MQTT

        if self.active_mission is not None:

            if (
                self.active_mission["mission_id"]
                == mission_id
            ):

                self._publish_status(
                    self.active_mission,
                    self.active_mission["status"],
                    sim_t
                )

                return True

        if mission_id in self.suspended_missions:
            self._publish_status(self.suspended_missions[mission_id], "SUSPENDED", sim_t)
            return True

        # Mission deja terminee

        if mission_id in self.mission_history:

            previous = self.mission_history[mission_id]

            self._publish_status(
                previous,
                previous["status"],
                sim_t
            )

            return True

        # Suspension et reprise explicites : target_id = identifiant de mission.
        if command in {"SUSPEND_MISSION", "RESUME_MISSION"}:
            if command == "SUSPEND_MISSION":
                ok = (self.active_mission is not None and
                      mission.get("target_id") == self.get_mission_id() and
                      self._suspend_active(sim_t))
            else:
                ok = self._resume_suspended(mission.get("target_id"), sim_t)
            completed = dict(mission, status="COMPLETED" if ok else "REJECTED")
            self.mission_history[mission_id] = completed
            self._publish_status(completed, completed["status"], sim_t)
            return ok

        # Commandes d'annulation et de reprise

        if command in {
            "CANCEL_MISSION",
            "RESUME_PATROL"
        }:

            requested = mission.get("target_id")
            if command == "CANCEL_MISSION" and requested:
                if requested == self.get_mission_id():
                    self.cancel_mission(sim_t, "Commande du maitre")
                elif requested in self.suspended_missions:
                    old = self.suspended_missions.pop(requested)
                    old["status"] = "CANCELLED"
                    self.mission_history[requested] = old
                    self._publish_status(old, "CANCELLED", sim_t)
                else:
                    self._publish_status(mission, "REJECTED", sim_t, "Mission inconnue")
                    return False
            else:
                self.cancel_mission(sim_t, "Commande du maitre")
                for mid, old in list(self.suspended_missions.items()):
                    old["status"] = "CANCELLED"
                    self.mission_history[mid] = old
                    self._publish_status(old, "CANCELLED", sim_t)
                self.suspended_missions.clear()

            completed = dict(mission)
            completed["status"] = "COMPLETED"

            self.mission_history[mission_id] = completed

            self._publish_status(
                completed,
                "COMPLETED",
                sim_t
            )

            return True

        # Gestion des priorites

        if self.active_mission is not None:

            current_priority = int(
                self.active_mission["priority"]
            )

            new_priority = int(
                mission["priority"]
            )

            if (
                not config.ENABLE_MISSION_PREEMPTION
                or new_priority - current_priority < config.MISSION_PREEMPTION_MIN_PRIORITY_GAP
            ):

                self._publish_status(
                    mission,
                    "BUSY",
                    sim_t,
                    "Mission prioritaire en cours"
                )

                return False

            # Interruption de la mission precedente

            if not self._suspend_active(sim_t):
                self.finish_mission("CANCELLED", sim_t, "Remplacee par une mission prioritaire")

        # Initialisation de la nouvelle mission

        self.active_mission = dict(mission)
        # L'origine n'est jamais accordee sur la seule foi d'un message MQTT.
        self.active_mission["origin"] = "LOCAL_AUTONOMY" if local_autonomy else "MASTER"

        self.active_mission["status"] = "ACCEPTED"

        self.active_mission["accepted_t"] = sim_t
        self.active_mission["started_t"] = sim_t

        self.target_position = None
        self.target_last_seen = None

        self.verification_start_t = None

        # Un message de coordination peut arriver avant la commande MQTT.
        if not (self.is_relay_receiver
                and self.handover_state == "SEARCHING"
                and command == "HANDOVER"
                and self.handover_target_id == mission.get("target_id")
                and self.handover_request.get("relay_mission_id") == mission_id):
            self._handover_mark_closed(sim_t)
            self._reset_handover()
        else:
            self._handover_clear_evidence()

        position = mission.get("target_position")

        if self._valid_position(position):

            self.target_position = self._clamp_target(
                position
            )

        self.state = "MISSION"

        self._publish_status(
            self.active_mission,
            "ACCEPTED",
            sim_t
        )

        print(
            f"[{self.name}][MISSION] "
            f"Acceptee : {command} | ID={mission_id}"
        )

        return True

    # ========================================================
    # TRAITEMENT DES COMMANDES RECUES
    # ========================================================

    def process_incoming_commands(self, sim_t):

        commands = (
            self.communicator.pop_mission_commands()
        )

        for mission in commands:

            self.accept_mission(
                mission,
                sim_t
            )

    # ========================================================
    # SUIVI DES MISSIONS DISTANTES PAR LE MAITRE
    # ========================================================

    def process_remote_status(self, sim_t):

        statuses = (
            self.communicator.pop_mission_status()
        )

        results = (
            self.communicator.pop_mission_results()
        )

        if self.name != config.MASTER_DRONE:
            return

        terminal_states = {
            "COMPLETED",
            "FAILED",
            "CANCELLED",
            "TIMEOUT",
            "REJECTED",
            "BUSY",
        }

        for message in statuses + results:

            mission_id = message.get("mission_id")

            record = self.remote_missions.get(
                mission_id
            )

            if record is None:
                continue

            sender = (
                message.get("sender")
                or message.get("drone")
            )

            if sender != record["mission"]["receiver"]:
                continue

            status = message.get("status")

            if status not in config.MISSION_STATES:
                continue

            if record["status"] in terminal_states:
                continue

            if record["status"] == "SUSPENDED" and status in {"ACCEPTED", "EXECUTING"}:
                record["mission"]["created_t"] = sim_t
            record["status"] = status
            record["last_update_t"] = sim_t
            record["last_message"] = message

            if status in terminal_states:

                print(
                    f"[{self.name}][MISSION] "
                    f"{mission_id} : {status}"
                )

    # ========================================================
    # RETRANSMISSION ET TIMEOUT DES MISSIONS DISTANTES
    # ========================================================

    def update_remote_missions(self, sim_t):

        if self.name != config.MASTER_DRONE:
            return

        for record in self.remote_missions.values():

            mission = record["mission"]
            status = record["status"]

            if status not in {
                "PENDING",
                "ACCEPTED",
                "EXECUTING", "SUSPENDED"
            }:

                continue

            elapsed = (
                sim_t - mission["created_t"]
            )

            if elapsed > mission["timeout"] and status != "SUSPENDED":

                record["status"] = "TIMEOUT"

                continue

            if status != "PENDING":
                continue
            # Pas de retransmission vers un drone indisponible.
            if not self._peer_available(mission["receiver"]):
                continue

            elapsed_send = (
                sim_t - record["last_send_t"]
            )

            if (
                elapsed_send
                < config.MISSION_ACK_TIMEOUT_S
            ):

                continue

            if (
                record["retries"]
                >= config.MISSION_MAX_RETRIES
            ):

                record["status"] = "TIMEOUT"

                print(
                    f"[{self.name}][MISSION] "
                    "Absence de confirmation"
                )

                continue

            self.communicator.publish_mission_command(
                mission["receiver"],
                mission
            )

            record["retries"] += 1
            record["last_send_t"] = sim_t

    # ========================================================
    # RECHERCHE DE L'OBJET A SUIVRE
    # ========================================================

    def _find_target(
        self,
        target_id,
        objects,
        sim_t
    ):

        candidates = []

        for obj in objects:

            if obj.get("object_id") != target_id:
                continue

            if not obj.get("visible", True):
                continue

            if not self._valid_position(
                obj.get("position")
            ):
                continue

            last_seen = float(
                obj.get("last_seen", sim_t)
            )

            age = sim_t - last_seen

            if not (
                0 <= age
                <= config.OBJECT_TRACK_TIMEOUT_S
            ):

                continue

            candidates.append(obj)

        if not candidates:
            return None

        # Priorite aux observations les plus recentes

        return max(
            candidates,
            key=lambda obj: (
                obj.get("last_seen", 0.0),
                obj.get("observer") == self.name
            )
        )

    # ========================================================
    # CALCUL D'UNE POSITION DE SUIVI
    # ========================================================

    def _compute_follow_position(self, drone_position, obj):
        if not self._valid_position(drone_position) or not self._valid_position(obj.get("position")):
            return None

        object_xy = np.asarray(obj["position"], dtype=float)[:2]
        drone_xy = np.asarray(drone_position, dtype=float)[:2]
        delta = drone_xy - object_xy
        angle = math.atan2(delta[1], delta[0])

        r_min = float(config.FOLLOW_MIN_DISTANCE_M)
        r_max = float(config.FOLLOW_MAX_DISTANCE_M)
        preferred = float(config.FOLLOW_DISTANCE_M)
        if not 0 < r_min <= preferred <= r_max:
            return None

        radii = sorted(set(np.linspace(r_min, r_max, 13).tolist() + [preferred]))
        best_target = None
        best_score = float("inf")

        # Recherche de positions alternatives autour de la cible.
        for radius in radii:
            for offset in np.linspace(0, 2 * math.pi, 36, endpoint=False):
                theta = angle + offset
                candidate = object_xy + radius * np.array([
                    math.cos(theta), math.sin(theta)
                ])
                target = self._clamp_target(candidate)
                if not self._is_safe_target(target):
                    continue

                actual_distance = float(np.linalg.norm(target[:2] - object_xy))
                if actual_distance < r_min - 1e-6 or actual_distance > r_max + 1e-6:
                    continue

                travel = float(np.linalg.norm(target[:2] - drone_xy))
                # Privilegier la distance nominale et limiter le deplacement.
                score = 2.0 * abs(actual_distance - preferred) + 0.25 * travel
                if score < best_score:
                    best_score = score
                    best_target = target

        return best_target

    # ========================================================
    # EXECUTION DE FOLLOW_TARGET
    # ========================================================

    def _execute_follow(
        self,
        drone_position,
        objects,
        sim_t
    ):

        mission = self.active_mission

        target_id = mission["target_id"]

        self.state = "FOLLOWING"

        obj = self._find_target(
            target_id,
            objects,
            sim_t
        )

        if self.is_relay_receiver and mission["command"] == "HANDOVER" and (
                obj is None or not self._handover_inside(obj)):
            preparing = self.handover_state in {"IDLE", "SEARCHING"}
            if preparing:
                self.state = "ANTICIPATING"
                reference = obj["position"] if obj is not None else mission.get("target_position")
                self.target_position = self._boundary_position(reference, self.name)
                return

        if obj is None:

            # Pendant un relais, attendre la confirmation independamment
            # de la portee du capteur de l'esclave.
            if (self.is_relay_source
                    and self.handover_state == "REQUESTED"
                    and self.handover_request.get("mission_id") == self.get_mission_id()):
                self.state = "WAITING_HANDOVER"
                self.target_position = None
                return

            reference_t = (
                self.target_last_seen
                if self.target_last_seen is not None
                else mission["started_t"]
            )

            if (
                sim_t - reference_t
                > config.FOLLOW_TARGET_LOST_TIMEOUT_S
            ):

                self.finish_mission(
                    "FAILED",
                    sim_t,
                    "Cible perdue"
                )

            # Attendre sans poursuivre une position obsolete

            self.target_position = None

            return

        self.target_last_seen = float(
            obj.get("last_seen", sim_t)
        )

        object_zone = "interdite" if float(obj["position"][1]) > config.ZONE_BOUNDARY_Y else "autorisee"

        if self.is_relay_receiver and object_zone != self.zone:
            self.finish_mission("COMPLETED", sim_t, "Cible sortie de la zone interdite")
            return

        if self.is_relay_source and object_zone == "interdite" and not self._handover_inside(obj):
            self.finish_mission("COMPLETED", sim_t, "Cible hors du secteur de relais")
            return

        # L'esclave ne doit pas suivre le camion
        # physiquement dans la zone interdite

        if (
            self.is_relay_source
            and object_zone == "interdite"
        ):

            if config.ENABLE_HANDOVER:

                if (self.handover_state == "FAILED"
                        and self._handover_crossed_t is not None):
                    self.finish_mission("FAILED", sim_t, "Transfert non confirme")
                    return

                self._prepare_handover(
                    obj,
                    sim_t
                )

                self.state = "WAITING_HANDOVER"

                observation_position = [
                    obj["position"][0],
                    config.ZONE_BOUNDARY_Y
                    - config.BOUNDARY_OBSERVATION_DISTANCE_M
                ]

                self.target_position = (
                    self._clamp_target(
                        observation_position
                    )
                )

                if not self._is_safe_target(
                    self.target_position
                ):

                    self.target_position = None

                return

            self.finish_mission(
                "COMPLETED",
                sim_t,
                "Cible sortie de la zone autorisee"
            )

            return

        # Si la cible renonce au franchissement, annuler l'ancien relais.
        # Une nouvelle approche aura un identifiant distinct.
        if (self.is_relay_source
                and object_zone == "autorisee"
                and self.handover_state in {"REQUESTED", "FAILED"}
                and (self._handover_crossed_t is not None
                     or (obj.get("velocity_valid", False)
                         and obj.get("velocity", [0.0, 0.0, 0.0])[1]
                             < config.RISK_MIN_APPROACH_SPEED_M_S)
                     or obj.get("distance_to_boundary", float("inf"))
                         > config.HANDOVER_TRIGGER_DISTANCE_M)):
            self._cancel_pending_handover(sim_t)

        self.target_position = (
            self._compute_follow_position(
                drone_position,
                obj
            )
        )

        if self.target_position is None:

            self.finish_mission(
                "FAILED",
                sim_t,
                "Position de suivi inaccessible"
            )

            return

        # Preparation anticipee du transfert

        if (
            self.is_relay_source
            and config.ENABLE_HANDOVER
            and object_zone == "autorisee"
            and obj.get("velocity_valid", False)
        ):

            distance = obj.get(
                "distance_to_boundary",
                float("inf")
            )

            vy = obj.get(
                "velocity",
                [0.0, 0.0, 0.0]
            )[1]

            if (
                distance <= config.HANDOVER_TRIGGER_DISTANCE_M
                and vy >= config.RISK_MIN_APPROACH_SPEED_M_S
            ):

                self._prepare_handover(
                    obj,
                    sim_t
                )

    # ========================================================
    # PREPARATION ET TRANSFERT DE SURVEILLANCE (MQTT)
    # ========================================================

    def _reset_handover(self, state="IDLE"):
        self.handover_state = state
        self.handover_start_t = None
        self.handover_target_id = None
        self.handover_request = {}
        self._handover_crossed_t = None
        self._handover_last_send = -float("inf")
        self._handover_first_evidence = None
        self._handover_last_evidence = None
        self._handover_count = 0
        self._handover_evidence_source = None
        self._handover_acked = False
        self._handover_report_t = -float("inf")

    def _handover_mark_closed(self, sim_t):
        hid = self.handover_request.get("handover_id")
        if hid:
            self._handover_closed[hid] = sim_t

    def _handover_clear_evidence(self):
        self._handover_first_evidence = None
        self._handover_last_evidence = None
        self._handover_count = 0
        self._handover_evidence_source = None

    def _handover_inside(self, obj):
        # y=0 appartient a la zone autorisee. Verifier aussi les limites x/y.
        if not self._valid_position(obj.get("position")):
            return False
        x, y = obj["position"][:2]
        bounds = config.INDUSTRIAL_ZONES["interdite"]
        lo_x, hi_x = bounds["x_bounds"]
        lo_y, hi_y = bounds["y_bounds"]
        return (lo_x <= x <= hi_x and lo_y <= y <= hi_y
                and y > config.ZONE_BOUNDARY_Y)

    def _handover_send(self, payload, sim_t, force=False):
        interval = max(0.2, float(getattr(config, "HANDOVER_RETRY_INTERVAL_S", 0.5)))
        if not force and sim_t - self._handover_last_send < interval:
            return False
        self._handover_last_send = sim_t
        return self.communicator.publish_handover(sim_t, payload)

    def _prepare_handover(self, obj, sim_t):
        if not config.ENABLE_HANDOVER or self.active_mission is None:
            return
        if not self.is_relay_source:
            return
        crossed = self._handover_inside(obj)
        if self.handover_state == "CONFIRMED":
            return
        # Un echec avant l'entree autorise une nouvelle tentative au
        # franchissement; un echec apres l'entree ne relance pas en boucle.
        if self.handover_state == "FAILED":
            if not crossed or self._handover_crossed_t is not None:
                return
            self._handover_mark_closed(sim_t)
            self._reset_handover()

        if self.handover_state != "REQUESTED":
            self._reset_handover("REQUESTED")
            self.handover_target_id = obj["object_id"]
            self.handover_start_t = sim_t
            self.handover_request = {
                "handover_id": self._generate_mission_id(),
                "mission_id": self.active_mission["mission_id"],
                "receiver": config.HANDOVER_COORDINATOR,
                "object_id": obj["object_id"],
                "status": "REQUESTED",
            }
            print(f"[{self.name}][HANDOVER] Demande pour {obj['object_id']}")

        if (self.handover_target_id != obj.get("object_id")
                or self.handover_request.get("mission_id") != self.get_mission_id()):
            return
        if crossed and self._handover_crossed_t is None:
            self._handover_crossed_t = sim_t
            print(f"[{self.name}][HANDOVER] Franchissement : attente du relais")

        self.handover_request.update(
            position=list(obj["position"]),
            velocity=(list(obj["velocity"]) if self._valid_position(obj.get("velocity"))
                      else [0.0, 0.0, 0.0]),
            zone=obj.get("zone"),
            visual_confirmed=bool(obj.get("visual_confirmed", False)),
            crossed=self._handover_crossed_t is not None,
        )
        self._handover_send(self.handover_request, sim_t)

    def _handover_timeout(self, sim_t):
        if self.handover_start_t is None:
            return False
        timeout = float(config.HANDOVER_TIMEOUT_S)
        if self._handover_crossed_t is not None:
            return sim_t - self._handover_crossed_t > timeout
        # Le compte a rebours de transfert ne commence qu'a l'entree.
        # La phase d'anticipation a tout de meme une borne.
        preparation = float(config.HANDOVER_PREPARATION_TIME_S)
        return sim_t - self.handover_start_t > preparation + timeout

    def _handover_local_evidence(self, local_objects, sim_t):
        """Une preuve locale fraiche, jamais une observation MQTT distante.

        Le mode SUPERVISOR_TEST est reserve a Webots pour tester le protocole
        sans pretendre obtenir une identification camera. Il est desactive
        par defaut et ne change jamais visual_confirmed.
        """
        local = [o for o in local_objects
                 if o.get("observer") == self.name
                 and o.get("object_id") == self.handover_target_id
                 and self._handover_inside(o)]
        obj = self._find_target(self.handover_target_id, local, sim_t)
        if obj is None:
            return None, None, None

        # Ne pas accepter l'absence d'horodatage ni une image repetee.
        if obj.get("visual_confirmed") and obj.get("visual_detected"):
            try:
                stamp = float(obj["visual_t"])
                max_age = float(getattr(config, "CROSS_CHECK_MAX_OBSERVATION_AGE_S",
                                        config.OBJECT_TRACK_TIMEOUT_S))
                if math.isfinite(stamp) and 0 <= sim_t - stamp <= max_age:
                    return obj, stamp, "VISUAL"
            except (KeyError, TypeError, ValueError):
                pass

        # Option explicite, distincte de REQUIRE_VISUAL_CONFIRMATION.
        # Uniquement pour la validation du protocole en simulation.
        if (getattr(config, "HANDOVER_TEST_ALLOW_SUPERVISOR", False)
                or not config.REQUIRE_VISUAL_CONFIRMATION):
            if obj.get("position_source") == "SUPERVISOR":
                try:
                    stamp = float(obj["last_seen"])
                    if math.isfinite(stamp) and 0 <= sim_t - stamp <= config.OBJECT_TRACK_TIMEOUT_S:
                        return obj, stamp, "SUPERVISOR_TEST"
                except (KeyError, TypeError, ValueError):
                    pass
        return obj, None, None

    def _handover_update_evidence(self, stamp, source):
        if stamp is None or source is None:
            self._handover_clear_evidence()
            return False
        max_gap = max(2.0 * float(config.DETECTION_INTERVAL_S), 0.5)
        previous = self._handover_last_evidence
        if (previous is None or source != self._handover_evidence_source
                or stamp < previous or stamp - previous > max_gap):
            self._handover_clear_evidence()
            self._handover_first_evidence = stamp
            self._handover_last_evidence = stamp
            self._handover_evidence_source = source
            self._handover_count = 1
        elif stamp > previous + 1e-6:
            self._handover_last_evidence = stamp
            self._handover_count += 1

        # Au moins deux observations DISTINCTES sur une duree minimale.
        return (self._handover_count >= max(2, int(config.HANDOVER_MIN_DETECTIONS))
                and self._handover_last_evidence - self._handover_first_evidence
                >= float(config.HANDOVER_CONFIRMATION_DURATION_S) - 1e-6)

    def _handover_confirmation_valid(self, message):
        source = message.get("confirmation_source")
        return (
            (source == "VISUAL" and message.get("visual_confirmed") is True)
            or (source == "SUPERVISOR_TEST"
                and message.get("visual_confirmed") is False
                and (getattr(config, "HANDOVER_TEST_ALLOW_SUPERVISOR", False)
                     or not config.REQUIRE_VISUAL_CONFIRMATION))
        )

    def _handover_matches(self, message):
        return (
            message.get("handover_id") == self.handover_request.get("handover_id")
            and message.get("object_id") == self.handover_target_id
            and message.get("mission_id") == self.handover_request.get("mission_id")
        )

    def _handover_cache_send(self, payload, sim_t):
        hid = payload["handover_id"]
        self._handover_ack_cache[hid] = (sim_t, dict(payload), sim_t, 1)
        self.communicator.publish_handover(sim_t, payload)

    def _handover_message(self, status, receiver, **extra):
        return {
            "handover_id": self.handover_request.get("handover_id"),
            "mission_id": self.handover_request.get("mission_id"),
            "object_id": self.handover_target_id,
            "relay_mission_id": self.handover_request.get("relay_mission_id"),
            "receiver": receiver,
            "status": status,
            **extra,
        }

    def _handover_cancel_receiver(self, sim_t):
        if self.handover_request.get("relay_mission_id"):
            self._handover_cache_send(
                self._handover_message("CANCELLED", config.HANDOVER_RECEIVER_DRONE),
                sim_t,
            )

    def _coordinator_handover(self, message, sim_t):
        """Le maitre valide et relaye les messages, sans suivre la cible."""
        sender = message["sender"]
        status = message.get("status")
        hid = message["handover_id"]
        source_drone = config.HANDOVER_SOURCE_DRONE
        relay_drone = config.HANDOVER_RECEIVER_DRONE

        if sender == source_drone and status == "REQUESTED":
            if hid in self._handover_closed:
                return
            record = self.remote_missions.get(message.get("mission_id"))
            if not record or record["mission"].get("receiver") != source_drone:
                return
            if (record["mission"].get("target_id") != message["object_id"]
                    or record["mission"].get("command") not in {"FOLLOW_TARGET", "HANDOVER"}
                    or record["status"] not in {"PENDING", "ACCEPTED", "EXECUTING"}):
                return
            if not self._valid_position(message.get("position")):
                return
            if not self._handover_matches(message):
                if (self.handover_state in {"SEARCHING", "CONFIRMED"}
                        and not self._handover_acked
                        and not self._handover_timeout(sim_t)):
                    return
                self._handover_mark_closed(sim_t)
                self._reset_handover("SEARCHING")
                self.handover_target_id = message["object_id"]
                self.handover_start_t = sim_t
                self.handover_request = dict(message)
                self.handover_request.pop("relay_mission_id", None)
                print(f"[{self.name}][HANDOVER] Coordination {source_drone} -> {relay_drone}")
            if self.handover_state != "SEARCHING":
                return
            if float(message["t"]) >= float(self.handover_request.get("t", -float("inf"))):
                for key in ("position", "velocity", "zone", "visual_confirmed", "t"):
                    if key in message:
                        self.handover_request[key] = message[key]
            if message.get("crossed") and self._handover_inside(message):
                if self._handover_crossed_t is None:
                    self._handover_crossed_t = sim_t
            return

        # Les messages retardes d'un relais termine ne rouvrent jamais ce relais.
        if hid in self._handover_closed:
            cached = self._handover_ack_cache.get(hid)
            if (sender == relay_drone and status == "CONFIRMED" and cached
                    and cached[1].get("status") == "ACK"
                    and cached[1].get("relay_mission_id") == message.get("relay_mission_id")
                    and cached[1].get("object_id") == message.get("object_id")
                    and cached[1].get("mission_id") == message.get("mission_id")):
                self.communicator.publish_handover(sim_t, cached[1])
            return
        if not self._handover_matches(message):
            return

        if sender == relay_drone and status == "CONFIRMED":
            if self.handover_state not in {"SEARCHING", "CONFIRMED"}:
                return
            relay_id = self.handover_request.get("relay_mission_id")
            if not relay_id or message.get("relay_mission_id") != relay_id:
                return
            record = self.remote_missions.get(relay_id)
            if (not record or record["mission"].get("receiver") != relay_drone
                    or record["status"] not in {"PENDING", "ACCEPTED", "EXECUTING"}
                    or not self._handover_confirmation_valid(message)
                    or not self._handover_inside(message)):
                return
            if self._handover_timeout(sim_t):
                return
            if self._handover_crossed_t is None:
                self._handover_crossed_t = sim_t
            self.handover_request["confirmation"] = {
                "relay_drone": relay_drone,
                "position": list(message["position"]),
                "zone": "interdite",
                "confirmation_source": message["confirmation_source"],
                "visual_confirmed": message["visual_confirmed"],
            }
            if self.handover_state != "CONFIRMED":
                self._handover_last_send = -float("inf")
                print(f"[{self.name}][HANDOVER] Reprise validee par {relay_drone}")
            self.handover_state = "CONFIRMED"

        elif sender == source_drone and status == "ACK":
            if (self.handover_state == "CONFIRMED"
                    and message.get("relay_mission_id") == self.handover_request.get("relay_mission_id")):
                self._handover_acked = True
                self._handover_mark_closed(sim_t)
                self._handover_cache_send(
                    self._handover_message("ACK", relay_drone), sim_t
                )
                print(f"[{self.name}][HANDOVER] Relais termine, {relay_drone} poursuit")

        elif sender == source_drone and status == "CANCELLED":
            if self.handover_state == "SEARCHING":
                self._handover_cancel_receiver(sim_t)
                self._handover_mark_closed(sim_t)
                self._reset_handover()

    def _coordinator_handover_step(self, sim_t):
        if self.handover_state not in {"SEARCHING", "CONFIRMED"} or self._handover_acked:
            return

        if self._handover_timeout(sim_t):
            if self.handover_state == "SEARCHING":
                self._handover_cancel_receiver(sim_t)
            self._handover_mark_closed(sim_t)
            self.handover_state = "FAILED"
            print(f"[{self.name}][HANDOVER] Delai de coordination depasse")
            return

        if self.handover_state == "CONFIRMED":
            relay = self.remote_missions.get(self.handover_request.get("relay_mission_id"))
            if not relay or relay["status"] not in {"PENDING", "ACCEPTED", "EXECUTING"}:
                self._handover_mark_closed(sim_t)
                self.handover_state = "FAILED"
                return
            if not self._peer_available(config.HANDOVER_RECEIVER_DRONE):
                return
            self._handover_send(
                self._handover_message(
                    "CONFIRMED", config.HANDOVER_SOURCE_DRONE,
                    **self.handover_request["confirmation"],
                ),
                sim_t,
            )
            return

        relay_drone = config.HANDOVER_RECEIVER_DRONE
        relay_id = self.handover_request.get("relay_mission_id")
        record = self.remote_missions.get(relay_id)
        if record and record["status"] in {"FAILED", "REJECTED", "BUSY", "CANCELLED", "TIMEOUT", "COMPLETED"}:
            self.handover_request.pop("relay_mission_id", None)
            relay_id = None

        if relay_id is None:
            if not self._peer_available(relay_drone):
                return
            # Le receveur attend dans sa propre zone, puis suit la meme cible.
            relay_pos = self._boundary_position(
                self.handover_request.get("position"), relay_drone
            )
            if relay_pos is None:
                return
            relay_id = self.assign_mission(
                relay_drone, "HANDOVER", sim_t,
                target_id=self.handover_target_id,
                target_position=relay_pos.tolist(),
                timeout=config.MISSION_TIMEOUTS.get("FOLLOW_TARGET", 60.0),
                reason="Relais vers zone interdite coordonne par le maitre",
            )
            if relay_id is None:
                return
            self.handover_request["relay_mission_id"] = relay_id
            self._handover_last_send = -float("inf")

        self._handover_send(
            self._handover_message(
                "SEARCHING", relay_drone,
                position=self.handover_request.get("position"),
                crossed=self._handover_crossed_t is not None,
            ), sim_t,
        )

    def _receiver_handover(self, message, sim_t):
        if message["sender"] != config.HANDOVER_COORDINATOR:
            return
        hid = message["handover_id"]
        status = message.get("status")
        relay_id = message.get("relay_mission_id")
        if not isinstance(relay_id, str) or not relay_id:
            return
        if status == "SEARCHING":
            if hid in self._handover_closed:
                return
            same = (self._handover_matches(message)
                    and self.handover_request.get("relay_mission_id") == relay_id)
            if not same:
                if (self.handover_state in {"SEARCHING", "CONFIRMED"}
                        and not self._handover_acked
                        and not self._handover_timeout(sim_t)):
                    return
                if self.active_mission is not None and self.active_mission.get("command") == "HANDOVER":
                    if (self.get_mission_id() != relay_id
                            or self.active_mission.get("target_id") != message["object_id"]):
                        return
                self._handover_mark_closed(sim_t)
                self._reset_handover("SEARCHING")
                self.handover_request = dict(message)
                self.handover_target_id = message["object_id"]
                self.handover_start_t = sim_t
            if message.get("crossed") and self._handover_crossed_t is None:
                self._handover_crossed_t = sim_t

        elif status == "ACK" and self._handover_matches(message):
            if (self.handover_state == "CONFIRMED"
                    and self.handover_request.get("relay_mission_id") == relay_id):
                self._handover_acked = True
                self._handover_mark_closed(sim_t)
                print(f"[{self.name}][HANDOVER] Relais termine, poursuite de la mission")

        elif status == "CANCELLED":
            if hid in self._handover_closed:
                return
            same = self._handover_matches(message)
            active_match = (self.active_mission is not None
                            and self.get_mission_id() == relay_id
                            and self.active_mission.get("command") == "HANDOVER"
                            and self.active_mission.get("target_id") == message["object_id"])
            if same or active_match:
                self._handover_closed[hid] = sim_t
                self._reset_handover()
                if active_match:
                    self.finish_mission("CANCELLED", sim_t, "Relais annule par le maitre")
            # Le CANCELLED peut preceder la livraison du message de mission.
            self._cancelled_relay_missions[relay_id] = sim_t

    def _receiver_handover_step(self, local_objects, sim_t):
        if self.handover_state not in {"SEARCHING", "CONFIRMED"} or self._handover_acked:
            return
        matches = (
            self.active_mission is not None
            and self.active_mission.get("command") == "HANDOVER"
            and self.get_mission_id() == self.handover_request.get("relay_mission_id")
            and self.active_mission.get("target_id") == self.handover_target_id
        )
        if self._handover_timeout(sim_t):
            self._handover_mark_closed(sim_t)
            if self.handover_state == "SEARCHING" and matches:
                self.handover_state = "FAILED"
                self.finish_mission("FAILED", sim_t, "Relais non confirme")
            else:
                self.handover_state = "FAILED"
            return

        tracking = (
            matches and self.active_mission.get("status") == "EXECUTING"
            and self.state == "FOLLOWING" and self._is_safe_target(self.target_position)
            and self.local_safety_state != "EMERGENCY"
        )
        obj, stamp, source = self._handover_local_evidence(local_objects, sim_t)
        if obj is not None and self._handover_crossed_t is None:
            self._handover_crossed_t = sim_t
        if not tracking:
            self._handover_clear_evidence()
            return
        if not self._handover_update_evidence(stamp, source):
            return

        payload = self._handover_message(
            "CONFIRMED", config.HANDOVER_COORDINATOR,
            position=list(obj["position"]), zone="interdite",
            visual_confirmed=source == "VISUAL",
            confirmation_source=source,
        )
        if self._handover_send(payload, sim_t):
            if self.handover_state != "CONFIRMED":
                print(f"[{self.name}][HANDOVER] Cible confirmee ({source})")
            self.handover_state = "CONFIRMED"

    def _source_handover(self, message, sim_t):
        if (message["sender"] != config.HANDOVER_COORDINATOR
                or message.get("status") != "CONFIRMED"
                or message.get("relay_drone") != config.HANDOVER_RECEIVER_DRONE
                or not self._handover_confirmation_valid(message)
                or not self._handover_inside(message)):
            return
        hid = message["handover_id"]
        cached = self._handover_ack_cache.get(hid)
        if cached:
            if (cached[1].get("object_id") == message["object_id"]
                    and cached[1].get("mission_id") == message.get("mission_id")
                    and cached[1].get("relay_mission_id") == message.get("relay_mission_id")):
                self.communicator.publish_handover(sim_t, cached[1])
            return
        if (self.active_mission is None or self.handover_state != "REQUESTED"
                or self._handover_timeout(sim_t)
                or not self._handover_matches(message)
                or message.get("mission_id") != self.get_mission_id()
                or not isinstance(message.get("relay_mission_id"), str)
                or not message["relay_mission_id"]):
            return
        self.handover_request["relay_mission_id"] = message["relay_mission_id"]
        self.handover_state = "CONFIRMED"
        self._handover_mark_closed(sim_t)
        self._handover_cache_send(
            self._handover_message("ACK", config.HANDOVER_COORDINATOR,
                                   confirmation_source=message["confirmation_source"]),
            sim_t,
        )
        self.finish_mission("COMPLETED", sim_t,
                            f"Relais confirme par {config.HANDOVER_RECEIVER_DRONE}")

    def process_handover(self, local_objects, sim_t):
        messages = self.communicator.pop_handover()
        if not config.ENABLE_HANDOVER:
            return

        ttl = 2.0 * (float(config.HANDOVER_TIMEOUT_S)
                     + float(config.HANDOVER_PREPARATION_TIME_S))
        self._handover_closed = {
            hid: t for hid, t in self._handover_closed.items() if 0 <= sim_t - t <= ttl
        }
        self._cancelled_relay_missions = {
            mid: t for mid, t in self._cancelled_relay_missions.items()
            if 0 <= sim_t - t <= max(ttl, config.MISSION_TIMEOUTS.get("FOLLOW_TARGET", 60.0))
        }
        self._handover_ack_cache = {
            hid: (t, p, last, n)
            for hid, (t, p, last, n) in self._handover_ack_cache.items()
            if 0 <= sim_t - t <= ttl
        }
        for hid, (t, payload, last_send, attempts) in list(self._handover_ack_cache.items()):
            if attempts < 3 and sim_t - last_send >= 0.5:
                self.communicator.publish_handover(sim_t, payload)
                self._handover_ack_cache[hid] = (t, payload, sim_t, attempts + 1)

        for message in messages:
            if not isinstance(message, dict):
                continue
            if (message.get("receiver") != self.name
                    or not isinstance(message.get("sender"), str)
                    or not isinstance(message.get("handover_id"), str)
                    or not message["handover_id"]
                    or not isinstance(message.get("object_id"), str)
                    or not message["object_id"]
                    or not isinstance(message.get("mission_id"), str)):
                continue
            try:
                age = sim_t - float(message["t"])
            except (KeyError, TypeError, ValueError):
                continue
            if not math.isfinite(age) or not -0.5 <= age <= config.HANDOVER_TIMEOUT_S:
                continue
            if self.is_master:
                self._coordinator_handover(message, sim_t)
            elif self.is_relay_receiver:
                self._receiver_handover(message, sim_t)
            elif self.is_relay_source:
                self._source_handover(message, sim_t)

        if self.is_master:
            self._coordinator_handover_step(sim_t)
        elif self.is_relay_receiver:
            self._receiver_handover_step(local_objects, sim_t)
        elif self.is_relay_source and self.handover_state == "REQUESTED":
            if self._handover_timeout(sim_t):
                crossed = self._handover_crossed_t is not None or self.state == "WAITING_HANDOVER"
                self._cancel_pending_handover(sim_t)
                self.handover_state = "FAILED"
                if crossed and self.active_mission is not None:
                    self.finish_mission("FAILED", sim_t, "Transfert non confirme")
            elif self.active_mission is not None and self.handover_request.get("mission_id") == self.get_mission_id():
                self._handover_send(self.handover_request, sim_t)

    def _cancel_pending_handover(self, sim_t):
        if (self.is_relay_source and self.handover_request
                and self.handover_state in {"REQUESTED", "FAILED"}):
            payload = dict(self.handover_request, status="CANCELLED")
            self.communicator.publish_handover(sim_t, payload)
        self._handover_mark_closed(sim_t)
        self._reset_handover()

    # ========================================================
    # EXECUTION D'UNE MISSION D'OBSERVATION
    # ========================================================

    def _execute_observation(
        self,
        drone_position,
        local_objects,
        sim_t
    ):

        mission = self.active_mission

        command = mission["command"]

        states = {
            "VERIFY_ZONE": "VERIFYING",
            "MONITOR_ACCESS": "MONITORING",
            "INTERCEPT": "INTERCEPTING",
            "CROSS_CHECK": "CROSS_CHECKING",
            "COVER_ZONE": "COVERING",
            "ANTICIPATE_TARGET": "ANTICIPATING",
            "REQUEST_ASSISTANCE": "ASSISTING",
        }

        self.state = states[command]

        target = self._clamp_target(
            mission.get("target_position")
        )

        if not self._is_safe_target(target):

            self.finish_mission(
                "FAILED",
                sim_t,
                "Point d'observation inaccessible"
            )

            return

        self.target_position = target

        drone_pos = np.asarray(
            drone_position,
            dtype=float
        )

        distance = np.linalg.norm(
            target[:2] - drone_pos[:2]
        )

        if distance > config.MISSION_REACH_RADIUS_M:

            self.verification_start_t = None

            return

        if self.verification_start_t is None:

            self.verification_start_t = sim_t

        observation_time = (
            sim_t - self.verification_start_t
        )

        if (
            observation_time
            >= config.MISSION_VERIFY_DURATION_S
        ):

            observed_objects = [
                obj["object_id"]

                for obj in local_objects

                if obj.get("visible", False)
                and obj.get("observer") == self.name
                and (
                    obj.get("visual_confirmed", False)
                    or not config.REQUIRE_VISUAL_CONFIRMATION
                )
            ]

            target_id = mission.get("target_id")

            target_confirmed = (
                target_id in observed_objects
                if target_id is not None
                else None
            )

            self.finish_mission(
                "COMPLETED",
                sim_t,
                "Observation terminee",
                result_data={
                    "observed_objects": observed_objects,
                    "target_confirmed": target_confirmed,
                    "observation_position": (
                        target.tolist()
                    ),
                }
            )

    # ========================================================
    # AUTONOMIE EN CAS DE PERTE DE COMMUNICATION
    # ========================================================

    def _peer_available(self, peer):
        connection = self.communicator.get_peer_connection_state(peer)
        if connection not in {"CONNECTED", "DEGRADED"}:
            return False
        if getattr(config, "ENABLE_HEALTH_MONITORING", False):
            health = self.communicator.get_peer_health().get(peer, {})
            if not health or health.get("stale", False):
                return False
            if not health.get("available", health.get("health_state") == "NORMAL"):
                return False
            if health.get("return_required") or health.get("immobilized"):
                return False
        return True

    def check_communication(self, sim_t):
        if not self.is_slave:
            return
        if not getattr(config, "ENABLE_COMMUNICATION_FALLBACK", False):
            self.autonomy_active = False
            return

        if self._peer_available(config.MASTER_DRONE):
            self.communication_lost_since = None
            if self.autonomy_active:
                self.autonomy_active = False
                if self.active_mission and self.active_mission.get("origin") == "LOCAL_AUTONOMY":
                    self.finish_mission("CANCELLED", sim_t, "Maitre de nouveau disponible")
                print(f"[{self.name}][AUTONOMY] Retour sous coordination du maitre")
            if self.state == "AUTONOMOUS":
                self.state = "PATROL"
            return

        if self.communication_lost_since is None:
            self.communication_lost_since = sim_t
        elapsed = sim_t - self.communication_lost_since
        if elapsed < float(getattr(config, "AUTONOMOUS_MISSION_TIMEOUT_S", 3.0)):
            return
        if self.active_mission and self.active_mission.get("origin") != "LOCAL_AUTONOMY":
            self.finish_mission("CANCELLED", sim_t, "Maitre indisponible")
        if not self.autonomy_active:
            self.autonomy_active = True
            print(f"[{self.name}][AUTONOMY] Surveillance locale")
        if self.active_mission is None:
            self.state = "AUTONOMOUS"

    def assign_local_mission(self, sim_t, target_id, target_position,
                             command="VERIFY_ZONE", priority=2, reason="Autonomie locale"):
        """Attribution interne uniquement, jamais via le broker MQTT."""
        if (not self.enabled or not self.is_slave
                or not self.autonomy_active
                or not getattr(config, "ENABLE_LOCAL_AUTONOMY", False)
                or self.local_safety_state == "EMERGENCY"
                or self.active_mission is not None
                or command != "VERIFY_ZONE"):
            return None
        if self.select_zone_drone(target_position) != self.name:
            return None
        point = self._clamp_target(target_position)
        if not self._is_safe_target(point):
            return None
        distance = np.linalg.norm(np.asarray(target_position, dtype=float)[:2] - point[:2])
        if distance > float(getattr(config, "OBJECT_DETECTION_RANGE_M", 12.0)):
            return None
        key = str(target_id)
        cooldown = float(getattr(config, "FAULT_REASSIGN_COOLDOWN_S", 2.0))
        if sim_t - self.autonomy_attempts.get(key, -float("inf")) < cooldown:
            return None
        mission = self.create_mission(
            command=command, receiver=self.name, sim_t=sim_t,
            target_id=target_id, target_position=point.tolist(),
            priority=priority, reason=reason
        )
        if mission is None:
            return None
        if self.accept_mission(mission, sim_t, local_autonomy=True):
            self.autonomy_attempts[key] = sim_t
            return mission["mission_id"]
        return None

    def _manage_local_autonomy(self, local_objects, sim_t):
        if (not self.autonomy_active
                or not getattr(config, "ENABLE_LOCAL_AUTONOMY", False)
                or self.active_mission is not None):
            return
        interval = float(getattr(config, "MISSION_REASSESS_INTERVAL_S", 1.0))
        if sim_t - self.last_autonomy_check_t < interval:
            return
        self.last_autonomy_check_t = sim_t

        # Le meme analyseur de risques que celui du SwarmManager, mais
        # exclusivement sur les observations locales de l'esclave.
        if self.autonomy_risk_manager is None:
            from risk_manager import RiskManager
            self.autonomy_risk_manager = RiskManager(self.name)
        risks = self.autonomy_risk_manager.evaluate_objects(list(local_objects), sim_t)
        risks = sorted(risks, key=lambda r: r.get("risk_value", 0), reverse=True)
        for risk in risks:
            if risk.get("risk_level") not in {"RISK", "INTRUSION"}:
                continue
            if not risk.get("object_id"):
                continue
            mid = self.assign_local_mission(
                sim_t, risk["object_id"], risk.get("position"),
                priority=3 if risk.get("risk_level") == "INTRUSION" else 2
            )
            if mid is not None:
                break

    def _flush_autonomy_results(self, sim_t):
        if not self._peer_available(config.MASTER_DRONE):
            return
        for mid, result in list(self.pending_autonomy_results.items()):
            if self.communicator.publish_mission_result(sim_t, result):
                self.pending_autonomy_results.pop(mid, None)

    # ========================================================
    # FIN D'UNE MISSION
    # ========================================================

    def finish_mission(
        self,
        status,
        sim_t,
        reason="",
        result_data=None
    ):

        if self.active_mission is None:
            return

        mission = dict(
            self.active_mission
        )

        mission["status"] = status
        mission["finished_t"] = sim_t
        mission["result_reason"] = reason

        self.mission_history[
            mission["mission_id"]
        ] = mission

        result = {
            "mission_id": mission["mission_id"],
            "command": mission["command"],

            "target_id": mission.get("target_id"),

            "status": status,
            "reason": reason,
            "origin": mission.get("origin", "MASTER"),

            "duration_s": (
                sim_t - mission["started_t"]
            ),

            "result": (
                result_data
                if result_data is not None
                else {}
            ),
        }

        delivered = self.communicator.publish_mission_result(sim_t, result)
        if mission.get("origin") == "LOCAL_AUTONOMY" and not delivered:
            self.pending_autonomy_results[mission["mission_id"]] = result
            # Memoire bornee en attendant la reconnexion.
            while len(self.pending_autonomy_results) > 100:
                self.pending_autonomy_results.pop(next(iter(self.pending_autonomy_results)))

        print(
            f"[{self.name}][MISSION] "
            f"{mission['command']} : {status} | "
            f"{reason}"
        )

        if self.is_relay_source and self.handover_state == "REQUESTED":
            self._cancel_pending_handover(sim_t)
        elif (self.is_relay_receiver
              and mission.get("command") == "HANDOVER"
              and self.handover_state in {"SEARCHING", "CONFIRMED"}
              and not self._handover_acked):
            self._handover_clear_evidence()
            # La mission de reprise n'est plus active : ne pas valider le relais.
            self._handover_mark_closed(sim_t)
            self.handover_state = "FAILED"

        self.active_mission = None
        self.target_position = None
        self.target_last_seen = None

        self.verification_start_t = None

        self.state = "RETURN_TO_PATROL"

    # ========================================================
    # ANNULATION
    # ========================================================

    def cancel_mission(
        self,
        sim_t,
        reason="Mission annulee"
    ):

        if self.active_mission is not None:

            self.finish_mission(
                "CANCELLED",
                sim_t,
                reason
            )

        self.state = "COORDINATING" if self.is_master else "PATROL"

        self.target_position = None

        self._cancel_pending_handover(sim_t)

    # ========================================================
    # BOUCLE PRINCIPALE
    # ========================================================

    def update(
        self,
        drone_position,
        local_objects,
        remote_objects,
        sim_t,
        safety_state="NORMAL"
    ):

        if not self.enabled:
            return self.get_navigation_command()

        self.local_safety_state = safety_state
        self._expire_suspended(sim_t)
        self.process_incoming_commands(sim_t)

        self.process_remote_status(sim_t)

        self.update_remote_missions(sim_t)

        self.check_communication(sim_t)
        if self.is_slave and self.pending_autonomy_results:
            self._flush_autonomy_results(sim_t)

        # La securite reste prioritaire

        if safety_state == "EMERGENCY":

            if self.active_mission is not None:

                self.finish_mission(
                    "CANCELLED",
                    sim_t,
                    "Priorite a la securite"
                )

            for mid, old in list(self.suspended_missions.items()):
                old["status"] = "CANCELLED"
                self.mission_history[mid] = old
                self._publish_status(old, "CANCELLED", sim_t, "Priorite a la securite")
            self.suspended_missions.clear()
            self.state = "EMERGENCY"

            return self.get_navigation_command()

        if self.is_master:
            self.state = "COORDINATING"
            self.process_handover([], sim_t)
            return self.get_navigation_command()

        if self.state == "EMERGENCY":

            self.state = "PATROL"

        if self.active_mission is None:
            self._manage_local_autonomy(local_objects, sim_t)

        if self.active_mission is None:
            self.process_handover(local_objects, sim_t)
            if self.state == "RETURN_TO_PATROL":

                if config.AUTO_RESUME_PATROL:

                    self.state = "PATROL"

            return self.get_navigation_command()

        mission = self.active_mission

        elapsed = (
            sim_t - mission["started_t"]
        )

        if elapsed > mission["timeout"]:

            self.finish_mission(
                "TIMEOUT",
                sim_t,
                "Duree maximale depassee"
            )
            self.process_handover(local_objects, sim_t)

            return self.get_navigation_command()

        if mission["status"] == "ACCEPTED":

            mission["status"] = "EXECUTING"

            self._publish_status(
                mission,
                "EXECUTING",
                sim_t
            )

        command = mission["command"]

        # Combinaison des observations locales et distantes

        objects = (
            list(local_objects)
            + list(remote_objects)
        )

        if command in {"FOLLOW_TARGET", "HANDOVER"}:

            self._execute_follow(
                drone_position,
                objects,
                sim_t
            )

        elif command in {
            "VERIFY_ZONE",
            "MONITOR_ACCESS",
            "INTERCEPT", "CROSS_CHECK", "COVER_ZONE",
            "ANTICIPATE_TARGET", "REQUEST_ASSISTANCE"
        }:

            self._execute_observation(
                drone_position,
                local_objects,
                sim_t
            )

        elif command == "PATROL":

            self.finish_mission(
                "COMPLETED",
                sim_t,
                "Reprise de la patrouille"
            )

        # Evaluer le transfert apres execution de la mission du pas courant.
        self.process_handover(local_objects, sim_t)

        # Publication periodique de l'etat

        if self.active_mission is not None:

            self._publish_status(
                self.active_mission,
                "EXECUTING",
                sim_t,
                force=False
            )

        return self.get_navigation_command()

    # ========================================================
    # COMMANDE TRANSMISE AU MODULE NAVIGATION
    # ========================================================

    def get_navigation_command(self):

        mission = self.active_mission

        if self.state == "EMERGENCY":

            mode = "EMERGENCY"

        elif self.is_master:
            mode = "PATROL"  # Navigation traduit cette consigne en maintien de station.

        elif mission is None:

            mode = (
                "HOLD"
                if self.state == "RETURN_TO_PATROL"
                and not config.AUTO_RESUME_PATROL
                else "PATROL"
            )

        elif self.target_position is None:

            mode = "HOLD"

        else:

            mode = {"HANDOVER": "FOLLOW_TARGET", "CROSS_CHECK": "VERIFY_ZONE",
                    "COVER_ZONE": "MONITOR_ACCESS", "ANTICIPATE_TARGET": "MONITOR_ACCESS",
                    "REQUEST_ASSISTANCE": "VERIFY_ZONE"}.get(mission["command"], mission["command"])

        return {
            "mode": mode,

            "state": self.state,

            "mission_id": (
                mission["mission_id"]
                if mission is not None
                else None
            ),

            "target_id": (
                mission.get("target_id")
                if mission is not None
                else None
            ),

            "target_position": (
                self.target_position.tolist()
                if self.target_position is not None
                else None
            ),

            "speed": (
                config.MISSION_MOVE_SPEED
                if mission is not None
                else config.MOVE_SPEED
            ),

            "handover_state": self.handover_state,
            "autonomy_active": self.autonomy_active,
            "mission_origin": mission.get("origin", "MASTER") if mission else None,
        }

    # ========================================================
    # INFORMATIONS SUR LA MISSION ACTIVE
    # ========================================================

    def _suspend_active(self, sim_t):
        if (not config.ENABLE_MISSION_SUSPENSION or self.active_mission is None
                or len(self.suspended_missions) >= config.MAX_SUSPENDED_MISSIONS):
            return False
        mission = dict(self.active_mission)
        mission["remaining_timeout"] = max(0.0, mission["timeout"] - (sim_t - mission["started_t"]))
        mission.update(status="SUSPENDED", suspended_t=sim_t)
        self.suspended_missions[mission["mission_id"]] = mission
        if self.is_relay_source and self.handover_state == "REQUESTED":
            self._cancel_pending_handover(sim_t)
        self.active_mission = None
        self.target_position = None
        self.state = "PATROL"
        self._publish_status(mission, "SUSPENDED", sim_t)
        return True

    def _resume_suspended(self, mission_id, sim_t):
        if self.active_mission is not None or mission_id not in self.suspended_missions:
            return False
        mission = self.suspended_missions[mission_id]
        if mission["remaining_timeout"] <= 0 or sim_t - mission["suspended_t"] > config.SUSPENDED_MISSION_TIMEOUT_S:
            return False
        mission = self.suspended_missions.pop(mission_id)
        mission["timeout"] = mission.pop("remaining_timeout")
        mission["created_t"] = sim_t
        return self.accept_mission(mission, sim_t, local_autonomy=mission.get("origin") == "LOCAL_AUTONOMY")

    def _expire_suspended(self, sim_t):
        for mid, mission in list(self.suspended_missions.items()):
            if sim_t - mission["suspended_t"] > config.SUSPENDED_MISSION_TIMEOUT_S:
                self.suspended_missions.pop(mid)
                mission["status"] = "TIMEOUT"
                self.mission_history[mid] = mission
                self._publish_status(mission, "TIMEOUT", sim_t)

    def get_suspended_missions(self):
        return {mid: dict(m) for mid, m in self.suspended_missions.items()}

    def get_active_mission(self):

        if self.active_mission is None:
            return None

        return dict(self.active_mission)

    def get_state(self):

        return self.state

    def get_mission_id(self):

        if self.active_mission is None:
            return None

        return self.active_mission["mission_id"]

    def get_remote_missions(self):

        return {
            mission_id: dict(record)

            for mission_id, record
            in self.remote_missions.items()
        }

    def get_mission_history(self):

        return [
            dict(mission)

            for mission
            in self.mission_history.values()
        ]
