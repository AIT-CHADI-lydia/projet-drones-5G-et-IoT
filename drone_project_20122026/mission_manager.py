# mission_manager.py
# Gestion des missions et autonomie maitre-esclave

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

        self.state = "PATROL"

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

        self.handover_state = "IDLE"
        self.handover_start_t = None
        self.handover_target_id = None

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

        if receiver not in config.DRONE_NAMES:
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

        if self.name != config.MASTER_DRONE:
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

        # Le maitre peut egalement s'attribuer une mission

        if receiver == self.name:

            accepted = self.accept_mission(
                mission,
                sim_t
            )

            if accepted:

                self.last_assignment_t = sim_t
                self.assignment_times[receiver] = sim_t

                return mission_id

            return None

        # Mission distante destinee a l'esclave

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

        if mission.get("receiver") != self.name:

            return False, "Destinataire incorrect"

        if local_autonomy:
            if not (
                self.name == config.SLAVE_DRONE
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
                if not math.isfinite(age) or age > float(mission["timeout"]):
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

        if not (self.handover_state == "SEARCHING" and
                self.handover_target_id == mission.get("target_id")):
            self.handover_state = "IDLE"
            self.handover_start_t = None
            self.handover_target_id = None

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

    def _compute_follow_position(
        self,
        drone_position,
        obj
    ):

        object_pos = np.asarray(
            obj["position"],
            dtype=float
        )

        drone_pos = np.asarray(
            drone_position,
            dtype=float
        )

        direction = (
            drone_pos[:2] - object_pos[:2]
        )

        distance = np.linalg.norm(direction)

        if distance < 1e-6:

            direction = np.array(
                [1.0, 0.0]
            )

        else:

            direction /= distance

        target_xy = (
            object_pos[:2]
            + direction * config.FOLLOW_DISTANCE_M
        )

        target = self._clamp_target(
            target_xy
        )

        if not self._is_safe_target(target):

            return None

        actual_distance = np.linalg.norm(
            target[:2] - object_pos[:2]
        )

        if (
            actual_distance
            < config.FOLLOW_MIN_DISTANCE_M
        ):

            return None

        if (
            actual_distance
            > config.FOLLOW_MAX_DISTANCE_M
        ):

            return None

        return target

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

        if obj is None:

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

        object_zone = obj.get("zone")

        # L'esclave ne doit pas suivre le camion
        # physiquement dans la zone interdite

        if (
            self.name == config.SLAVE_DRONE
            and object_zone == "interdite"
        ):

            if config.ENABLE_HANDOVER:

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
            self.name == config.SLAVE_DRONE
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
    # PREPARATION DU TRANSFERT
    # ========================================================

    def _prepare_handover(self, obj, sim_t):

        if self.handover_state in {
            "REQUESTED",
            "CONFIRMED"
        }:

            return

        self.handover_target_id = obj["object_id"]
        self.handover_start_t = sim_t

        payload = {
            "handover_id": (
                self.active_mission["mission_id"]
            ),

            "receiver": config.MASTER_DRONE,

            "object_id": obj["object_id"],

            "position": obj["position"],
            "velocity": obj["velocity"],

            "zone": obj["zone"],

            "status": "REQUESTED",

            "visual_confirmed": obj.get(
                "visual_confirmed", False
            ),
        }

        success = self.communicator.publish_handover(
            sim_t,
            payload
        )

        if success:

            self.handover_state = "REQUESTED"

            print(
                f"[{self.name}][HANDOVER] "
                f"Demande pour {obj['object_id']}"
            )

    # ========================================================
    # TRAITEMENT DU TRANSFERT
    # ========================================================

    def process_handover(
        self,
        local_objects,
        sim_t
    ):

        messages = self.communicator.pop_handover()

        for message in messages:

            status = message.get("status")
            object_id = message.get("object_id")
            sender = message.get("sender")

            # Le maitre recoit une demande de transfert

            if (
                self.name == config.MASTER_DRONE
                and sender == config.SLAVE_DRONE
                and status == "REQUESTED"
            ):

                self.handover_state = "SEARCHING"
                self.handover_target_id = object_id
                self.handover_start_t = sim_t

                self.handover_request = message

            # L'esclave recoit la confirmation du maitre

            elif (
                self.name == config.SLAVE_DRONE
                and sender == config.MASTER_DRONE
                and status == "CONFIRMED"
                and self.active_mission is not None
                and self.handover_state == "REQUESTED"
                and object_id == self.handover_target_id
                and message.get("handover_id")
                == self.active_mission["mission_id"]
            ):

                self.handover_state = "CONFIRMED"

                self.finish_mission(
                    "COMPLETED",
                    sim_t,
                    "Relais confirme par le maitre"
                )

        # Confirmation du relais par le maitre

        if (
            self.name == config.MASTER_DRONE
            and self.handover_state == "SEARCHING"
        ):

            obj = self._find_target(
                self.handover_target_id,
                local_objects,
                sim_t
            )

            confirmed = False

            if obj is not None:

                confirmed = (
                    obj.get("observer") == self.name
                    and obj.get("zone") == "interdite"
                    and (
                        obj.get("visual_confirmed", False)
                        or not config.REQUIRE_VISUAL_CONFIRMATION
                    )
                )

            # La confirmation necessite egalement
            # une mission locale de suivi active

            tracking = (
                self.active_mission is not None
                and self.active_mission.get("command")
                in {"FOLLOW_TARGET", "HANDOVER"}
                and self.active_mission.get("target_id")
                == self.handover_target_id
            )

            if confirmed and tracking:

                success = self.communicator.publish_handover(
                    sim_t,
                    {
                        "handover_id": (
                            self.handover_request.get(
                                "handover_id"
                            )
                        ),

                        "receiver": config.SLAVE_DRONE,

                        "object_id": self.handover_target_id,

                        "status": "CONFIRMED",

                        "visual_confirmed": obj.get(
                            "visual_confirmed", False
                        ),
                    }
                )

                if success:

                    self.handover_state = "CONFIRMED"

        # Verification du timeout du transfert

        if self.handover_state in {
            "REQUESTED",
            "SEARCHING"
        }:

            if self.handover_start_t is not None:

                elapsed = (
                    sim_t - self.handover_start_t
                )

                if elapsed > config.HANDOVER_TIMEOUT_S:

                    self.handover_state = "FAILED"

                    if (
                        self.name == config.SLAVE_DRONE
                        and self.state == "WAITING_HANDOVER"
                    ):

                        self.finish_mission(
                            "FAILED",
                            sim_t,
                            "Transfert non confirme"
                        )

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
        if self.name != config.SLAVE_DRONE:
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
        if (not self.enabled or self.name != config.SLAVE_DRONE
                or not self.autonomy_active
                or not getattr(config, "ENABLE_LOCAL_AUTONOMY", False)
                or self.local_safety_state == "EMERGENCY"
                or self.active_mission is not None
                or command != "VERIFY_ZONE"):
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

        self.state = "PATROL"

        self.target_position = None

        self.handover_state = "IDLE"
        self.handover_start_t = None
        self.handover_target_id = None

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
        if self.name == config.SLAVE_DRONE and self.pending_autonomy_results:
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

        if self.state == "EMERGENCY":

            self.state = "PATROL"

        self.process_handover(
            local_objects,
            sim_t
        )

        if self.active_mission is None:
            self._manage_local_autonomy(local_objects, sim_t)

        if self.active_mission is None:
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
