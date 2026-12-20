
# swarm_manager.py
# Coordination collective et decisions maitre-esclave

import time
import uuid
import numpy as np

import config

from mission_manager import MissionManager
from risk_manager import RiskManager


class SwarmManager:

    def __init__(
        self,
        drone_name,
        navigator,
        collision_avoidance,
        communicator
    ):

        self.name = drone_name

        self.navigator = navigator
        self.collision_avoidance = collision_avoidance
        self.communicator = communicator

        self.role = config.DRONE_ROLES.get(
            drone_name, "UNKNOWN"
        )

        self.zone = config.DRONE_ZONES.get(
            drone_name, "unknown"
        )

        self.mission_manager = MissionManager(
            drone_name,
            communicator
        )

        self.risk_manager = RiskManager(
            drone_name
        )

        self.local_objects = []
        self.remote_objects = []

        self.local_risks = []
        self.global_risks = []

        self.latest_alert = None

        self.last_alert_print_t = {}
        self.last_published_alerts = {}

        self.pending_iot_alerts = {}
        self.recent_iot_alerts = {}
        self.local_health = {}
        self.health_navigation_command = None
        self.coverage_status = {}
        self.uncovered_targets = {}
        self.last_fault_log = {}
        self.autonomy_active = False
        self.local_autonomy_request = None
        self._sim_t = 0.0

        self.last_decision_t = -float("inf")
        self.risk_clear_since = {}
        self.current_position = None
        self.decision_log = []
        self.cross_checked = {}

        self.navigation_command = {
            "mode": "PATROL",
            "state": "PATROL",
            "target_position": None,
        }

        self.last_nominal_vel = np.zeros(
            3, dtype=float
        )

        self.last_repulsion_vel = np.zeros(
            3, dtype=float
        )

    # ========================================================
    # VALIDATION DES POSITIONS
    # ========================================================

    @staticmethod
    def _parse_position(position):

        if position is None:
            return None

        try:

            if isinstance(position, dict):

                position = [
                    position["x"],
                    position["y"],
                    position.get("z", config.TARGET_Z)
                ]

            pos = np.asarray(
                position,
                dtype=float
            )

            if pos.shape == (2,):

                pos = np.array([
                    pos[0],
                    pos[1],
                    config.TARGET_Z
                ])

            if pos.shape != (3,):
                return None

            if not np.all(np.isfinite(pos)):
                return None

            return pos

        except (
            KeyError,
            TypeError,
            ValueError
        ):

            return None

    # ========================================================
    # FUSION DES OBSERVATIONS LOCALES ET DISTANTES
    # ========================================================

    def _merge_objects(
        self,
        local_objects,
        remote_objects,
        sim_t
    ):

        merged = {}

        for obj in local_objects + remote_objects:

            object_id = obj.get("object_id")

            if not object_id:
                continue

            if not obj.get("visible", True):
                continue

            try:

                last_seen = float(
                    obj.get("last_seen", sim_t)
                )

            except (TypeError, ValueError):
                continue

            age = sim_t - last_seen

            if not (
                0 <= age
                <= config.OBJECT_TRACK_TIMEOUT_S
            ):
                continue

            if self._parse_position(
                obj.get("position")
            ) is None:
                continue

            previous = merged.get(object_id)

            if previous is None:

                merged[object_id] = dict(obj)

                continue

            previous_t = previous.get(
                "last_seen", 0.0
            )

            # Priorite a l'observation la plus recente

            if last_seen > previous_t:

                merged[object_id] = dict(obj)

            elif last_seen == previous_t:

                # A temps egal, priorite a la confirmation
                # visuelle puis a l'observation locale

                current_score = (
                    bool(obj.get("visual_confirmed")),
                    obj.get("observer") == self.name
                )

                previous_score = (
                    bool(previous.get("visual_confirmed")),
                    previous.get("observer") == self.name
                )

                if current_score > previous_score:

                    merged[object_id] = dict(obj)

        return list(merged.values())

    # ========================================================
    # FUSION DES RISQUES LOCAUX ET DISTANTS
    # ========================================================

    def _merge_risks(self, risks, sim_t):

        merged = {}

        for risk in risks:

            object_id = risk.get("object_id")

            if not object_id:
                continue

            last_seen = risk.get(
                "last_seen", sim_t
            )

            age = sim_t - last_seen

            if not (
                0 <= age
                <= config.OBJECT_TRACK_TIMEOUT_S
            ):
                continue

            previous = merged.get(object_id)

            if previous is None:

                merged[object_id] = dict(risk)

                continue

            if last_seen > previous.get(
                "last_seen", 0.0
            ):

                merged[object_id] = dict(risk)

            elif last_seen == previous.get(
                "last_seen", 0.0
            ):

                if risk.get(
                    "risk_value", 0
                ) > previous.get(
                    "risk_value", 0
                ):

                    merged[object_id] = dict(risk)

        return sorted(
            merged.values(),

            key=lambda risk: (
                -risk.get("risk_value", 0),
                risk.get(
                    "distance_to_boundary",
                    float("inf")
                )
            )
        )

    # ========================================================
    # MISE A JOUR DES OBSERVATIONS ET DES RISQUES
    # ========================================================

    def get_recent_iot_alerts(self, sim_t):
        ttl = float(getattr(config, "FUSION_MAX_OBSERVATION_AGE_S", 3.0))
        self.recent_iot_alerts = {
            k: v for k, v in self.recent_iot_alerts.items()
            if 0.0 <= sim_t - v["received_t"] <= ttl
        }
        return [dict(v) for v in self.recent_iot_alerts.values()]

    @staticmethod
    def _attach_fusion(risks, objects, sim_t):
        if not getattr(config, "ENABLE_MULTISENSOR_FUSION", False):
            return
        by_id = {o.get("object_id"): o for o in objects}
        ttl = float(getattr(config, "FUSION_MAX_OBSERVATION_AGE_S", 3.0))
        for risk in risks:
            obj = by_id.get(risk.get("object_id"), {})
            try:
                age = sim_t - float(obj.get("fusion_t", -float("inf")))
            except (TypeError, ValueError):
                continue
            if not 0 <= age <= ttl:
                continue
            for key in ("fusion_confidence", "fusion_sources",
                        "fusion_observers", "fusion_corroborated",
                        "iot_context_ids", "fusion_t"):
                if key in obj:
                    risk[key] = obj[key]

    def update_observations(
        self,
        local_objects,
        sim_t
    ):

        self.local_objects = list(
            local_objects
        )

        self.remote_objects = (
            self.communicator.get_peer_objects(
                sim_t
            )
        )

        # Analyse locale par chaque drone

        self.local_risks = (
            self.risk_manager.evaluate_objects(
                self.local_objects,
                sim_t
            )
        )

        self._attach_fusion(self.local_risks, self.local_objects, sim_t)

        # Publication reguliere, meme sans anomalie

        self.communicator.publish_objects(
            sim_t,
            self.local_objects,
            self.local_risks
        )

        # Recuperation des analyses de l'autre drone

        remote_risks = (
            self.communicator.get_peer_risks(
                sim_t
            )
        )

        self.global_risks = self._merge_risks(
            self.local_risks + remote_risks,
            sim_t
        )

        self._attach_fusion(
            self.global_risks, self.get_global_objects(sim_t), sim_t
        )

        # Generation des alertes locales

        self._publish_risk_alerts(sim_t)

        return self.global_risks

    # ========================================================
    # GENERATION DES ALERTES DE RISQUE
    # ========================================================

    def _publish_risk_alerts(self, sim_t):

        for risk in self.local_risks:

            level = risk.get("risk_level")

            if level not in {
                "RISK",
                "INTRUSION"
            }:
                continue

            object_id = risk["object_id"]

            signature = (
                object_id,
                level
            )

            last_t = self.last_published_alerts.get(
                signature,
                -float("inf")
            )

            if (
                sim_t - last_t
                < config.MQTT_ALERT_DEDUP_S
            ):
                continue

            position = self._parse_position(
                risk.get("position")
            )

            if position is None:
                continue

            payload = {
                "id_alerte": (
                    f"{self.name}-"
                    f"{uuid.uuid4().hex[:12]}"
                ),

                "source": self.name,
                "role": self.role,

                "t": float(sim_t),
                "timestamp": time.time(),

                "object_id": object_id,

                "zone": risk.get("zone"),

                "risk_level": level,
                "risk_value": risk.get("risk_value"),

                "position_source": "object",

                "localization_method": risk.get(
                    "position_source", "UNKNOWN"
                ),

                "pos": position.tolist(),

                "position_voiture": {
                    "x": float(position[0]),
                    "y": float(position[1]),
                    "z": float(position[2]),
                },

                "visual_confirmed": risk.get(
                    "visual_confirmed", False
                ),

                "fusion_confidence": risk.get("fusion_confidence"),
                "fusion_sources": risk.get("fusion_sources", []),
                "fusion_corroborated": risk.get("fusion_corroborated", False),

                "crossing_time_s": risk.get(
                    "crossing_time_s"
                ),

                "alerte": (
                    f"{object_id} - {level} - "
                    f"{risk.get('reason', '')}"
                ),

                "detections": [{
                    "label": risk.get(
                        "class", "unknown"
                    ),

                    "object_id": object_id,

                    "status": level,
                }],
            }

            success = (
                self.communicator.publish_alert(
                    payload
                )
            )

            if success:

                self.last_published_alerts[
                    signature
                ] = sim_t

                print(
                    f"[{self.name}][ALERTE] "
                    f"{object_id} : {level}"
                )

    # ========================================================
    # VERIFICATION DES MISSIONS EXISTANTES
    # ========================================================

    def _has_active_mission(
        self,
        receiver,
        command=None,
        target_id=None
    ):

        if receiver == self.name:

            mission = (
                self.mission_manager.get_active_mission()
            )

            if mission is None:
                return False

            if (
                command is not None
                and mission["command"] != command
            ):
                return False

            if (
                target_id is not None
                and mission.get("target_id") != target_id
            ):
                return False

            return True

        remote_missions = (
            self.mission_manager.get_remote_missions()
        )

        for record in remote_missions.values():

            if record["status"] not in {
                "PENDING",
                "ACCEPTED",
                "EXECUTING"
            }:
                continue

            mission = record["mission"]

            if mission["receiver"] != receiver:
                continue

            if (
                command is not None
                and mission["command"] != command
            ):
                continue

            if (
                target_id is not None
                and mission.get("target_id") != target_id
            ):
                continue

            return True

        return False

    # ========================================================
    # ATTRIBUTION D'UNE MISSION
    # ========================================================

    def _assign_if_needed(
        self,
        receiver,
        command,
        sim_t,
        target_id=None,
        target_position=None,
        priority=None,
        reason=""
    ):

        if command != "CANCEL_MISSION" and not self._receiver_available(receiver):
            return None

        if self._has_active_mission(
            receiver,
            command,
            target_id
        ):

            return None

        mission_id = (
            self.mission_manager.assign_mission(
                receiver=receiver,
                command=command,
                sim_t=sim_t,
                target_id=target_id,
                target_position=target_position,
                priority=priority,
                reason=reason
            )
        )

        if mission_id is not None:

            print(
                f"[{self.name}][DECISION] "
                f"{command} -> {receiver} | "
                f"Cible={target_id} | "
                f"Raison={reason}"
            )

        return mission_id

    # ========================================================
    # CALCUL D'UN POINT D'OBSERVATION A LA FRONTIERE
    # ========================================================

    def _boundary_observation_point(
        self,
        risk,
        receiver
    ):

        position = risk.get(
            "predicted_crossing_point"
        )

        if position is None:

            position = risk.get("position")

        position = self._parse_position(
            position
        )

        if position is None:
            return None

        bounds = config.DRONE_FLIGHT_BOUNDS[
            receiver
        ]

        x_min, x_max = bounds["x"]
        y_min, y_max = bounds["y"]

        margin = config.MISSION_BOUNDARY_MARGIN_M

        distance = (
            config.BOUNDARY_OBSERVATION_DISTANCE_M
        )

        if receiver == config.MASTER_DRONE:

            y = config.ZONE_BOUNDARY_Y + distance

        else:

            y = config.ZONE_BOUNDARY_Y - distance

        x = float(np.clip(
            position[0],
            x_min + margin,
            x_max - margin
        ))

        y = float(np.clip(
            y,
            y_min + margin,
            y_max - margin
        ))

        target = [
            x,
            y,
            config.TARGET_Z
        ]

        # Eviter les points situes dans une zone
        # interdite au vol

        for cx, cy, radius in config.FORBIDDEN_ZONES:

            if np.hypot(
                x - cx,
                y - cy
            ) <= radius + 0.5:

                return None

        return target

    # ========================================================
    # NIVEAU 1 : VIGILANCE
    # ========================================================

    def _handle_vigilance(self, risk, sim_t):

        # La patrouille continue.
        # Les observations restent transmises au maitre.

        if not risk.get(
            "approaching_boundary", False
        ):
            return

        crossing_time = risk.get(
            "crossing_time_s"
        )

        if crossing_time is None:
            return

        # Preparation du maitre avant le franchissement

        if (
            crossing_time
            <= config.HANDOVER_PREPARATION_TIME_S
        ):

            target = self._boundary_observation_point(
                risk,
                config.MASTER_DRONE
            )

            if target is not None:

                self._assign_if_needed(
                    receiver=config.MASTER_DRONE,

                    command="MONITOR_ACCESS",

                    sim_t=sim_t,

                    target_id=risk["object_id"],

                    target_position=target,

                    priority=2,

                    reason=(
                        "Preparation de la surveillance "
                        "a la frontiere"
                    )
                )

    # ========================================================
    # NIVEAU 2 : RISQUE DE FRANCHISSEMENT
    # ========================================================

    def _handle_crossing_risk(
        self,
        risk,
        sim_t
    ):

        object_id = risk["object_id"]

        position = risk.get("position")

        # Le maitre demande a l'esclave
        # de suivre le vehicule

        self._assign_if_needed(
            receiver=config.SLAVE_DRONE,

            command="FOLLOW_TARGET",

            sim_t=sim_t,

            target_id=object_id,

            target_position=position,

            priority=3,

            reason=(
                "Risque de franchissement "
                "de la frontiere"
            )
        )

        # Le maitre se prepare a prendre le relais

        target = self._boundary_observation_point(
            risk,
            config.MASTER_DRONE
        )

        if target is not None:

            self._assign_if_needed(
                receiver=config.MASTER_DRONE,

                command="MONITOR_ACCESS",

                sim_t=sim_t,

                target_id=object_id,

                target_position=target,

                priority=3,

                reason="Preparation du relais"
            )

    # ========================================================
    # NIVEAU 2 : ANOMALIE LOGISTIQUE
    # ========================================================

    def _handle_logistic_anomaly(
        self,
        risk,
        sim_t
    ):

        self._assign_if_needed(
            receiver=config.SLAVE_DRONE,

            command="VERIFY_ZONE",

            sim_t=sim_t,

            target_id=risk["object_id"],

            target_position=risk.get("position"),

            priority=2,

            reason=(
                "Objet non autorise "
                "dans la zone logistique"
            )
        )

    # ========================================================
    # NIVEAU 3 : INTRUSION
    # ========================================================

    def _handle_intrusion(self, risk, sim_t):

        object_id = risk["object_id"]

        # Le maitre prend en charge le suivi
        # dans sa propre zone

        self._assign_if_needed(
            receiver=config.MASTER_DRONE,

            command="FOLLOW_TARGET",

            sim_t=sim_t,

            target_id=object_id,

            target_position=risk.get("position"),

            priority=4,

            reason=(
                "Intrusion dans la zone sensible"
            )
        )

        # Si l'esclave suit deja cet objet,
        # il attend la confirmation du handover

        slave_following = self._has_active_mission(
            config.SLAVE_DRONE,
            "FOLLOW_TARGET",
            object_id
        )

        if slave_following:
            return

        # Sinon, le maitre demande a l'esclave
        # de surveiller l'acces depuis sa propre zone

        target = self._boundary_observation_point(
            risk,
            config.SLAVE_DRONE
        )

        if target is not None:

            self._assign_if_needed(
                receiver=config.SLAVE_DRONE,

                command="MONITOR_ACCESS",

                sim_t=sim_t,

                target_id=object_id,

                target_position=target,

                priority=4,

                reason=(
                    "Surveillance de l'acces "
                    "pendant une intrusion"
                )
            )

    # ========================================================
    # TRAITEMENT DES ALERTES IOT
    # ========================================================

    def _handle_iot_alerts(self, sim_t):

        if not config.ENABLE_IOT_INTEGRATION:
            return

        if not config.ENABLE_IOT_VERIFICATION_MISSION:
            return

        for alert_id, alert in list(
            self.pending_iot_alerts.items()
        ):

            age = sim_t - alert["received_t"]

            if age > config.IOT_ALERT_TIMEOUT_S:

                del self.pending_iot_alerts[
                    alert_id
                ]

                continue

            sensor_id = alert.get("sensor_id")

            # Point d'observation accessible au drone

            observation_point = (
                config.IOT_OBSERVATION_POINTS.get(
                    sensor_id
                )
            )

            # Ne pas confondre la position du capteur
            # avec une position accessible au drone

            if observation_point is None:

                continue

            if self._has_active_mission(
                config.SLAVE_DRONE
            ):
                continue

            mission_id = self._assign_if_needed(
                receiver=config.SLAVE_DRONE,

                command="VERIFY_ZONE",

                sim_t=sim_t,

                target_position=observation_point,

                priority=2,

                reason=(
                    f"Verification alerte IoT : "
                    f"{sensor_id}"
                )
            )

            if mission_id is not None:

                del self.pending_iot_alerts[
                    alert_id
                ]

                break

    # ========================================================
    # PRISE DE DECISION DU MAITRE
    # ========================================================

    def _active_records(self, receiver):
        if receiver == self.name:
            mission = self.mission_manager.get_active_mission()
            return [mission] if mission else []
        return [r["mission"] for r in self.mission_manager.get_remote_missions().values()
                if r["mission"]["receiver"] == receiver and r["status"] in
                {"PENDING", "ACCEPTED", "EXECUTING"}]

    def _reassess(self, sim_t):
        if not config.ENABLE_MISSION_REASSESSMENT:
            return
        risks = {r["object_id"]: r for r in self.global_risks}
        for receiver in config.DRONE_NAMES:
            for mission in self._active_records(receiver):
                if mission["command"] not in {"FOLLOW_TARGET", "ANTICIPATE_TARGET", "MONITOR_ACCESS"}:
                    continue
                mid = mission["mission_id"]
                risk = risks.get(mission.get("target_id"))
                # Une observation absente ne signifie pas que le risque a disparu.
                clear = risk is not None and risk.get("authorized", False) and not risk.get("approaching_boundary", False) and risk.get("risk_level") in {"NORMAL", "VIGILANCE"}
                if not clear:
                    self.risk_clear_since.pop(mid, None)
                    continue
                start = self.risk_clear_since.setdefault(mid, sim_t)
                if sim_t - start >= config.MISSION_CANCEL_RISK_CLEAR_S:
                    self._assign_if_needed(receiver, "CANCEL_MISSION", sim_t,
                                           target_id=mid, reason="Risque disparu")

    def _receiver_available(self, receiver):
        if receiver != self.name:
            state = self.communicator.get_peer_connection_state(receiver)
            if state not in {"CONNECTED", "DEGRADED"}:
                return False
        if not getattr(config, "ENABLE_HEALTH_MONITORING", False):
            return True
        if receiver == self.name:
            health = self.local_health
        else:
            health = self.communicator.get_peer_health().get(receiver, {})
            if not health or health.get("stale", False):
                return False
        if not health:
            # Compatibilite avec main avant integration de update_health.
            return receiver == self.name
        return bool(
            health.get("available", health.get("health_state") == "NORMAL")
            and not health.get("immobilized", False)
            and not health.get("return_required", False)
        )

    def _observation_point(self, receiver, position):
        # Point atteignable dans la propre zone du drone; jamais la
        # position brute d'une cible situee hors de son enveloppe.
        pos = self._parse_position(position)
        if pos is None:
            return None
        bounds = config.DRONE_FLIGHT_BOUNDS[receiver]
        xmin, xmax = bounds["x"]
        ymin, ymax = bounds["y"]
        margin = float(getattr(config, "MISSION_BOUNDARY_MARGIN_M", 0.2))
        margin = max(0.0, min(margin, (xmax-xmin)/2, (ymax-ymin)/2))
        target = np.array([
            np.clip(pos[0], xmin+margin, xmax-margin),
            np.clip(pos[1], ymin+margin, ymax-margin),
            config.TARGET_Z
        ], dtype=float)
        if np.linalg.norm(target[:2] - pos[:2]) > float(
            getattr(config, "OBJECT_DETECTION_RANGE_M", 12.0)
        ):
            return None
        for cx, cy, radius in config.FORBIDDEN_ZONES:
            if np.hypot(target[0]-cx, target[1]-cy) <= radius + 0.5:
                return None
        return target.tolist()

    def _report_uncovered(self, target_id, sim_t, reason):
        self.uncovered_targets[str(target_id)] = reason
        interval = float(getattr(config, "FAULT_REASSIGN_COOLDOWN_S", 2.0))
        if sim_t - self.last_fault_log.get(str(target_id), -float("inf")) >= interval:
            self.last_fault_log[str(target_id)] = sim_t
            print(f"[{self.name}][COVERAGE] {target_id}: {reason}")

    def _update_coverage_status(self, sim_t):
        self.coverage_status = {
            name: "AVAILABLE" if self._receiver_available(name) else "DEGRADED"
            for name in config.DRONE_NAMES
        }
        self.uncovered_targets = {}
        for name, state in self.coverage_status.items():
            if state != "AVAILABLE":
                self._report_uncovered(
                    name, sim_t, "Couverture nominale non garantie"
                )

    def _candidate_score(self, receiver, position, priority, confidence):
        if not self._receiver_available(receiver):
            return -1.0
        if receiver == self.name:
            pos = self.current_position
            link = 1.0
        else:
            peer = self.communicator.get_peer_telemetry().get(receiver, {})
            pos = self._parse_position(peer.get("pos", peer.get("position")))
            state = self.communicator.get_peer_connection_state(receiver)
            if state not in {"CONNECTED", "DEGRADED"}:
                return -1.0
            link = 1.0 if state == "CONNECTED" else 0.4
        if pos is None:
            return -1.0
        active = self._active_records(receiver)
        if active and max(m["priority"] for m in active) >= priority:
            return -1.0
        w = config.ASSIGNMENT_WEIGHTS
        distance = float(np.linalg.norm(pos[:2] - np.asarray(position)[:2]))
        return (w["urgency"] * priority / 5 + w["proximity"] / (1 + distance / 10)
                + w["availability"] * (0.4 if active else 1.0)
                + w["confidence"] * confidence + w["communication"] * link)

    def make_master_decision(self, sim_t, safety_state="NORMAL"):
        if (not config.ENABLE_MASTER_SLAVE or self.name != config.MASTER_DRONE
                or config.ARCHITECTURE_MODE != "MASTER_SLAVE"):
            return
        if sim_t - self.last_decision_t < config.MISSION_REASSESS_INTERVAL_S:
            return
        self.last_decision_t = sim_t
        self._reassess(sim_t)
        master, slave = config.MASTER_DRONE, config.SLAVE_DRONE
        candidates = []
        def add(receiver, command, risk, priority, position, reason):
            oid = risk.get("object_id")
            available = self._receiver_available(receiver)
            if receiver == self.name and safety_state == "EMERGENCY":
                available = False
            if not available:
                if not getattr(config, "ENABLE_FAULT_REASSIGNMENT", False):
                    return
                alternate = slave if receiver == master else master
                actual_pos = risk.get("position")
                standby = self._observation_point(alternate, actual_pos)
                if (not self._receiver_available(alternate)
                        or (alternate == self.name and safety_state == "EMERGENCY")
                        or standby is None):
                    self._report_uncovered(oid, sim_t, "Cible hors couverture de secours")
                    return
                receiver, command, position = alternate, "VERIFY_ZONE", standby
                reason = "Reaffectation partielle : " + reason
            elif position is None:
                return
            else:
                position = self._observation_point(receiver, position)
                if position is None:
                    return
            if self._has_active_mission(receiver, command, oid):
                return
            conf = risk.get("fusion_confidence")
            if conf is None:
                conf = risk.get("visual_confidence")
            if conf is None:
                conf = 1.0 if risk.get("visual_confirmed") else 0.5
            try:
                conf = float(np.clip(float(conf), 0.0, 1.0))
                if not np.isfinite(conf):
                    conf = 0.5
            except (TypeError, ValueError):
                conf = 0.5
            candidates.append((priority, receiver, command, oid, position, reason, conf))
        for risk in self.global_risks:
            level = risk.get("risk_level")
            pos = self._parse_position(risk.get("position"))
            if pos is None:
                continue
            if level == "INTRUSION":
                add(master, "FOLLOW_TARGET", risk, 4, pos, "Intrusion dans la zone sensible")
                # L'esclave conserve ses propres missions logistiques.
            elif level == "RISK" and risk.get("approaching_boundary") and risk.get("authorized"):
                add(slave, "FOLLOW_TARGET", risk, 3, pos, "Risque de franchissement")
                if config.ENABLE_TARGET_ANTICIPATION:
                    add(master, "ANTICIPATE_TARGET", risk, 3, self._boundary_observation_point(risk, master), "Anticipation du relais")
            elif level == "RISK":
                add(slave, "VERIFY_ZONE", risk, 2, pos, "Anomalie logistique")
            elif level == "VIGILANCE" and risk.get("approaching_boundary"):
                ttc = risk.get("crossing_time_s")
                if config.ENABLE_TARGET_ANTICIPATION and ttc is not None and 0 <= ttc <= config.ANTICIPATION_HORIZON_S:
                    add(master, "ANTICIPATE_TARGET", risk, 2, self._boundary_observation_point(risk, master), "Surveillance preventive")
        # Verification collaborative uniquement pour une cible identifiee proche de la frontiere.
        if config.ENABLE_CROSS_CHECK:
            for obj in self.get_global_objects(sim_t):
                confidence = obj.get("visual_confidence", obj.get("conf"))
                if confidence is None or obj.get("visual_confirmed"):
                    continue
                if not config.CROSS_CHECK_LOW_CONFIDENCE <= float(confidence) < config.CROSS_CHECK_HIGH_CONFIDENCE:
                    continue
                pos = self._parse_position(obj.get("position"))
                if pos is None or abs(pos[1] - config.ZONE_BOUNDARY_Y) > config.HANDOVER_TRIGGER_DISTANCE_M:
                    continue
                receiver = slave if obj.get("observer") == master else master
                if sim_t - self.cross_checked.get(obj["object_id"], -float("inf")) >= config.CROSS_CHECK_TIMEOUT_S:
                    add(receiver, "CROSS_CHECK", obj, 2, self._boundary_observation_point(obj, receiver), "Verification collaborative")
        # Une alerte IoT urgente peut preempter une mission moins prioritaire.
        if config.ENABLE_IOT_INTEGRATION and config.ENABLE_IOT_VERIFICATION_MISSION:
            for aid, alert in list(self.pending_iot_alerts.items()):
                if sim_t - alert["received_t"] > config.IOT_ALERT_TIMEOUT_S:
                    del self.pending_iot_alerts[aid]
                    continue
                point = config.IOT_OBSERVATION_POINTS.get(alert.get("sensor_id"))
                priority = 4 if alert.get("risk_level") in {"RISK", "INTRUSION"} else 2
                add(slave, "VERIFY_ZONE", {"object_id": aid, "position": alert.get("pos")}, priority, point, "Verification IoT")
        ranked = []
        for c in candidates:
            priority, receiver, command, oid, pos, reason, conf = c
            score = self._candidate_score(receiver, pos, priority, conf)
            if score >= 0:
                ranked.append((priority, score, c))
        assigned = set()
        for _, score, c in sorted(ranked, key=lambda x: (x[0], x[1]), reverse=True):
            priority, receiver, command, oid, pos, reason, conf = c
            if receiver in assigned:
                continue
            mid = self._assign_if_needed(receiver, command, sim_t, target_id=oid,
                                         target_position=pos, priority=priority, reason=reason)
            if mid:
                assigned.add(receiver)
                self.decision_log.append({"t": sim_t, "mission_id": mid, "receiver": receiver,
                                          "command": command, "target_id": oid, "score": score})
                self.decision_log = self.decision_log[-500:]
                if command == "CROSS_CHECK":
                    self.cross_checked[oid] = sim_t
                self.pending_iot_alerts.pop(oid, None)

    # ========================================================
    # AUTONOMIE LOCALE DE L'ESCLAVE
    # ========================================================

    def manage_slave_autonomy(self, sim_t):
        self.autonomy_active = False
        self.local_autonomy_request = None
        if self.name != config.SLAVE_DRONE:
            return
        if not getattr(config, "ENABLE_LOCAL_AUTONOMY", False):
            return
        if self._receiver_available(config.MASTER_DRONE):
            return
        self.autonomy_active = True
        if not self._receiver_available(self.name):
            return
        if self.mission_manager.get_active_mission() is not None:
            return
        for risk in self.local_risks:
            if risk.get("risk_level") not in {"RISK", "INTRUSION"}:
                continue
            point = self._observation_point(self.name, risk.get("position"))
            if point is None:
                continue
            self.local_autonomy_request = {
                "command": "VERIFY_ZONE", "target_id": risk.get("object_id"),
                "target_position": point, "priority": 2,
                "reason": "Autonomie locale : maitre indisponible"
            }
            # Le MissionManager devra autoriser et executer cette demande.
            # En attendant, patrouille autonome et alertes restent actives.
            break

    # ========================================================
    # MISE A JOUR DE LA COORDINATION
    # ========================================================

    def update_coordination(
        self,
        current_pos,
        local_objects,
        sim_t,
        safety_state="NORMAL",
        local_health=None,
        health_navigation_command=None
    ):

        self._sim_t = sim_t
        if local_health is not None:
            self.local_health = dict(local_health)
        self.health_navigation_command = health_navigation_command
        self._update_coverage_status(sim_t)
        self.current_position = self._parse_position(current_pos)

        # Reception des alertes

        self.process_incoming_alerts(sim_t)

        # Mise a jour des observations

        self.update_observations(
            local_objects,
            sim_t
        )

        # Decisions selon le role

        if self.name == config.MASTER_DRONE:

            self.make_master_decision(
                sim_t,
                safety_state
            )

        else:

            self.manage_slave_autonomy(
                sim_t
            )

        # Execution des missions

        self.navigation_command = (
            self.mission_manager.update(
                drone_position=current_pos,

                local_objects=self.local_objects,

                remote_objects=self.remote_objects,

                sim_t=sim_t,

                safety_state=(
                    "EMERGENCY" if self.local_health and
                    not self._receiver_available(self.name)
                    else safety_state
                )
            )
        )

        # La securite locale prime sur toute mission.
        if self.health_navigation_command is not None:
            self.navigation_command = dict(self.health_navigation_command)
        elif self.local_health and not self._receiver_available(self.name):
            self.navigation_command = {
                "mode": "HOLD", "state": "HOLD", "target_position": None
            }

        if local_health is not None:
            self.communicator.publish_health(sim_t, self.local_health)

        # Publication de l'etat du drone

        self.communicator.publish_heartbeat(
            sim_t,

            mission_state=(
                self.mission_manager.get_state()
            ),

            mission_id=(
                self.mission_manager.get_mission_id()
            )
        )

        return self.navigation_command

    # ========================================================
    # NAVIGATION ET EVITEMENT INTER-DRONES
    # ========================================================

    def compute_command_velocity(
        self,
        current_pos,
        sim_t,
        dt
    ):

        current_pos = np.asarray(
            current_pos,
            dtype=float
        )

        # Navigation dynamique ou patrouille

        nominal_vel = (
            self.navigator.compute_velocity(
                current_pos=current_pos,

                sim_t=sim_t,

                dt=dt,

                navigation_command=(
                    self.navigation_command
                )
            )
        )

        # Recuperation de la telemetrie distante

        peer_telemetry = (
            self.communicator.get_peer_telemetry()
        )

        # Evitement des collisions

        repulsion_vel, avoid_info = (
            self.collision_avoidance.compute_repulsion_velocity(
                current_pos,
                sim_t,
                peer_telemetry
            )
        )

        self.collision_avoidance.log_avoidance_if_needed(
            sim_t,
            avoid_info
        )

        nominal_vel = np.asarray(
            nominal_vel,
            dtype=float
        )

        repulsion_vel = np.asarray(
            repulsion_vel,
            dtype=float
        )

        self.last_nominal_vel = nominal_vel.copy()

        self.last_repulsion_vel = repulsion_vel.copy()

        # Fusion des commandes

        total_vel = nominal_vel + repulsion_vel

        total_speed = float(
            np.linalg.norm(total_vel)
        )

        max_allowed_speed = min(
            config.MAX_PID_SPEED,

            max(
                config.MOVE_SPEED,
                config.MISSION_MOVE_SPEED
            )
            + config.MAX_REPULSION_SPEED
        )

        if (
            total_speed > max_allowed_speed
            and total_speed > 1e-6
        ):

            total_vel *= (
                max_allowed_speed / total_speed
            )

        return (
            total_vel,
            self.navigator.wp_index,
            avoid_info
        )

    # ========================================================
    # FILTRAGE DES DETECTIONS YOLO
    # ========================================================

    def _filter_detections(self, detections):

        filtered = []

        for det in detections:

            try:

                confidence = float(
                    det.get("conf", 0.0)
                )

            except (TypeError, ValueError):

                continue

            if confidence >= config.ALERT_MIN_CONF:

                filtered.append(dict(det))

        return filtered

    # ========================================================
    # CLASSIFICATION DES DETECTIONS
    # ========================================================

    def _classify_detection(self, detection):

        cls_name = str(
            detection.get("class")
            or detection.get("label", "")
        ).strip().lower()

        if cls_name.startswith("vehicle ("):

            cls_name = cls_name.replace(
                "vehicle (", ""
            ).replace(")", "")

        if cls_name not in config.MONITORED_CLASSES:

            return "IGNORED"

        # Utiliser la zone de l'objet,
        # et non la zone du drone observateur

        zone = detection.get(
            "zone", "unknown"
        )

        if zone not in config.INDUSTRIAL_ZONES:

            return "UNKNOWN"

        authorized_classes = (
            config.NORMAL_CLASSES_BY_ZONE.get(
                zone, set()
            )
        )

        if cls_name in authorized_classes:

            if detection.get(
                "visual_confirmed", False
            ):

                return "NORMAL"

            return "PROVISIONAL_NORMAL"

        if zone == "interdite":

            if detection.get(
                "visual_confirmed", False
            ):

                return "INTRUSION"

            return "POTENTIAL_INTRUSION"

        return "ANOMALY"

    # ========================================================
    # PARTAGE DES DETECTIONS NORMALES ET ANORMALES
    # ========================================================

    def share_detections(
        self,
        sim_t,
        pos,
        detections
    ):

        if not detections:
            return

        valid_dets = self._filter_detections(
            detections
        )

        classified_dets = []

        for det in valid_dets:

            item = dict(det)

            item["status"] = (
                self._classify_detection(det)
            )

            item["observer"] = self.name
            item["observer_role"] = self.role
            item["observer_zone"] = self.zone

            classified_dets.append(item)

        # Toutes les detections valides sont transmises

        self.communicator.publish_detections(
            sim_t,
            pos,
            classified_dets
        )

        # Les alertes de risque sont generees
        # par _publish_risk_alerts afin d'eviter
        # les doublons.

    # ========================================================
    # RECEPTION DES ALERTES MQTT
    # ========================================================

    def process_incoming_alerts(self, sim_t):

        for alert in self.communicator.pop_alerts():

            sender = (
                alert.get("drone")
                or alert.get("source")
                or "unknown"
            )

            if sender == self.name:
                continue

            position = alert.get("pos")

            if position is None:

                position = alert.get(
                    "position_voiture"
                )

            position = self._parse_position(
                position
            )

            source_kind = alert.get(
                "source_kind", "drone"
            )

            alert_id = alert.get("id_alerte")

            if not alert_id:

                alert_id = (
                    f"{sender}-"
                    f"{uuid.uuid4().hex[:12]}"
                )

            self.latest_alert = {
                **alert,

                "drone": sender,

                "pos": (
                    position.tolist()
                    if position is not None
                    else None
                ),

                "received_t": sim_t,

                "source_kind": source_kind,
            }

            # Accuse de reception MQTT

            confirmation = {
                "id_alerte": alert_id,

                "confirmateur": self.name,

                "receiver": sender,

                "timestamp": time.time(),

                "confirmation_type": (
                    "ACK_RECEPTION"
                ),

                "object_id": alert.get(
                    "object_id"
                ),
            }

            if position is not None:

                confirmation["position_voiture"] = {
                    "x": float(position[0]),
                    "y": float(position[1]),
                    "z": float(position[2]),
                }

            self.communicator.publish_confirmation(
                confirmation
            )

            # Conserver le contexte IoT sur les deux drones.
            if source_kind == "iot":
                self.recent_iot_alerts[alert_id] = {
                    **self.latest_alert,
                    "id_alerte": alert_id,
                    "sensor_id": alert.get("sensor_id", sender),
                }
                self.get_recent_iot_alerts(sim_t)

            # Le maitre gere les missions IoT

            if (
                source_kind == "iot"
                and self.name == config.MASTER_DRONE
            ):

                self.pending_iot_alerts[
                    alert_id
                ] = {
                    **self.latest_alert,

                    "received_t": sim_t,

                    "sensor_id": alert.get(
                        "sensor_id", sender
                    ),
                }

            # Limitation des affichages console

            last_t = self.last_alert_print_t.get(
                sender,
                -float("inf")
            )

            if (
                sim_t - last_t
                >= config.ALERT_LOG_COOLDOWN_S
            ):

                self.last_alert_print_t[
                    sender
                ] = sim_t

                print(
                    f"[{self.name}][MQTT RX] "
                    f"Source={sender} | "
                    f"Type={source_kind} | "
                    f"Alerte={alert.get('alerte', '')}"
                )

    # ========================================================
    # AJUSTEMENT DE LA VITESSE SELON LES ALERTES
    # ========================================================

    def get_mqtt_alert_adjustment(
        self,
        current_pos,
        sim_t
    ):

        zero_velocity = np.zeros(
            3, dtype=float
        )

        if self.latest_alert is None:

            return "NORMAL", zero_velocity, ""

        age = (
            sim_t
            - self.latest_alert["received_t"]
        )

        if age > config.ALERT_TTL_S:

            self.latest_alert = None

            return "NORMAL", zero_velocity, ""

        sender = self.latest_alert.get(
            "drone", "unknown"
        )

        # Les alertes declenchent des missions.
        # Elles ne provoquent plus automatiquement
        # un deplacement lateral du drone.
        #
        # L'evitement physique reste gere par
        # CollisionAvoidance et SafetyManager.

        return (
            "WARNING",

            zero_velocity,

            f"Alerte MQTT recue de {sender}"
        )

    # ========================================================
    # RECUPERATION DES INFORMATIONS
    # ========================================================

    def get_mission_state(self):

        return self.mission_manager.get_state()

    def get_mission_id(self):

        return self.mission_manager.get_mission_id()

    def get_navigation_command(self):

        return dict(self.navigation_command)

    def get_local_objects(self):

        return list(self.local_objects)

    def get_global_objects(self, sim_t):

        return self._merge_objects(
            self.local_objects,
            self.remote_objects,
            sim_t
        )

    def get_local_risks(self):

        return list(self.local_risks)

    def get_global_risks(self):

        return list(self.global_risks)

    def get_highest_risk(self):

        if not self.global_risks:
            return None

        return dict(
            self.global_risks[0]
        )

    def get_swarm_status(self):

        peer_name = (
            config.SLAVE_DRONE
            if self.name == config.MASTER_DRONE
            else config.MASTER_DRONE
        )

        return {
            "drone": self.name,

            "role": self.role,
            "zone": self.zone,

            "mission_state": (
                self.get_mission_state()
            ),

            "mission_id": self.get_mission_id(),

            "navigation": (
                self.navigator.get_navigation_status()
            ),

            "handover_state": (
                self.mission_manager.handover_state
            ),

            "local_objects": len(
                self.local_objects
            ),

            "remote_objects": len(
                self.remote_objects
            ),

            "highest_risk": (
                self.get_highest_risk()
            ),

            "peer_connection": (
                self.communicator.get_peer_connection_state(
                    peer_name
                )
            ),

            "local_health": dict(self.local_health),
            "coverage_status": dict(self.coverage_status),
            "uncovered_targets": dict(self.uncovered_targets),
            "autonomy_active": self.autonomy_active,
            "local_autonomy_request": self.local_autonomy_request,

            "communication_stats": (
                self.communicator.get_communication_stats()
            ),
        }
