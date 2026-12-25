# communication.py
# Communication MQTT : un maitre stationnaire, deux esclaves et simulation 5G

import json
import random
import time
import threading
from collections import deque

import numpy as np
import config

try:
    import paho.mqtt.client as mqtt
    HAS_MQTT = True
except ImportError:
    mqtt = None
    HAS_MQTT = False


# ============================================================
# CONVERSION DES TYPES NUMPY POUR JSON
# ============================================================

def json_converter(obj):

    if isinstance(obj, np.bool_):
        return bool(obj)

    if isinstance(obj, np.integer):
        return int(obj)

    if isinstance(obj, np.floating):
        return float(obj)

    if isinstance(obj, np.ndarray):
        return obj.tolist()

    raise TypeError(
        f"Type non serialisable : {type(obj).__name__}"
    )


# ============================================================
# SIMULATION DE LA LIAISON 5G
# ============================================================

def simuler_liaison_5g(flux: str, link_state="NORMAL") -> dict:

    slice_name = config.TOPIC_5G_SLICES.get(
        flux,
        config.DEFAULT_5G_SLICE
    )

    if not config.ENABLE_5G_SIM:

        return {
            "slice": slice_name,
            "latency_ms": 0.0,
            "jitter_ms": 0.0,
            "packet_loss_rate": 0.0,
            "bandwidth_mbps": 0.0,
            "delivered": True,
            "status": "SIM_OFF",
        }

    profil = config.SLICES_5G.get(
        slice_name,
        config.SLICES_5G[config.DEFAULT_5G_SLICE]
    )

    base_lat = float(profil["latency_ms"])
    jitter = float(profil["jitter_ms"])
    loss_rate = float(profil["packet_loss"])
    bandwidth = float(profil["bandwidth_mbps"])

    factors = config.G5_LINK_PROFILES.get(
        link_state,
        config.G5_LINK_PROFILES["NORMAL"]
    )

    base_lat *= factors["latency_factor"]
    jitter *= factors["latency_factor"]

    loss_rate = min(
        1.0,
        loss_rate * factors["loss_factor"]
    )

    bandwidth *= factors["bandwidth_factor"]

    if link_state == "LOST":
        loss_rate = 1.0

    latency_ms = max(
        1.0,
        base_lat + random.uniform(-jitter, jitter)
    )

    delivered = bool(random.random() >= loss_rate)

    if not delivered:
        status = "PACKET_LOST"

    elif (
        link_state == "DEGRADED"
        or latency_ms > config.G5_DEGRADED_LATENCY_MS
    ):
        status = "DEGRADED"

    else:
        status = "ACTIVE"

    return {
        "slice": slice_name,
        "latency_ms": float(round(latency_ms, 1)),
        "jitter_ms": float(jitter),
        "packet_loss_rate": float(loss_rate),
        "bandwidth_mbps": float(bandwidth),
        "delivered": delivered,
        "link_state": link_state,
        "status": status,
    }


# ============================================================
# COMMUNICATION MQTT
# ============================================================

class MqttCommunicator:

    def __init__(self, drone_name: str):

        self.name = drone_name

        self.role = config.DRONE_ROLES.get(
            drone_name, "UNKNOWN"
        )

        self.zone = config.DRONE_ZONES.get(
            drone_name, "unknown"
        )

        self.client = None
        self.connected = False

        self.lock = threading.RLock()

        # Intervalles de publication

        self.last_pub_t = -float("inf")
        self.last_objects_pub_t = -float("inf")
        self.last_heartbeat_t = -float("inf")
        self.last_mission_status_t = -float("inf")

        # Informations recues des autres drones

        self.link_state = config.G5_INITIAL_LINK_STATE
        self._recovery_since = None

        self._last_detection_pub = -float("inf")
        self._last_health_pub = -float("inf")
        # Suivi independant de chacun des deux autres drones.
        self.peer_names = tuple(
            name for name in config.DRONE_NAMES if name != self.name
        )
        self._last_replay_t = {
            peer: -float("inf") for peer in self.peer_names
        }
        self.peer_link_states = {}

        self.peer_health = {}
        self.peer_telemetry = {}
        self.peer_detections = {}
        self.peer_objects = {}
        self.peer_heartbeats = {}
        self.peer_mission_status = {}

        # Derniere reception d'un message

        self.peer_last_seen = {}

        # Files de messages entrants

        self.pending_alerts = deque()
        self.pending_confirmations = deque()

        self.pending_mission_commands = deque()
        self.pending_mission_status = deque()
        self.pending_mission_results = deque()

        self.pending_handover = deque()

        # Gestion des doublons

        self._seen_alert_ids = {}

        self.observation_buffer = deque(
            maxlen=config.OBSERVATION_BUFFER_MAX_ITEMS
        )

        self.pending_replay = deque(
            maxlen=config.OBSERVATION_BUFFER_MAX_ITEMS
        )

        self.pending_resync = deque(maxlen=100)
        self.pending_assistance = deque(maxlen=100)
        self.pending_cross_check = deque(maxlen=100)

        self._peer_state_before = {
            peer: "UNKNOWN" for peer in self.peer_names
        }
        self._needs_resync = set(self.peer_names)
        self._seen_replay_ids = {}

        self._sequence = 0
        self._session = str(time.time_ns())

        # Statistiques de communication

        self.stats = {
            "attempted": 0,
            "published": 0,
            "received": 0,
            "lost": 0,
            "degraded": 0,
            "publish_errors": 0,
        }

        self.last_5g_info = {
            "slice": config.DEFAULT_5G_SLICE,
            "latency_ms": 0.0,
            "status": "INIT",
        }

    # ========================================================
    # CONNEXION AU BROKER
    # ========================================================

    def connect(self) -> None:

        if not config.ENABLE_MQTT:
            return

        if not HAS_MQTT:

            print(
                f"[{self.name}] Paho MQTT non installe."
            )

            return

        try:

            try:

                client = mqtt.Client(
                    callback_api_version=(
                        mqtt.CallbackAPIVersion.VERSION2
                    ),
                    client_id=f"webots_{self.name}",
                )

            except AttributeError:

                client = mqtt.Client(
                    client_id=f"webots_{self.name}"
                )

            client.on_connect = self._on_connect
            client.on_disconnect = self._on_disconnect
            client.on_message = self._on_message

            client.reconnect_delay_set(
                min_delay=1,
                max_delay=5
            )

            self.client = client

            client.connect_async(
                config.MQTT_BROKER,
                config.MQTT_PORT,
                keepalive=config.MQTT_KEEPALIVE_S
            )

            client.loop_start()

        except Exception as exc:

            print(
                f"[{self.name}] Erreur MQTT : {exc}"
            )

            self.client = None
            self.connected = False

    # ========================================================
    # CALLBACK DE CONNEXION
    # ========================================================

    def _on_connect(
        self,
        client,
        userdata,
        flags,
        rc,
        properties=None
    ):

        rc_code = getattr(rc, "value", rc)

        with self.lock:
            self.connected = (rc_code == 0)
            if self.connected:
                self._needs_resync.update(self.peer_names)
                self.peer_last_seen.clear()
                self.peer_link_states.clear()

        if not self.connected:

            print(
                f"[{self.name}] Echec MQTT : {rc_code}"
            )

            return

        subscriptions = [

            ("swarm/+/telemetry", 0),
            ("swarm/+/detections", 1),
            ("swarm/+/objects", 0),
            ("swarm/+/heartbeat", 0),
            ("swarm/+/health", 1),

            ("mission/alerte", 1),
            ("mission/confirmation", 1),

            (f"mission/command/{self.name}", 1),

            ("mission/status/+", 1),
            ("mission/result/+", 1),

            ("mission/handover", 1),

            ("iot/sensors/+/alert", 1),
            ("mission/assistance", 1),
            ("mission/cross_check", 1),

            (f"mission/resync/{self.name}", 1),

            ("swarm/+/observation_replay", 1),
        ]

        client.subscribe(subscriptions)

        print(
            f"[{self.name}][MQTT] Connecte | "
            f"Role={self.role} | Zone={self.zone}"
        )

    def _on_disconnect(self, client, userdata, *args):

        with self.lock:
            self.connected = False
            self._needs_resync.update(self.peer_names)
            self.peer_last_seen.clear()
            self.peer_link_states.clear()

        print(
            f"[{self.name}][MQTT] Deconnecte"
        )

    # ========================================================
    # IDENTIFICATION DES MESSAGES
    # ========================================================

    @staticmethod
    def _get_sender(payload):

        return (
            payload.get("sender")
            or payload.get("drone")
            or payload.get("source")
            or payload.get("confirmateur")
        )

    # ========================================================
    # GESTION DES DOUBLONS D'ALERTES
    # ========================================================

    def _is_duplicate_alert(self, alert_id):

        if not alert_id:
            return False

        alert_id = str(alert_id)

        now = time.monotonic()

        expired = [
            key
            for key, timestamp in self._seen_alert_ids.items()
            if now - timestamp > 120.0
        ]

        for key in expired:
            del self._seen_alert_ids[key]

        if alert_id in self._seen_alert_ids:
            return True

        self._seen_alert_ids[alert_id] = now

        return False

    # ========================================================
    # RECEPTION DES MESSAGES MQTT
    # ========================================================

    def _on_message(self, client, userdata, msg):

        try:

            payload = json.loads(
                msg.payload.decode("utf-8")
            )

        except Exception:
            return

        if not isinstance(payload, dict):
            return

        topic = msg.topic
        sender = self._get_sender(payload)

        if sender == self.name:
            return

        with self.lock:

            if (
                self.link_state == "LOST"
                and config.ENABLE_ADAPTIVE_5G
                and config.ENABLE_5G_SIM
            ):
                return

            self.stats["received"] += 1

            # Mise a jour de la presence du drone distant

            if sender in config.DRONE_NAMES:

                self.peer_last_seen[sender] = time.monotonic()
                g5 = payload.get("g5")
                if isinstance(g5, dict):
                    remote_state = g5.get("link_state", "NORMAL")
                    if remote_state in config.G5_LINK_PROFILES:
                        self.peer_link_states[sender] = remote_state

            if sender in config.DRONE_NAMES:

                if topic == f"swarm/{sender}/health":

                    self.peer_health[sender] = dict(
                        payload,
                        received_at=time.monotonic()
                    )

                    return

                if topic == "mission/assistance":

                    if payload.get("receiver") in (
                        None, self.name, "ALL"
                    ):
                        self.pending_assistance.append(
                            payload
                        )

                    return

                if topic == "mission/cross_check":

                    if payload.get("receiver") in (
                        None, self.name, "ALL"
                    ):
                        self.pending_cross_check.append(
                            payload
                        )

                    return

                if topic == f"mission/resync/{self.name}":

                    self.pending_resync.append(payload)

                    return

                if topic == f"swarm/{sender}/observation_replay":

                    # Le rejeu est destine a un seul drone, sur un topic partage.
                    if payload.get("receiver") not in (None, self.name, "ALL"):
                        return

                    now = time.monotonic()

                    self._seen_replay_ids = {
                        k: v
                        for k, v in self._seen_replay_ids.items()
                        if now - v < 120
                    }

                    for item in payload.get("observations", []):

                        if not isinstance(item, dict):
                            continue

                        if not isinstance(item.get("id"), str):
                            continue

                        key = (sender, item["id"])

                        if key in self._seen_replay_ids:
                            continue

                        self._seen_replay_ids[key] = now

                        self.pending_replay.append({
                            **item,
                            "sender": sender,
                            "historical": True
                        })

                    return

            # ------------------------------------------------
            # TELEMETRIE
            # ------------------------------------------------

            if (
                topic.startswith("swarm/")
                and topic.endswith("/telemetry")
            ):

                if sender in config.DRONE_NAMES:

                    self.peer_telemetry[sender] = payload

            # ------------------------------------------------
            # DETECTIONS YOLO
            # ------------------------------------------------

            elif (
                topic.startswith("swarm/")
                and topic.endswith("/detections")
            ):

                if sender in config.DRONE_NAMES:

                    self.peer_detections[sender] = payload

            # ------------------------------------------------
            # OBSERVATIONS DES OBJETS
            # ------------------------------------------------

            elif (
                topic.startswith("swarm/")
                and topic.endswith("/objects")
            ):

                if sender in config.DRONE_NAMES:

                    self.peer_objects[sender] = payload

            # ------------------------------------------------
            # MESSAGES DE PRESENCE
            # ------------------------------------------------

            elif (
                topic.startswith("swarm/")
                and topic.endswith("/heartbeat")
            ):

                if sender in config.DRONE_NAMES:

                    self.peer_heartbeats[sender] = payload

            # ------------------------------------------------
            # ALERTES DES DRONES
            # ------------------------------------------------

            elif topic == "mission/alerte":

                if sender not in config.DRONE_NAMES:
                    return

                if self._is_duplicate_alert(
                    payload.get("id_alerte")
                ):

                    # Le maitre seul confirme la reception des alertes.
                    if self.name == config.MASTER_DRONE:
                        self._repeat_alert_ack(
                            payload.get("id_alerte"),
                            sender
                        )

                    return

                alert_item = dict(payload)

                alert_item["drone"] = sender
                alert_item["source_kind"] = "drone"

                if "pos" not in alert_item:

                    pv = alert_item.get(
                        "position_voiture"
                    )

                    if isinstance(pv, dict):

                        try:

                            alert_item["pos"] = [
                                float(pv["x"]),
                                float(pv["y"]),
                                float(
                                    pv.get(
                                        "z",
                                        config.TARGET_Z
                                    )
                                ),
                            ]

                        except (
                            KeyError,
                            TypeError,
                            ValueError
                        ):
                            pass

                self.pending_alerts.append(
                    alert_item
                )

            # ------------------------------------------------
            # CONFIRMATIONS
            # ------------------------------------------------

            elif topic == "mission/confirmation":

                if sender in config.DRONE_NAMES:

                    self.pending_confirmations.append(
                        payload
                    )

            # ------------------------------------------------
            # COMMANDES DE MISSION
            # ------------------------------------------------

            elif topic.startswith("mission/command/"):

                receiver = payload.get(
                    "receiver",
                    topic.split("/")[-1]
                )

                if receiver != self.name:
                    return

                # Seul le maitre peut attribuer une mission

                if sender != config.MASTER_DRONE:
                    return

                if not payload.get("mission_id"):
                    return

                self.pending_mission_commands.append(
                    payload
                )

            # ------------------------------------------------
            # ETATS DES MISSIONS
            # ------------------------------------------------

            elif topic.startswith("mission/status/"):

                if sender in config.DRONE_NAMES:

                    self.peer_mission_status[sender] = (
                        payload
                    )

                    # Tous les drones peuvent connaitre l'etat des autres,
                    # mais seul le destinataire traite le message de mission.
                    if payload.get("receiver") in (None, self.name, "ALL"):
                        self.pending_mission_status.append(payload)

            # ------------------------------------------------
            # RESULTATS DES MISSIONS
            # ------------------------------------------------

            elif topic.startswith("mission/result/"):

                if (
                    sender in config.DRONE_NAMES
                    and payload.get("receiver") in (None, self.name, "ALL")
                ):
                    self.pending_mission_results.append(payload)

            # ------------------------------------------------
            # TRANSFERT DE SURVEILLANCE
            # ------------------------------------------------

            elif topic == "mission/handover":

                if sender not in config.DRONE_NAMES:
                    return

                receiver = payload.get("receiver")

                if receiver not in (
                    None, self.name, "ALL"
                ):
                    return

                self.pending_handover.append(
                    payload
                )

            # ------------------------------------------------
            # ALERTES IOT
            # ------------------------------------------------

            elif (
                topic.startswith("iot/sensors/")
                and topic.endswith("/alert")
            ):

                sensor_id = str(
                    payload.get("sensor_id")
                    or topic.split("/")[2]
                )

                alert_item = dict(payload)

                alert_id = payload.get("id_alerte")

                if not alert_id:

                    timestamp = payload.get(
                        "timestamp",
                        payload.get(
                            "t",
                            payload.get("ts_unix")
                        )
                    )

                    if timestamp is not None:

                        alert_id = (
                            f"{sensor_id}-{timestamp}"
                        )

                if self._is_duplicate_alert(alert_id):

                    if self.name == config.MASTER_DRONE:

                        self._repeat_alert_ack(
                            alert_id,
                            sensor_id
                        )

                    return

                alert_item["id_alerte"] = alert_id
                alert_item["drone"] = sensor_id
                alert_item["sensor_id"] = sensor_id
                alert_item["source_kind"] = "iot"
                alert_item["position_source"] = "sensor"

                if "detections" not in alert_item:

                    label = str(
                        payload.get("event")
                        or payload.get("message")
                        or "iot_alert"
                    )

                    alert_item["detections"] = [{
                        "label": label,
                        "conf": 1.0,
                    }]

                self.pending_alerts.append(
                    alert_item
                )

    # ========================================================
    # PUBLICATION MQTT CENTRALISEE AVEC SIMULATION 5G
    # ========================================================

    def _repeat_alert_ack(self, alert_id, receiver):

        self.publish_confirmation({
            "id_alerte": alert_id,
            "receiver": receiver,
            "confirmation_type": "ACK_RECEPTION"
        })

    # ========================================================
    # SAUVEGARDE TEMPORAIRE DES OBSERVATIONS
    # ========================================================

    def _buffer_observation(self, flux, payload, pending_peers=None):

        if not config.ENABLE_OBSERVATION_BUFFER:
            return

        if flux not in (
            "objects",
            "detections",
            "alert",
            "mission_result"
        ):
            return

        # Un destinataire peut manquer une observation sans bloquer les autres.
        if pending_peers is None:
            pending_peers = self.peer_names
        pending_peers = set(pending_peers).intersection(self.peer_names)
        if not pending_peers:
            return

        # Conversion des types NumPy avant sauvegarde

        try:

            clean_payload = json.loads(
                json.dumps(
                    payload,
                    default=json_converter,
                    allow_nan=False
                )
            )

        except (TypeError, ValueError) as exc:

            print(
                f"[{self.name}][MQTT] "
                f"Erreur buffer [{flux}] : {exc}"
            )

            return

        with self.lock:

            self._sequence += 1

            self.observation_buffer.append({

                "id": f"{self._session}-{self._sequence}",

                "flux": flux,

                "payload": clean_payload,

                "saved_at": time.time(),

                # Information interne, non transmise dans les messages MQTT.
                "pending_peers": pending_peers
            })

    # ========================================================
    # MISE A JOUR DE LA LIAISON 5G
    # ========================================================

    def update_link(self, sim_t):

        desired = "NORMAL"

        if (
            config.ENABLE_ADAPTIVE_5G
            and config.ENABLE_5G_SIM
        ):

            desired = config.G5_INITIAL_LINK_STATE

            for drone, start, end, state in config.G5_FAULT_WINDOWS:

                if (
                    drone in (self.name, "ALL")
                    and start <= sim_t < end
                ):

                    desired = state

        if desired not in config.G5_LINK_PROFILES:

            desired = "NORMAL"

        with self.lock:

            if desired != "NORMAL":

                self.link_state = desired
                self._recovery_since = None

            elif self.link_state != "NORMAL":

                if self._recovery_since is None:

                    self._recovery_since = sim_t
                    self.link_state = "DEGRADED"

                if (
                    sim_t - self._recovery_since
                    >= config.G5_RECOVERY_HOLD_S
                ):

                    self.link_state = "NORMAL"
                    self._recovery_since = None

            if self.link_state == "LOST":

                self._needs_resync.update(self.peer_names)

        return self.link_state

    # ========================================================
    # ADAPTATION DES INTERVALLES DE PUBLICATION
    # ========================================================

    def _interval(self, flux, normal):

        if (
            config.ENABLE_ADAPTIVE_5G
            and self.link_state == "DEGRADED"
            and flux not in config.G5_CRITICAL_TOPICS
        ):

            return max(
                normal,
                config.G5_DEGRADED_PUBLISH_INTERVALS.get(
                    flux,
                    normal
                )
            )

        return normal

    # ========================================================
    # PUBLICATION AVEC GESTION DU BUFFER
    # ========================================================


    def _publish(self, flux, topic, payload):

        # Les messages cibles ne sont pas a rejouer vers les autres drones.
        receiver = payload.get("receiver")
        recipients = (
            set(self.peer_names)
            if receiver in (None, "ALL")
            else {peer for peer in self.peer_names if peer == receiver}
        )

        unavailable = {
            peer for peer in recipients
            if self.get_peer_connection_state(peer) != "CONNECTED"
        }

        # Un message MQTT partage reste envoye aux drones disponibles.
        success = self._publish_live(flux, topic, payload)

        # Si la publication echoue, tous ses destinataires sont concernes.
        pending = unavailable if success else recipients

        if pending:
            self._buffer_observation(flux, payload, pending)

        return success

    # ========================================================
    # PUBLICATION DE L'ETAT DE SANTE
    # ========================================================

    def publish_health(self, sim_t, health, force=False):

        if (
            not force
            and sim_t - self._last_health_pub
            < config.HEALTH_PUBLISH_INTERVAL_S
        ):
            return False

        self._last_health_pub = sim_t

        return self._publish(

            "health",

            config.MQTT_TOPICS["health"].format(
                drone=self.name
            ),

            {
                **health,
                "t": float(sim_t)
            }
        )

    def get_peer_health(self):

        with self.lock:

            return {
                name: dict(
                    item,
                    stale=(
                        time.monotonic()
                        - item["received_at"]
                        > config.HEALTH_TIMEOUT_S
                    )
                )

                for name, item in self.peer_health.items()
            }

    # ========================================================
    # PUBLICATION MQTT DIRECTE
    # ========================================================

    def _publish_live(self, flux, topic, payload):

        if self.client is None or not self.connected:
            return False

        g5_info = simuler_liaison_5g(
            flux,
            self.link_state
        )

        with self.lock:

            self.last_5g_info = g5_info

            self.stats["attempted"] += 1

            if not g5_info["delivered"]:

                self.stats["lost"] += 1

                print(
                    f"[{self.name}][5G] "
                    f"Paquet perdu : {flux}"
                )

                return False

            if g5_info["status"] == "DEGRADED":

                self.stats["degraded"] += 1

        data = dict(payload)

        data["sender"] = self.name
        data["drone"] = self.name
        data["role"] = self.role

        data.setdefault("zone", self.zone)

        data["ts_unix"] = time.time()

        data["g5"] = g5_info

        qos = config.MQTT_TOPIC_QOS.get(
            flux, 0
        )

        try:

            # Conversion JSON compatible avec les types NumPy

            json_data = json.dumps(
                data,
                default=json_converter,
                allow_nan=False
            )

            result = self.client.publish(
                topic,
                json_data,
                qos=qos,
                retain=False
            )

            success = (
                result.rc == mqtt.MQTT_ERR_SUCCESS
            )

            with self.lock:

                if success:

                    self.stats["published"] += 1

                else:

                    self.stats["publish_errors"] += 1

            return success

        except Exception as exc:

            with self.lock:

                self.stats["publish_errors"] += 1

            print(
                f"[{self.name}][MQTT] "
                f"Erreur publication [{flux}] : {exc}"
            )

            return False

    # ========================================================
    # PUBLICATION DE LA TELEMETRIE
    # ========================================================

    def publish_telemetry(
        self,
        sim_t: float,
        pos: np.ndarray,
        wp_index: int,
        mission_state="PATROL",
        safety_state="NORMAL",
        mission_id=None
    ):

        if (
            sim_t - self.last_pub_t
            < self._interval(
                "telemetry",
                config.MQTT_PUBLISH_INTERVAL_S
            )
        ):
            return False

        self.last_pub_t = sim_t

        payload = {

            "t": float(sim_t),

            "wp": int(wp_index),

            "pos": [
                round(float(v), 3)
                for v in pos
            ],

            "mission_state": mission_state,

            "safety_state": safety_state,

            "mission_id": mission_id,
        }

        topic = config.MQTT_TOPICS[
            "telemetry"
        ].format(drone=self.name)

        return self._publish(
            "telemetry",
            topic,
            payload
        )

    # ========================================================
    # PUBLICATION DES DETECTIONS YOLO
    # ========================================================

    def publish_detections(
        self,
        sim_t: float,
        pos: np.ndarray,
        detections: list
    ):

        if (
            sim_t - self._last_detection_pub
            < self._interval("detections", 0.0)
        ):
            return False

        self._last_detection_pub = sim_t

        payload = {

            "t": float(sim_t),

            "pos": [
                round(float(v), 3)
                for v in pos
            ],

            "detections": detections,

            "detection_count": len(detections),
        }

        topic = config.MQTT_TOPICS[
            "detections"
        ].format(drone=self.name)

        return self._publish(
            "detections",
            topic,
            payload
        )

    # ========================================================
    # PUBLICATION DES OBJETS SUIVIS
    # ========================================================

    def publish_objects(
        self,
        sim_t,
        objects,
        risks=None
    ):

        if (
            sim_t - self.last_objects_pub_t
            < self._interval(
                "objects",
                config.OBJECT_PUBLISH_INTERVAL_S
            )
        ):
            return False

        self.last_objects_pub_t = sim_t

        payload = {

            "t": float(sim_t),

            "objects": objects,

            "risks": (
                risks
                if risks is not None
                else []
            ),

            "object_count": len(objects),
        }

        topic = config.MQTT_TOPICS[
            "objects"
        ].format(drone=self.name)

        return self._publish(
            "objects",
            topic,
            payload
        )

    # ========================================================
    # PUBLICATION DES MESSAGES DE PRESENCE
    # ========================================================

    def publish_heartbeat(
        self,
        sim_t,
        mission_state="PATROL",
        mission_id=None
    ):

        if (
            sim_t - self.last_heartbeat_t
            < config.HEARTBEAT_INTERVAL_S
        ):
            return False

        self.last_heartbeat_t = sim_t

        self.update_link(sim_t)

        self._recover_link(
            sim_t,
            mission_state,
            mission_id
        )

        payload = {

            "t": float(sim_t),

            "mission_state": mission_state,

            "mission_id": mission_id,

            "alive": True,
        }

        topic = config.MQTT_TOPICS[
            "heartbeat"
        ].format(drone=self.name)

        return self._publish(
            "heartbeat",
            topic,
            payload
        )

    # ========================================================
    # PUBLICATION D'UNE ALERTE
    # ========================================================

    def publish_alert(self, alert):

        payload = dict(alert)

        payload.setdefault(
            "source", self.name
        )

        payload.setdefault(
            "timestamp", time.time()
        )

        return self._publish(
            "alert",
            config.MQTT_TOPICS["alert"],
            payload
        )

    # ========================================================
    # PUBLICATION D'UNE CONFIRMATION
    # ========================================================

    def publish_confirmation(self, confirmation):

        payload = dict(confirmation)

        payload.setdefault(
            "confirmateur", self.name
        )

        payload.setdefault(
            "timestamp", time.time()
        )

        payload.setdefault(
            "confirmation_type",
            "ACK_RECEPTION"
        )

        return self._publish(
            "confirmation",
            config.MQTT_TOPICS["confirmation"],
            payload
        )

    # ========================================================
    # ENVOI D'UNE COMMANDE DE MISSION
    # ========================================================

    def publish_mission_command(
        self,
        receiver,
        mission
    ):

        # Seul le maitre attribue les missions distantes

        if self.name != config.MASTER_DRONE:
            return False

        if receiver not in config.SLAVE_DRONES:
            return False

        payload = dict(mission)

        command = payload.get("command")

        if command not in config.MISSION_TYPES:
            return False

        if not payload.get("mission_id"):
            return False

        payload["receiver"] = receiver

        payload.setdefault(
            "priority",
            config.MISSION_PRIORITIES.get(
                command, 1
            )
        )

        payload.setdefault(
            "timeout",
            config.MISSION_TIMEOUTS.get(
                command,
                config.MISSION_DEFAULT_TIMEOUT_S
            )
        )

        payload.setdefault(
            "timestamp", time.time()
        )

        topic = config.MQTT_TOPICS[
            "mission_command"
        ].format(drone=receiver)

        success = self._publish(
            "mission_command",
            topic,
            payload
        )

        if success:

            print(
                f"[{self.name}][MISSION] "
                f"{command} -> {receiver} | "
                f"ID={payload['mission_id']}"
            )

        return success

    # ========================================================
    # PUBLICATION DE L'ETAT D'UNE MISSION
    # ========================================================

    def publish_mission_status(
        self,
        sim_t,
        status,
        force=False
    ):

        if not force:

            if (
                sim_t - self.last_mission_status_t
                < config.MISSION_STATUS_INTERVAL_S
            ):
                return False

        self.last_mission_status_t = sim_t

        payload = dict(status)

        payload["t"] = float(sim_t)

        payload.setdefault(
            "receiver",
            config.MASTER_DRONE
        )

        topic = config.MQTT_TOPICS[
            "mission_status"
        ].format(drone=self.name)

        return self._publish(
            "mission_status",
            topic,
            payload
        )

    # ========================================================
    # PUBLICATION DU RESULTAT D'UNE MISSION
    # ========================================================

    def publish_mission_result(
        self,
        sim_t,
        result
    ):

        payload = dict(result)

        payload["t"] = float(sim_t)

        payload.setdefault(
            "receiver",
            config.MASTER_DRONE
        )

        payload.setdefault(
            "timestamp", time.time()
        )

        topic = config.MQTT_TOPICS[
            "mission_result"
        ].format(drone=self.name)

        return self._publish(
            "mission_result",
            topic,
            payload
        )

    # ========================================================
    # PUBLICATION D'UN TRANSFERT DE SURVEILLANCE
    # ========================================================

    def publish_handover(
        self,
        sim_t,
        handover
    ):

        payload = dict(handover)

        payload["t"] = float(sim_t)

        payload.setdefault(
            "timestamp", time.time()
        )

        return self._publish(
            "handover",
            config.MQTT_TOPICS["handover"],
            payload
        )

    # ========================================================
    # RECUPERATION APRES UNE COUPURE RESEAU
    # ========================================================


    def _recover_link(self, sim_t, mission_state, mission_id):

        # Expiration du buffer independamment de l'etat de la connexion.
        with self.lock:
            now = time.time()
            while (
                self.observation_buffer
                and now - self.observation_buffer[0]["saved_at"]
                > config.OBSERVATION_BUFFER_TTL_S
            ):
                self.observation_buffer.popleft()

        for peer in self.peer_names:
            state = self.get_peer_connection_state(peer)

            with self.lock:
                previous = self._peer_state_before[peer]
                self._peer_state_before[peer] = state

                if state != "CONNECTED":
                    self._needs_resync.add(peer)

                needs_resync = peer in self._needs_resync

            if previous != state:
                print(f"[{self.name}][MQTT] {peer}: {previous} -> {state}")

            # Une coupure avec un esclave ne bloque pas l'autre.
            if state != "CONNECTED":
                continue

            if needs_resync:
                if config.ENABLE_MISSION_RESYNCHRONIZATION:
                    if not self.publish_resync(
                        peer,
                        {
                            "t": float(sim_t),
                            "mission_state": mission_state,
                            "mission_id": mission_id,
                        },
                    ):
                        continue

                with self.lock:
                    self._needs_resync.discard(peer)

            if (
                self.link_state != "NORMAL"
                or sim_t - self._last_replay_t[peer]
                < config.G5_REPLAY_INTERVAL_S
            ):
                continue

            with self.lock:
                batch = [
                    {k: v for k, v in item.items() if k != "pending_peers"}
                    for item in self.observation_buffer
                    if peer in item["pending_peers"]
                ][:config.OBSERVATION_REPLAY_BATCH_SIZE]

            if not batch:
                continue

            self._last_replay_t[peer] = sim_t

            if self._publish_live(
                "observation_replay",
                config.MQTT_TOPICS["observation_replay"].format(drone=self.name),
                {
                    "t": float(sim_t),
                    "receiver": peer,
                    "observations": batch,
                },
            ):
                ids = {item["id"] for item in batch}
                with self.lock:
                    # Ne retirer que le destinataire effectivement traite.
                    for item in self.observation_buffer:
                        if item["id"] in ids:
                            item["pending_peers"].discard(peer)

                    self.observation_buffer = deque(
                        (
                            item for item in self.observation_buffer
                            if item["pending_peers"]
                        ),
                        maxlen=config.OBSERVATION_BUFFER_MAX_ITEMS,
                    )

    # ========================================================
    # RESYNCHRONISATION DES MISSIONS
    # ========================================================

    def publish_resync(self, receiver, payload):

        if receiver not in self.peer_names:
            return False

        return self._publish(

            "resync",

            config.MQTT_TOPICS["resync"].format(
                drone=receiver
            ),

            {
                **payload,
                "receiver": receiver
            }
        )

    # ========================================================
    # DEMANDE D'ASSISTANCE
    # ========================================================

    def publish_assistance(self, payload):

        return self._publish(
            "assistance",
            config.MQTT_TOPICS["assistance"],
            payload
        )

    # ========================================================
    # VERIFICATION CROISEE
    # ========================================================

    def publish_cross_check(self, payload):

        return self._publish(
            "cross_check",
            config.MQTT_TOPICS["cross_check"],
            payload
        )

    def pop_resync(self):

        return self._pop_queue(
            self.pending_resync
        )

    def pop_observation_replay(self):

        return self._pop_queue(
            self.pending_replay
        )

    def pop_assistance(self):

        return self._pop_queue(
            self.pending_assistance
        )

    def pop_cross_check(self):

        return self._pop_queue(
            self.pending_cross_check
        )

    # ========================================================
    # RECUPERATION DES DETECTIONS DISTANTES
    # ========================================================

    def get_peer_detections(self, sim_t=None):

        with self.lock:

            return [

                dict(
                    det,
                    received_from=sender
                )

                for sender, payload
                in self.peer_detections.items()

                if (
                    sim_t is None
                    or 0 <= sim_t - payload.get("t", sim_t)
                    <= config.CROSS_CHECK_MAX_OBSERVATION_AGE_S
                )

                for det in payload.get("detections", [])
            ]

    # ========================================================
    # RECUPERATION DES OBJETS DISTANTS
    # ========================================================

    def get_peer_objects(self, sim_t):

        objects = []

        with self.lock:

            for sender, payload in self.peer_objects.items():

                for obj in payload.get("objects", []):

                    try:

                        last_seen = float(
                            obj.get(
                                "last_seen",
                                payload.get("t", sim_t)
                            )
                        )

                    except (TypeError, ValueError):
                        continue

                    age = sim_t - last_seen

                    if not (
                        0 <= age
                        <= config.OBJECT_TRACK_TIMEOUT_S
                    ):
                        continue

                    item = dict(obj)

                    item["received_from"] = sender

                    item["observation_source"] = (
                        "REMOTE"
                    )

                    objects.append(item)

        return objects

    # ========================================================
    # RECUPERATION DES RISQUES DISTANTS
    # ========================================================

    def get_peer_risks(self, sim_t):

        risks = []

        with self.lock:

            for sender, payload in self.peer_objects.items():

                for risk in payload.get("risks", []):

                    try:

                        last_seen = float(
                            risk.get(
                                "last_seen",
                                payload.get("t", sim_t)
                            )
                        )

                    except (TypeError, ValueError):
                        continue

                    age = sim_t - last_seen

                    if not (
                        0 <= age
                        <= config.OBJECT_TRACK_TIMEOUT_S
                    ):
                        continue

                    item = dict(risk)

                    item["received_from"] = sender

                    risks.append(item)

        return risks

    # ========================================================
    # ETAT DE LA COMMUNICATION INTER-DRONES
    # ========================================================


    def get_peer_connection_state(self, peer_name):

        if peer_name not in self.peer_names:
            return "UNKNOWN"

        with self.lock:
            if not self.connected or self.link_state == "LOST":
                return "LOST"

            last_seen = self.peer_last_seen.get(peer_name)
            remote_state = self.peer_link_states.get(peer_name, "NORMAL")
            local_state = self.link_state

        if last_seen is None:
            return "UNKNOWN"

        age = time.monotonic() - last_seen

        if age >= config.COMMUNICATION_LOST_TIMEOUT_S or remote_state == "LOST":
            return "LOST"

        if (
            age >= config.COMMUNICATION_DEGRADED_TIMEOUT_S
            or remote_state == "DEGRADED"
            or local_state == "DEGRADED"
        ):
            return "DEGRADED"

        return "CONNECTED"

    def get_peer_connection_states(self):
        """Etat de la communication avec chaque autre drone."""
        return {
            peer: self.get_peer_connection_state(peer)
            for peer in self.peer_names
        }

    # ========================================================
    # RECUPERATION DES MESSAGES EN ATTENTE
    # ========================================================

    def _pop_queue(self, queue):

        with self.lock:

            messages = list(queue)

            queue.clear()

        return messages

    def pop_alerts(self):

        return self._pop_queue(
            self.pending_alerts
        )

    def pop_confirmations(self):

        return self._pop_queue(
            self.pending_confirmations
        )

    def pop_mission_commands(self):

        return self._pop_queue(
            self.pending_mission_commands
        )

    def pop_mission_status(self):

        return self._pop_queue(
            self.pending_mission_status
        )

    def pop_mission_results(self):

        return self._pop_queue(
            self.pending_mission_results
        )

    def pop_handover(self):

        return self._pop_queue(
            self.pending_handover
        )

    # ========================================================
    # RECUPERATION DE LA TELEMETRIE DISTANTE
    # ========================================================

    def get_peer_telemetry(self):

        with self.lock:

            return {

                name: dict(payload)

                for name, payload
                in self.peer_telemetry.items()
            }

    # ========================================================
    # STATISTIQUES DE COMMUNICATION
    # ========================================================

    def get_communication_stats(self):

        with self.lock:

            stats = dict(self.stats)

            stats["connected"] = self.connected

            stats["link_state"] = self.link_state
            stats["peer_connection_states"] = self.get_peer_connection_states()
            stats["buffered_by_peer"] = {
                peer: sum(
                    peer in item["pending_peers"]
                    for item in self.observation_buffer
                )
                for peer in self.peer_names
            }

            stats["buffered_observations"] = len(
                self.observation_buffer
            )

            stats["pending_replay"] = len(
                self.pending_replay
            )

            stats["last_5g_info"] = dict(
                self.last_5g_info
            )

        attempted = stats["attempted"]

        stats["loss_rate_percent"] = (

            100.0 * stats["lost"] / attempted

            if attempted > 0

            else 0.0
        )

        return stats

    # ========================================================
    # DECONNEXION
    # ========================================================

    def disconnect(self):

        if self.client is not None:

            try:

                self.client.disconnect()
                self.client.loop_stop()

            except Exception:
                pass

        self.client = None
        self.connected = False
