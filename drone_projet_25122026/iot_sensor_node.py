
# iot_sensor_node.py
# Capteur IoT du portail et communication 5G URLLC

import json
import time
import uuid
import threading

import config

from communication import simuler_liaison_5g

try:
    import paho.mqtt.client as mqtt
    HAS_MQTT = True
except ImportError:
    mqtt = None
    HAS_MQTT = False


# ==========================================================
# CONFIGURATION DU CAPTEUR
# ==========================================================

SENSOR_ID = "parking_meter_gate"

SENSOR_POS = [48.0, -1.0, 3.6]

ALERT_TOPIC = f"iot/sensors/{SENSOR_ID}/alert"

STATUS_TOPIC = f"iot/sensors/{SENSOR_ID}/status"

CONFIRMATION_TOPIC = "mission/confirmation"

STATUS_INTERVAL_S = float(getattr(config, 'IOT_STATUS_INTERVAL_S', 2.0))

AUTO_INTERVAL_S = float(getattr(config, 'IOT_AUTO_INTERVAL_S', 15.0))

ENABLE_AUTOMATIC_ALERTS = bool(getattr(config, 'ENABLE_AUTOMATIC_IOT_ALERTS', True))

ACK_TIMEOUT_S = float(getattr(config, 'IOT_ACK_TIMEOUT_S', 2.0))

MAX_RETRIES = int(getattr(config, 'IOT_MAX_RETRIES', 3))
MAX_PENDING_ALERTS = int(getattr(config, 'IOT_MAX_PENDING_ALERTS', 100))


# ==========================================================
# CLASSE DU CAPTEUR IOT
# ==========================================================

class IoTSensorNode:

    def __init__(self):

        self.sensor_id = SENSOR_ID

        self.position = SENSOR_POS.copy()

        self.client = None
        self.connected = False

        self.state = "NORMAL"

        self.pending_alerts = {}

        self.lock = threading.Lock()

        self.last_status_t = -float("inf")
        self.last_alert_t = -float("inf")

        self.alert_count = 0
        self.confirmation_count = 0
        self.packet_loss_count = 0
        self.retry_count = 0
        self.expired_alert_count = 0
        self.queue_overflow_count = 0
        self.publish_error_count = 0
        self.sim_attempt_count = 0
        self.published_count = 0
        self.started_monotonic = time.monotonic()
        self.link_state = "NORMAL"
        self._recovery_since = None
        self._communication_warning = False

        self.last_5g_info = {
            "slice": "URLLC",
            "latency_ms": 0.0,
            "status": "INIT",
        }

    # ======================================================
    # CONNEXION MQTT
    # ======================================================

    def connect(self):

        if not config.ENABLE_MQTT:
            return False

        if not config.ENABLE_IOT_INTEGRATION:
            return False

        if not HAS_MQTT:

            print(
                f"[IoT:{self.sensor_id}] "
                "paho-mqtt non installe."
            )

            return False

        try:

            try:

                self.client = mqtt.Client(
                    callback_api_version=(
                        mqtt.CallbackAPIVersion.VERSION2
                    ),
                    client_id=f"iot_node_{self.sensor_id}"
                )

            except AttributeError:

                self.client = mqtt.Client(
                    client_id=f"iot_node_{self.sensor_id}"
                )

            self.client.on_connect = self._on_connect

            self.client.on_disconnect = (
                self._on_disconnect
            )

            self.client.on_message = self._on_message

            self.client.connect_async(
                config.MQTT_BROKER,
                config.MQTT_PORT,
                keepalive=config.MQTT_KEEPALIVE_S
            )

            self.client.loop_start()

            return True

        except Exception as exc:

            print(
                f"[IoT:{self.sensor_id}] "
                f"Erreur MQTT : {exc}"
            )

            return False

    # ======================================================
    # CALLBACK DE CONNEXION
    # ======================================================

    def _on_connect(
        self,
        client,
        userdata,
        flags,
        rc,
        properties=None
    ):

        rc_code = getattr(rc, "value", rc)

        self.connected = rc_code == 0

        if self.connected:

            client.subscribe(
                CONFIRMATION_TOPIC,
                qos=1
            )

            print(
                f"[IoT:{self.sensor_id}] "
                "Connecte au broker MQTT."
            )

    # ======================================================
    # CALLBACK DE DECONNEXION
    # ======================================================

    def _on_disconnect(
        self,
        client,
        userdata,
        *args
    ):

        self.connected = False
        with self.lock:
            self.state = "COMMUNICATION_WARNING"
        print(
            f"[IoT:{self.sensor_id}] "
            "Connexion MQTT interrompue."
        )

    # ======================================================
    # RECEPTION DES CONFIRMATIONS DU MAITRE
    # ======================================================

    def _on_message(
        self,
        client,
        userdata,
        msg
    ):

        if self.link_state == "LOST" or msg.topic != CONFIRMATION_TOPIC:
            return

        try:

            payload = json.loads(
                msg.payload.decode("utf-8")
            )

        except Exception:

            return

        if not isinstance(payload, dict):
            return

        sender = payload.get("confirmateur")

        # Seule la confirmation du maitre
        # valide la reception de l'alerte IoT.

        if sender != config.MASTER_DRONE:
            return

        if payload.get("confirmation_type") != "ACK_RECEPTION":
            return
        if payload.get("receiver") not in (None, self.sensor_id):
            return

        alert_id = payload.get("id_alerte")

        if not alert_id:
            return

        with self.lock:

            alert = self.pending_alerts.pop(
                alert_id,
                None
            )

            if alert is None:
                return

            self.confirmation_count += 1
            self._communication_warning = False
            self.state = "WAITING_CONFIRMATION" if self.pending_alerts else "NORMAL"

        delay = (
            time.monotonic()
            - alert["created_monotonic"]
        )

        print(
            f"[IoT:{self.sensor_id}] "
            f"Alerte {alert_id} recue par {sender} | "
            f"Delai ACK={delay:.3f}s"
        )

    # ======================================================
    # TRANSMISSION MQTT AVEC SIMULATION 5G
    # ======================================================

    def update_link(self, now=None):
        """Horloge propre au capteur, indépendante du temps Webots.

        IOT_G5_FAULT_WINDOWS : liste optionnelle de tuples
        (debut_s, fin_s, NORMAL/DEGRADED/LOST), en secondes depuis
        le lancement du capteur.
        """
        now = time.monotonic() if now is None else now
        desired = "NORMAL"
        if getattr(config, "ENABLE_ADAPTIVE_5G", False) and config.ENABLE_5G_SIM:
            desired = getattr(config, "IOT_G5_INITIAL_LINK_STATE", "NORMAL")
            elapsed = now - self.started_monotonic
            for start, end, state in getattr(config, "IOT_G5_FAULT_WINDOWS", []):
                if start <= elapsed < end:
                    desired = state
        if desired not in config.G5_LINK_PROFILES:
            desired = "NORMAL"
        previous = self.link_state
        if desired != "NORMAL":
            self.link_state = desired
            self._recovery_since = None
        elif self.link_state != "NORMAL":
            if self._recovery_since is None:
                self._recovery_since = now
                self.link_state = "DEGRADED"
            if now - self._recovery_since >= config.G5_RECOVERY_HOLD_S:
                self.link_state = "NORMAL"
                self._recovery_since = None
        if previous != self.link_state:
            print(f"[IoT:{self.sensor_id}][5G] {previous} -> {self.link_state}")
        return self.link_state

    def _refresh_state(self):
        # Appel sous self.lock.
        if not self.connected or self.link_state == "LOST" or self._communication_warning:
            self.state = "COMMUNICATION_WARNING"
        elif self.pending_alerts:
            self.state = "WAITING_CONFIRMATION"
        else:
            self.state = "NORMAL"

    def _publish(
        self,
        topic,
        payload,
        flux="iot_alert",
        qos=1
    ):

        if not self.connected or self.client is None:

            return False

        g5_info = simuler_liaison_5g(flux, self.link_state)

        self.last_5g_info = g5_info
        self.sim_attempt_count += 1

        # Application du delai 5G simule

        latency_s = max(
            0.0,
            g5_info.get("latency_ms", 0.0) / 1000.0
        )

        time.sleep(latency_s)

        if not g5_info.get("delivered", True):

            self.packet_loss_count += 1

            print(
                f"[IoT:{self.sensor_id}][5G] "
                "Paquet perdu."
            )

            return False

        message = dict(payload)

        message["g5"] = g5_info
        # Horodatage transmission distinct de la date de l'événement.
        message["ts_unix"] = time.time()
        try:

            result = self.client.publish(
                topic,
                json.dumps(message, allow_nan=False),
                qos=qos,
                retain=False
            )
            ok = result.rc == mqtt.MQTT_ERR_SUCCESS
            if ok:
                self.published_count += 1
            else:
                self.publish_error_count += 1
            return ok

        except Exception as exc:
            self.publish_error_count += 1
            print(
                f"[IoT:{self.sensor_id}] "
                f"Erreur publication : {exc}"
            )

            return False

    # ======================================================
    # PUBLICATION PERIODIQUE DE L'ETAT DU CAPTEUR
    # ======================================================

    def publish_status(self):

        now = time.monotonic()

        interval = STATUS_INTERVAL_S
        if self.link_state == "DEGRADED":
            interval = max(interval, float(getattr(config, "IOT_DEGRADED_STATUS_INTERVAL_S", 4.0)))
        if now - self.last_status_t < interval:
            return

        self.last_status_t = now

        with self.lock:
            self._refresh_state()

            payload = {
                "sensor_id": self.sensor_id,

                "source_kind": "iot",

                "event": "sensor_status",

                "state": self.state,

                "pos": self.position,

                "timestamp": time.time(),

                "alert_count": self.alert_count,

                "confirmation_count": (
                    self.confirmation_count
                ),

                "pending_alerts": len(
                    self.pending_alerts
                ),

                "packet_loss_count": self.packet_loss_count,
                "retry_count": self.retry_count,
                "expired_alert_count": self.expired_alert_count,
                "queue_overflow_count": self.queue_overflow_count,
                "publish_error_count": self.publish_error_count,
                "sim_attempt_count": self.sim_attempt_count,
                "published_count": self.published_count,
                "link_state": self.link_state,
                "uptime_s": round(now - self.started_monotonic, 2),
            }

        self._publish(
            STATUS_TOPIC,
            payload,
            flux="telemetry",
            qos=0
        )

    # ======================================================
    # CREATION D'UNE ALERTE IOT
    # ======================================================

    def create_alert(
        self,
        event="gate_proximity_alert",
        message="Presence detectee pres du portail",
        object_id=None
    ):

        alert_id = (
            f"{self.sensor_id}-"
            f"{uuid.uuid4().hex[:12]}"
        )

        observation_point = (
            config.IOT_OBSERVATION_POINTS.get(
                self.sensor_id
            )
        )

        event_time = time.time()
        payload = {
            "id_alerte": alert_id,

            "sensor_id": self.sensor_id,

            "source": self.sensor_id,

            "source_kind": "iot",

            "receiver": config.MASTER_DRONE,

            "event": event,

            "message": message,

            "alerte": message,

            "pos": self.position.copy(),

            # Coordonnees du capteur, et non de la cible.
            "position_source": "sensor",

            "observation_point": observation_point,

            # Une identité explicite est requise pour une fusion par objet.
            # L'événement automatique de proximité ne fournit aucune identité.
            "object_id": str(object_id) if object_id is not None else None,
            "object_association": "SIMULATED_EXPLICIT" if object_id is not None else "CONTEXT_ONLY",

            "zone": "autorisee",

            "risk_level": "VIGILANCE",

            "recommended_action": (
                config.IOT_DEFAULT_MISSION
            ),

            "requested_drone": config.SLAVE_DRONE,

            "visual_confirmed": False,

            "simulated_event": True,

            "timestamp": event_time,

            # Compatibilite avec le format existant, horloge UNIX.
            "t": event_time,
            "time_base": "UNIX",
        }

        return payload

    # ======================================================
    # GENERATION ET PUBLICATION D'UNE ALERTE
    # ======================================================

    def publish_alert(
        self,
        event="gate_proximity_alert",
        message="Presence detectee pres du portail",
        object_id=None
    ):

        now = time.monotonic()

        if (
            now - self.last_alert_t
            < config.IOT_ALERT_DEDUP_S
        ):

            return None

        payload = self.create_alert(
            event,
            message,
            object_id
        )

        alert_id = payload["id_alerte"]

        with self.lock:
            if len(self.pending_alerts) >= MAX_PENDING_ALERTS:
                self.queue_overflow_count += 1
                self._communication_warning = True
                self._refresh_state()
                return None

            self.pending_alerts[alert_id] = {
                "payload": payload,

                "created_monotonic": now,

                "last_send_t": -float("inf"),

                "retries": 0,
                "attempted": False,
            }

            self.alert_count += 1
            self._refresh_state()

        self.last_alert_t = now

        # Une alerte non envoyee reste en file jusqu'à la reprise
        # du lien ou jusqu'à son expiration.
        if self.connected and self.link_state != "LOST":
            self._send_pending(alert_id, now)
        else:
            print(f"[IoT:{self.sensor_id}] Alerte mise en attente | ID={alert_id}")

        return alert_id

    # ======================================================
    # RETRANSMISSION DES ALERTES NON CONFIRMEES
    # ======================================================

    def _send_pending(self, alert_id, now):
        with self.lock:
            record = self.pending_alerts.get(alert_id)
            if record is None or not self.connected or self.link_state == "LOST":
                return False
            if record["attempted"]:
                if record["retries"] >= MAX_RETRIES:
                    return False
                record["retries"] += 1
                self.retry_count += 1
            record["attempted"] = True
            record["last_send_t"] = now
            payload = dict(record["payload"])
            retries = record["retries"]
        payload["retry_number"] = retries
        ok = self._publish(ALERT_TOPIC, payload, flux="iot_alert", qos=1)
        if ok:
            print(f"[IoT:{self.sensor_id}] Envoi alerte | ID={alert_id} | reprise={retries}")
        return ok

    def check_pending_alerts(self):
        now = time.monotonic()
        ttl = float(getattr(config, "IOT_ALERT_TIMEOUT_S", 10.0))
        due = []
        with self.lock:
            for alert_id, record in list(self.pending_alerts.items()):
                age = now - record["created_monotonic"]
                elapsed = now - record["last_send_t"]
                exhausted = (record["attempted"] and record["retries"] >= MAX_RETRIES
                             and elapsed >= ACK_TIMEOUT_S)
                # Retirer une alerte obsolete meme si le reseau est coupe.
                if age >= ttl or exhausted:
                    del self.pending_alerts[alert_id]
                    self.expired_alert_count += 1
                    self._communication_warning = True
                    print(f"[IoT:{self.sensor_id}] Alerte non confirmee/expiree : {alert_id}")
                    continue
                if self.connected and self.link_state != "LOST" and elapsed >= ACK_TIMEOUT_S:
                    due.append(alert_id)
            self._refresh_state()
        for alert_id in due:
            self._send_pending(alert_id, now)

    # ======================================================
    # SIMULATION D'UN EVENEMENT AU PORTAIL
    # ======================================================

    def simulate_gate_event(self):

        self.publish_alert(
            event="gate_proximity_alert",

            message=(
                "Presence simulee detectee "
                "pres du portail"
            )
        )

    # ======================================================
    # BOUCLE PRINCIPALE DU CAPTEUR
    # ======================================================

    def run(self):

        if not self.connect():
            return

        last_auto_event_t = time.monotonic()

        try:

            while True:

                now = time.monotonic()

                self.update_link(now)

                # Les événements et leur durée de validité sont indépendants
                # de la disponibilité du broker.
                self.check_pending_alerts()
                if self.connected:
                    self.publish_status()

                if ENABLE_AUTOMATIC_ALERTS and now - last_auto_event_t >= AUTO_INTERVAL_S:
                    last_auto_event_t = now
                    self.simulate_gate_event()

                time.sleep(0.1)

        except KeyboardInterrupt:

            print(
                f"\n[IoT:{self.sensor_id}] "
                "Arret demande."
            )

        finally:

            self.disconnect()

    # ======================================================
    # DECONNEXION
    # ======================================================

    def disconnect(self):

        if self.client is not None:

            try:

                self.client.disconnect()

                self.client.loop_stop()

            except Exception:

                pass

        self.client = None

        self.connected = False


def main():

    sensor = IoTSensorNode()

    sensor.run()


if __name__ == "__main__":

    main()
