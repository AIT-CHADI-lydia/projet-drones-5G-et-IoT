# communication.py — Gestion MQTT (télémétrie et alertes de détection)

import json
import numpy as np
import config

try:
    import paho.mqtt.client as mqtt
    HAS_MQTT = True
except ImportError:
    mqtt = None
    HAS_MQTT = False


class MqttCommunicator:
    def __init__(self, drone_name: str):
        self.name = drone_name
        self.client = None
        self.connected = False
        self.last_pub_t = -config.MQTT_PUBLISH_INTERVAL_S
        self.peer_telemetry = {}
        self.pending_alerts = []

    def connect(self) -> None:
        if not config.ENABLE_MQTT:
            return
        if not HAS_MQTT:
            print(f"[{self.name}] 'paho-mqtt' non installé : MQTT désactivé.")
            return

        def on_connect(client, userdata, flags, rc, properties=None):
            rc_code = getattr(rc, "value", rc)
            self.connected = (rc_code == 0)
            if self.connected:
                print(
                    f"[{self.name}] Connecté au broker MQTT "
                    f"({config.MQTT_BROKER}:{config.MQTT_PORT})"
                )
                client.subscribe("swarm/+/telemetry")
                client.subscribe("swarm/+/detections")
            else:
                print(f"[{self.name}] Échec connexion MQTT (code={rc_code})")

        def on_disconnect(client, userdata, disconnect_flags=None, rc=None, properties=None):
            self.connected = False

        def on_message(client, userdata, msg):
            try:
                payload = json.loads(msg.payload.decode("utf-8"))
            except Exception:
                return

            sender = payload.get("drone")
            if not sender or sender == self.name:
                return

            if msg.topic.endswith("/telemetry"):
                self.peer_telemetry[sender] = payload
            elif msg.topic.endswith("/detections"):
                self.pending_alerts.append(payload)

        try:
            try:
                client = mqtt.Client(
                    callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
                    client_id=f"webots_{self.name}",
                )
            except AttributeError:
                client = mqtt.Client(client_id=f"webots_{self.name}")

            client.on_connect = on_connect
            client.on_disconnect = on_disconnect
            client.on_message = on_message
            client.connect(config.MQTT_BROKER, config.MQTT_PORT, keepalive=config.MQTT_KEEPALIVE_S)
            client.loop_start()
            self.client = client
        except Exception as exc:
            print(f"[{self.name}] Broker MQTT injoignable ({exc}) : poursuite sans MQTT.")
            self.client = None
            self.connected = False

    def publish_telemetry(self, sim_t: float, pos: np.ndarray, wp_index: int) -> None:
        if self.client is None or not self.connected:
            return
        if (sim_t - self.last_pub_t) < config.MQTT_PUBLISH_INTERVAL_S:
            return

        self.last_pub_t = sim_t
        payload = {
            "drone": self.name,
            "t": round(float(sim_t), 2),
            "wp": int(wp_index),
            "pos": [
                round(float(pos[0]), 3),
                round(float(pos[1]), 3),
                round(float(pos[2]), 3),
            ],
        }
        self.client.publish(f"swarm/{self.name}/telemetry", json.dumps(payload), qos=0)

    def publish_detections(self, sim_t: float, pos: np.ndarray, detections: list) -> None:
        if self.client is None or not self.connected or not detections:
            return
        payload = {
            "drone": self.name,
            "t": round(float(sim_t), 2),
            "pos": [
                round(float(pos[0]), 3),
                round(float(pos[1]), 3),
                round(float(pos[2]), 3),
            ],
            "detections": detections,
        }
        self.client.publish(f"swarm/{self.name}/detections", json.dumps(payload), qos=0)

    def pop_alerts(self) -> list:
        alerts = list(self.pending_alerts)
        self.pending_alerts.clear()
        return alerts

    def disconnect(self) -> None:
        if self.client is not None:
            try:
                self.client.loop_stop()
                self.client.disconnect()
            except Exception:
                pass
            self.client = None
            self.connected = False