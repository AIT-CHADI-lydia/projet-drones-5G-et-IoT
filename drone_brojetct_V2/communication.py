# communication.py — Gestion MQTT (télémétrie, alertes YOLO/IoT) et simulation 5G

import json
import random
import time
import numpy as np
import config

try:
    import paho.mqtt.client as mqtt
    HAS_MQTT = True
except ImportError:
    mqtt = None
    HAS_MQTT = False


def simuler_liaison_5g(flux: str) -> dict:
    """Simule latence, gigue, perte de paquets et débit selon la tranche 5G associée au flux."""
    if not getattr(config, "ENABLE_5G_SIM", False):
        return {
            "slice": getattr(config, "DEFAULT_5G_SLICE", "URLLC"),
            "latency_ms": 0.0,
            "jitter_ms": 0.0,
            "packet_loss_rate": 0.0,
            "bandwidth_mbps": 0.0,
            "delivered": True,
            "status": "SIM_OFF",
        }

    topic_slices = getattr(config, "TOPIC_5G_SLICES", {})
    slice_name = topic_slices.get(flux, getattr(config, "DEFAULT_5G_SLICE", "URLLC"))
    slices_cfg = getattr(
        config,
        "SLICES_5G",
        {
            "URLLC": {"latency_ms": 12.0, "jitter_ms": 3.0, "packet_loss": 0.001, "bandwidth_mbps": 50.0},
            "eMBB": {"latency_ms": 35.0, "jitter_ms": 10.0, "packet_loss": 0.01, "bandwidth_mbps": 300.0},
        },
    )
    profil = slices_cfg.get(slice_name, next(iter(slices_cfg.values())))

    base_lat = float(profil.get("latency_ms", 12.0))
    jitter = float(profil.get("jitter_ms", 3.0))
    loss_rate = float(profil.get("packet_loss", 0.0))
    bw = float(profil.get("bandwidth_mbps", 50.0))

    latency_ms = max(1.0, base_lat + random.uniform(-jitter, jitter))
    delivered = random.random() >= loss_rate
    degraded_ms = float(getattr(config, "G5_DEGRADED_LATENCY_MS", 40.0))

    if not delivered:
        status = "PACKET_LOST"
    elif latency_ms > degraded_ms:
        status = "DEGRADED"
    else:
        status = "ACTIVE"

    return {
        "slice": slice_name,
        "latency_ms": round(latency_ms, 1),
        "jitter_ms": jitter,
        "packet_loss_rate": loss_rate,
        "bandwidth_mbps": bw,
        "delivered": delivered,
        "status": status,
    }


class MqttCommunicator:
    def __init__(self, drone_name: str):
        self.name = drone_name
        self.client = None
        self.connected = False
        self.last_pub_t = -config.MQTT_PUBLISH_INTERVAL_S
        self.peer_telemetry = {}
        self.pending_alerts = []
        self._seen_alert_ids = set()
        self.last_5g_info = {
            "slice": getattr(config, "DEFAULT_5G_SLICE", "URLLC"),
            "latency_ms": 0.0,
            "status": "INIT",
        }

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
                g5_info = simuler_liaison_5g("telemetry")
                self.last_5g_info = g5_info
                print(
                    f"[{self.name}] Connecté au broker MQTT "
                    f"({config.MQTT_BROKER}:{config.MQTT_PORT}) | "
                    f"5G sim={'ON' if getattr(config, 'ENABLE_5G_SIM', False) else 'OFF'}"
                )
                client.subscribe("swarm/+/telemetry")
                client.subscribe("swarm/+/detections")
                client.subscribe("mission/alerte")
                client.subscribe("iot/sensors/+/alert")
            else:
                print(f"[{self.name}] Échec connexion MQTT (code={rc_code})")

        def on_disconnect(client, userdata, disconnect_flags=None, rc=None, properties=None):
            self.connected = False

        def on_message(client, userdata, msg):
            try:
                payload = json.loads(msg.payload.decode("utf-8"))
            except Exception:
                return

            if not isinstance(payload, dict):
                return

            if msg.topic.endswith("/telemetry"):
                sender = payload.get("drone")
                if not sender or sender == self.name:
                    return
                self.peer_telemetry[sender] = payload

            elif msg.topic == "mission/alerte" or msg.topic.endswith("/detections"):
                sender = payload.get("drone") or payload.get("source")
                if not sender or sender == self.name:
                    return
                alert_id = payload.get("id_alerte")
                if alert_id:
                    if alert_id in self._seen_alert_ids:
                        return
                    self._seen_alert_ids.add(alert_id)
                alert_item = dict(payload)
                alert_item["drone"] = sender
                alert_item["source_kind"] = "drone"
                if "pos" not in alert_item and isinstance(alert_item.get("position_voiture"), dict):
                    pv = alert_item["position_voiture"]
                    alert_item["pos"] = [
                        float(pv.get("x", 0.0)),
                        float(pv.get("y", 0.0)),
                        float(pv.get("z", getattr(config, "TARGET_Z", 5.0))),
                    ]
                self.pending_alerts.append(alert_item)

            elif "/alert" in msg.topic and msg.topic.startswith("iot/sensors/"):
                sensor_id = str(payload.get("sensor_id") or msg.topic.split("/")[2])
                alert_item = dict(payload)
                alert_item["drone"] = sensor_id
                alert_item["source_kind"] = "iot"
                if "detections" not in alert_item:
                    label = str(payload.get("event") or payload.get("message") or "iot_alert")
                    alert_item["detections"] = [{"label": label, "conf": 1.0}]
                self.pending_alerts.append(alert_item)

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

        g5_info = simuler_liaison_5g("telemetry")
        self.last_5g_info = g5_info
        if not g5_info["delivered"]:
            return

        self.last_pub_t = sim_t
        payload = {
            "drone": self.name,
            "t": round(float(sim_t), 2),
            "ts_unix": round(time.time(), 2),
            "wp": int(wp_index),
            "pos": [
                round(float(pos[0]), 3),
                round(float(pos[1]), 3),
                round(float(pos[2]), 3),
            ],
            "g5": {
                "slice": g5_info["slice"],
                "latency_ms": g5_info["latency_ms"],
                "status": g5_info["status"],
            },
        }
        self.client.publish(f"swarm/{self.name}/telemetry", json.dumps(payload), qos=0)

    def publish_detections(self, sim_t: float, pos: np.ndarray, detections: list) -> None:
        if self.client is None or not self.connected or not detections:
            return

        g5_info = simuler_liaison_5g("detections")
        self.last_5g_info = g5_info
        if not g5_info["delivered"]:
            return

        payload = {
            "drone": self.name,
            "t": round(float(sim_t), 2),
            "ts_unix": round(time.time(), 2),
            "pos": [
                round(float(pos[0]), 3),
                round(float(pos[1]), 3),
                round(float(pos[2]), 3),
            ],
            "detections": detections,
            "g5": {
                "slice": g5_info["slice"],
                "latency_ms": g5_info["latency_ms"],
                "status": g5_info["status"],
            },
        }
        self.client.publish(f"swarm/{self.name}/detections", json.dumps(payload), qos=1)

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