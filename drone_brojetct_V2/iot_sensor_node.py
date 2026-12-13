# iot_sensor_node.py — Capteur IoT simulé au niveau du parcmètre du portail + couche 5G (URLLC)

import json
import random
import time
import config

try:
    import paho.mqtt.client as mqtt
    HAS_MQTT = True
except ImportError:
    mqtt = None
    HAS_MQTT = False


SENSOR_ID = "parking_meter_gate"
SENSOR_POS = [48.0, -1.0, 3.6]
ALERT_TOPIC = f"iot/sensors/{SENSOR_ID}/alert"
AUTO_INTERVAL_S = 5.0  # Publication périodique automatique (s)


def simuler_canal_5g_iot(slice_name: str = "URLLC", max_sleep_s: float = 0.025) -> dict:
    """Simule la transmission 5G d'une alerte IoT."""
    if not getattr(config, "ENABLE_5G_SIM", False):
        return {
            "slice": slice_name,
            "latency_ms": 0.0,
            "packet_loss_rate": 0.0,
            "bandwidth_mbps": 0.0,
            "delivered": True,
            "status": "SIM_OFF",
        }

    slices_cfg = getattr(
        config,
        "SLICES_5G",
        {
            "URLLC": {"latency_ms": 12.0, "jitter_ms": 3.0, "packet_loss": 0.001, "bandwidth_mbps": 50.0},
            "eMBB": {"latency_ms": 35.0, "jitter_ms": 10.0, "packet_loss": 0.01, "bandwidth_mbps": 300.0},
        },
    )
    profil = slices_cfg.get(slice_name, slices_cfg.get("URLLC"))

    latency = max(
        1.0,
        float(profil["latency_ms"])
        + random.uniform(-float(profil["jitter_ms"]), float(profil["jitter_ms"])),
    )
    delivered = random.random() >= float(profil["packet_loss"])

    time.sleep(min(latency / 1000.0, max_sleep_s))

    degraded_threshold = getattr(config, "G5_DEGRADED_LATENCY_MS", 40.0)
    if not delivered:
        status = "PACKET_LOST"
    elif latency > degraded_threshold:
        status = "DEGRADED"
    else:
        status = "ACTIVE"

    return {
        "slice": slice_name,
        "latency_ms": round(latency, 1),
        "packet_loss_rate": float(profil["packet_loss"]),
        "bandwidth_mbps": float(profil["bandwidth_mbps"]),
        "delivered": delivered,
        "status": status,
    }


def build_client(client_id: str):
    try:
        return mqtt.Client(
            callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
            client_id=client_id,
        )
    except AttributeError:
        return mqtt.Client(client_id=client_id)


def publish_alert(client, event: str = "gate_motion_alert", message: str = "Mouvement détecté au portail") -> None:
    slice_name = getattr(config, "TOPIC_5G_SLICES", {}).get("alert", "URLLC")
    g5_info = simuler_canal_5g_iot(slice_name=slice_name)

    if not g5_info["delivered"]:
        print(
            f"[IoT:{SENSOR_ID}] Paquet 5G ({slice_name}) perdu — "
            f"latence sim={g5_info['latency_ms']} ms"
        )
        return

    payload = {
        "sensor_id": SENSOR_ID,
        "event": event,
        "message": message,
        "pos": SENSOR_POS,
        "t": round(time.time(), 2),
        "g5": {
            "slice": g5_info["slice"],
            "latency_ms": g5_info["latency_ms"],
            "status": g5_info["status"],
        },
    }
    client.publish(ALERT_TOPIC, json.dumps(payload), qos=1)
    print(
        f"[IoT:{SENSOR_ID}] Alerte publiée sur {ALERT_TOPIC} "
        f"[5G {g5_info['slice']} | {g5_info['latency_ms']} ms | {g5_info['status']}]"
    )


def main() -> None:
    if not HAS_MQTT:
        print(f"[IoT:{SENSOR_ID}] 'paho-mqtt' non installé.")
        return

    client = build_client(f"iot_node_{SENSOR_ID}")
    broker = getattr(config, "MQTT_BROKER", "localhost")
    port = getattr(config, "MQTT_PORT", 1883)
    keepalive = getattr(config, "MQTT_KEEPALIVE_S", 60)

    client.connect(broker, port, keepalive=keepalive)
    client.loop_start()

    try:
        # Envoi initial au démarrage
        publish_alert(client, event="gate_startup_check", message="Capteur portail actif")
        last_pub = time.monotonic()

        while True:
            now = time.monotonic()
            if (now - last_pub) >= AUTO_INTERVAL_S:
                last_pub = now
                publish_alert(
                    client,
                    event="gate_proximity_alert",
                    message="Présence détectée près du portail",
                )
            time.sleep(0.2)
    except KeyboardInterrupt:
        print(f"\n[IoT:{SENSOR_ID}] Arrêt demandé.")
    finally:
        client.loop_stop()
        client.disconnect()


if __name__ == "__main__":
    main()