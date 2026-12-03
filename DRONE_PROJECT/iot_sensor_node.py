import json
import time
import paho.mqtt.client as mqtt

# Configuration MQTT
MQTT_BROKER = "localhost"
MQTT_PORT = 1883

# Configuration du capteur IoT lié au parcmètre du portail
SENSOR_ID = "parking_meter_gate"
SENSOR_POS = [48.0, -1.0, 3.6]
TOPIC = f"iot/sensors/{SENSOR_ID}/alert"

# Envoi automatique toutes les N secondes (mettre 0 pour désactiver)
AUTO_INTERVAL_S = 10.0


def publier_alerte(client, event_type: str, message: str):
    payload = {
        "sensor_id": SENSOR_ID,
        "event": event_type,
        "message": message,
        "pos": SENSOR_POS,
        "t": time.time(),
    }
    client.publish(TOPIC, json.dumps(payload), qos=1)
    print(
        f"[IoT Sensor {SENSOR_ID} @ ({SENSOR_POS[0]}, {SENSOR_POS[1]})] "
        f"Alerte envoyée : {message}"
    )


def main():
    try:
        client = mqtt.Client(
            mqtt.CallbackAPIVersion.VERSION2,
            client_id=f"iot_node_{SENSOR_ID}",
        )
    except AttributeError:
        client = mqtt.Client(client_id=f"iot_node_{SENSOR_ID}")

    client.connect(MQTT_BROKER, MQTT_PORT, keepalive=30)
    client.loop_start()

    print(f"Capteur IoT '{SENSOR_ID}' actif sur le topic '{TOPIC}'")
    print(f"Position associée : {SENSOR_POS}")
    print("Appuie sur Ctrl+C pour arrêter le capteur.\n")

    # Envoi d'une première alerte après 2 secondes pour tester rapidement
    time.sleep(2.0)
    publier_alerte(
        client,
        "gate_intrusion",
        "Mouvement détecté à l'entrée / portail (parcmètre)",
    )
    last_auto_t = time.time()

    try:
        while True:
            now = time.time()
            if AUTO_INTERVAL_S > 0 and (now - last_auto_t) >= AUTO_INTERVAL_S:
                last_auto_t = now
                publier_alerte(
                    client,
                    "gate_motion",
                    "Passage / activité détectée près du portail (parcmètre)",
                )
            time.sleep(0.2)
    except KeyboardInterrupt:
        print("\nArrêt du capteur IoT.")
    finally:
        client.loop_stop()
        client.disconnect()


if __name__ == "__main__":
    main()