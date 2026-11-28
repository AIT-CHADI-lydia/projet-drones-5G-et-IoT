

import json
import paho.mqtt.client as mqtt
from datetime import datetime

# Configuration MQTT
BROKER = "localhost"
PORT = 1883

TOPIC_ALERTE = "mission/alerte"
TOPIC_CONFIRMATION = "mission/confirmation"

# Connexion au broker MQTT
def on_connect(client, userdata, flags, reason_code, properties):
    if reason_code == 0:
        print("Station de supervision connectée")
        client.subscribe([
            (TOPIC_ALERTE, 1),
            (TOPIC_CONFIRMATION, 1)
        ])
    else:
        print("Erreur de connexion :", reason_code)

# Vérification des abonnements
def on_subscribe(client, userdata, mid, reason_codes, properties):
    if all(not code.is_failure for code in reason_codes):
        print("Abonnements réussis")
        print("En attente des informations des drones...")
    else:
        print("Erreur d'abonnement :", reason_codes)

# Réception des informations
def on_message(client, userdata, msg):
    donnees = json.loads(msg.payload.decode("utf-8"))

    heure = datetime.fromtimestamp(
        donnees["timestamp"]
    ).strftime("%H:%M:%S")

    position = donnees["position_voiture"]

    print("\n" + "=" * 45)

    if msg.topic == TOPIC_ALERTE:
        print("ALERTE DE SECURITE")
        print("Source : Drone 1 - Maître")
        print("Statut : En attente de confirmation")

    elif msg.topic == TOPIC_CONFIRMATION:
        print("ALERTE CONFIRMEE")
        print("Source : Drone 2 - Esclave")
        print("Statut : Confirmation simulée")

    print("Heure :", heure)
    print("Identifiant :", donnees["id_alerte"])
    print("Objet : Voiture")
    print("Position X :", position["x"])
    print("Position Y :", position["y"])
    print("Zone :", donnees["zone"])
    print("=" * 45)

# Création du client MQTT
client = mqtt.Client(
    mqtt.CallbackAPIVersion.VERSION2,
    client_id="station_supervision"
)

client.on_connect = on_connect
client.on_subscribe = on_subscribe
client.on_message = on_message

client.connect(BROKER, PORT, 60)
client.loop_forever()
