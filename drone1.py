
import json
import time
import paho.mqtt.client as mqtt

# Configuration MQTT
BROKER = "localhost"
PORT = 1883

TOPIC_ALERTE = "mission/alerte"
TOPIC_CONFIRMATION = "mission/confirmation"

# Connexion du drone maître
def on_connect(client, userdata, flags, reason_code, properties):
    if reason_code == 0:
        print("Drone 1 : connexion MQTT réussie")
        client.subscribe(TOPIC_CONFIRMATION, qos=1)
    else:
        print("Erreur de connexion :", reason_code)

# Réception de la confirmation du Drone 2
def on_message(client, userdata, msg):
    confirmation = json.loads(msg.payload.decode("utf-8"))

    print("\nConfirmation reçue du Drone 2 :")
    print(confirmation)

# Détection simulée d'une voiture
def envoyer_alerte(client):
    alerte = {
        "id_alerte": "A001",
        "drone": 1,
        "objet": "car",
        "position_voiture": {
            "x": 20,
            "y": 15
        },
        "zone": "interdite",
        "alerte": "Stationnement interdit",
        "timestamp": time.time()
    }

    client.publish(
        TOPIC_ALERTE,
        json.dumps(alerte),
        qos=1
    )

    print("\nAlerte envoyée au Drone 2 :")
    print(alerte)

# Confirmation de l'abonnement
def on_subscribe(client, userdata, mid, reason_codes, properties):
    if all(not code.is_failure for code in reason_codes):
        print("Abonnement aux confirmations réussi")
        envoyer_alerte(client)
    else:
        print("Erreur d'abonnement :", reason_codes)

# Création du client MQTT
client = mqtt.Client(
    mqtt.CallbackAPIVersion.VERSION2,
    client_id="drone_maitre"
)

client.on_connect = on_connect
client.on_message = on_message
client.on_subscribe = on_subscribe

client.connect(BROKER, PORT, 60)

client.loop_forever()
