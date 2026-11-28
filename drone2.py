
import json
import time
import paho.mqtt.client as mqtt

# Configuration MQTT
BROKER = "localhost"
PORT = 1883

TOPIC_ALERTE = "mission/alerte"
TOPIC_CONFIRMATION = "mission/confirmation"

# Connexion du Drone 2
def on_connect(client, userdata, flags, reason_code, properties):
    if reason_code == 0:
        print("Drone 2 : connexion MQTT réussie")
        client.subscribe(TOPIC_ALERTE, qos=1)
    else:
        print("Erreur de connexion :", reason_code)

# Vérification de l'abonnement
def on_subscribe(client, userdata, mid, reason_codes, properties):
    if all(not code.is_failure for code in reason_codes):
        print("Abonnement aux alertes réussi")
        print("En attente des alertes du Drone 1...")
    else:
        print("Erreur d'abonnement :", reason_codes)

# Réception de l'alerte du Drone 1
def on_message(client, userdata, msg):
    alerte = json.loads(msg.payload.decode("utf-8"))

    print("\nAlerte reçue du Drone 1 :")
    print(alerte)

    if alerte["objet"] == "car" and alerte["zone"] == "interdite":

        print("\nVérification simulée du véhicule...")

        # Création de la confirmation
        confirmation = {
            "id_alerte": alerte["id_alerte"],
            "drone": 2,
            "objet": "car",
            "position_voiture": alerte["position_voiture"],
            "zone": "interdite",
            "statut": "detection_confirmee",
            "mode": "simulation",
            "timestamp": time.time()
        }

        # Envoi de la confirmation au Drone 1
        client.publish(
            TOPIC_CONFIRMATION,
            json.dumps(confirmation),
            qos=1
        )

        print("\nConfirmation publiée par le Drone 2 :")
        print(confirmation)

# Création du client MQTT
client = mqtt.Client(
    mqtt.CallbackAPIVersion.VERSION2,
    client_id="drone_esclave"
)

client.on_connect = on_connect
client.on_subscribe = on_subscribe
client.on_message = on_message

client.connect(BROKER, PORT, 60)

client.loop_forever()
