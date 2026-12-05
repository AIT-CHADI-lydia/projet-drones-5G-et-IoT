
import json
import time
import threading
import paho.mqtt.client as mqtt

# Configuration MQTT
BROKER = "localhost"
PORT = 1883

TOPIC_ALERTE = "mission/alerte"
TOPIC_CONFIRMATION = "mission/confirmation"

# Paramètres du test
NB_ALERTES = 10
INTERVALLE = 2

test_lance = False
connexion_prete = threading.Event()

# Connexion du drone maître
def on_connect(client, userdata, flags, reason_code, properties):
    if reason_code == 0:
        print("Drone 1 : connexion MQTT réussie")
        client.subscribe(TOPIC_CONFIRMATION, qos=1)
    else:
        print("Erreur de connexion :", reason_code)

def on_disconnect(client, userdata, flags, reason_code, properties):
    connexion_prete.clear()

# Réception des confirmations
def on_message(client, userdata, msg):
    confirmation = json.loads(msg.payload.decode("utf-8"))

    print("\nConfirmation reçue du Drone 2 :")
    print(confirmation)

# Envoi d'une alerte
def envoyer_alerte(client, numero):
    alerte = {
        "id_alerte": f"A{numero:03d}",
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

    resultat = client.publish(
        TOPIC_ALERTE,
        json.dumps(alerte),
        qos=1
    )

    resultat.wait_for_publish()

    print("\nAlerte envoyée au Drone 2 :")
    print(alerte)

# Test automatique de plusieurs alertes
def lancer_test(client):
    print("\nDébut du test MQTT")

    for numero in range(1, NB_ALERTES + 1):
        connexion_prete.wait()
        envoyer_alerte(client, numero)

        if numero < NB_ALERTES:
            time.sleep(INTERVALLE)

    print("\n==============================")
    print("Test terminé : 10 alertes envoyées")
    print("==============================")

# Confirmation de l'abonnement
def on_subscribe(client, userdata, mid, reason_codes, properties):
    global test_lance

    if all(not code.is_failure for code in reason_codes):
        print("Abonnement aux confirmations réussi")
        connexion_prete.set()

        if not test_lance:
            test_lance = True

            threading.Thread(
                target=lancer_test,
                args=(client,),
                daemon=True
            ).start()

    else:
        print("Erreur d'abonnement :", reason_codes)

# Création du client MQTT
client = mqtt.Client(
    mqtt.CallbackAPIVersion.VERSION2,
    client_id="drone_maitre"
)

client.on_connect = on_connect
client.on_disconnect = on_disconnect
client.on_message = on_message
client.on_subscribe = on_subscribe

client.connect(BROKER, PORT, 60)
client.loop_forever()
