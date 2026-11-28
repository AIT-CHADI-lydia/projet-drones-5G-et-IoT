
import tkinter as tk
from tkinter import ttk
import json
import queue
from datetime import datetime
import paho.mqtt.client as mqtt

# Configuration MQTT
BROKER = "localhost"
PORT = 1883
TOPIC_ALERTE = "mission/alerte"
TOPIC_CONFIRMATION = "mission/confirmation"

messages = queue.Queue()
alertes = set()
confirmations = set()

# Fonctions MQTT
def on_connect(client, userdata, flags, reason_code, properties):
    if reason_code == 0:
        client.subscribe([
            (TOPIC_ALERTE, 1),
            (TOPIC_CONFIRMATION, 1)
        ])
    else:
        messages.put(("connexion", "Connexion refusée"))

def on_subscribe(client, userdata, mid, reason_codes, properties):
    if all(not code.is_failure for code in reason_codes):
        messages.put(("connexion", "MQTT connecté"))
    else:
        messages.put(("connexion", "Erreur d'abonnement"))

def on_disconnect(client, userdata, flags, reason_code, properties):
    messages.put(("connexion", "MQTT déconnecté"))

def on_message(client, userdata, msg):
    try:
        donnees = json.loads(msg.payload.decode("utf-8"))
        messages.put((msg.topic, donnees))
    except (ValueError, UnicodeError):
        pass

# Création de la fenêtre
fenetre = tk.Tk()
fenetre.title("Drone Surveillance - 5G et IoT")
fenetre.geometry("1100x750")
fenetre.configure(bg="#eef2f7")

# En-tête
entete = tk.Frame(fenetre, bg="#14263d")
entete.pack(fill="x")

tk.Label(
    entete,
    text="DRONE SURVEILLANCE",
    font=("Arial", 24, "bold"),
    bg="#14263d",
    fg="white"
).pack(pady=(20, 5))

tk.Label(
    entete,
    text="Station de supervision industrielle - 5G & IoT",
    font=("Arial", 13),
    bg="#14263d",
    fg="#cbd5e1"
).pack(pady=(0, 20))

# Etat de la connexion
connexion = tk.Label(
    fenetre,
    text="Connexion MQTT en cours...",
    bg="#eef2f7",
    font=("Arial", 11, "bold")
)
connexion.pack(pady=10)

# Indicateurs
indicateurs = tk.Frame(fenetre, bg="#eef2f7")
indicateurs.pack(fill="x", padx=20)

def creer_indicateur(titre, couleur):
    cadre = tk.Frame(indicateurs, bg="white")
    cadre.pack(side="left", expand=True, fill="both", padx=5)

    tk.Label(
        cadre, text=titre,
        font=("Arial", 12),
        bg="white"
    ).pack(pady=10)

    valeur = tk.Label(
        cadre, text="0",
        font=("Arial", 30, "bold"),
        fg=couleur, bg="white"
    )
    valeur.pack(pady=(0, 15))
    return valeur

nb_alertes = creer_indicateur("Alertes reçues", "#dc2626")
nb_confirmations = creer_indicateur("Confirmées", "#16a34a")
nb_attente = creer_indicateur("En attente", "#d97706")

# Etat des drones
cadre_drones = tk.Frame(fenetre, bg="#eef2f7")
cadre_drones.pack(fill="x", padx=25, pady=15)

etat_d1 = tk.Label(
    cadre_drones,
    text="Drone 1 - Maître : Aucun message",
    bg="white", font=("Arial", 12),
    padx=15, pady=15
)
etat_d1.pack(side="left", expand=True, fill="x", padx=5)

etat_d2 = tk.Label(
    cadre_drones,
    text="Drone 2 - Esclave : Aucun message",
    bg="white", font=("Arial", 12),
    padx=15, pady=15
)
etat_d2.pack(side="left", expand=True, fill="x", padx=5)

# Carte illustrative du site
carte = tk.Canvas(
    fenetre, height=220,
    bg="white", highlightthickness=0
)
carte.pack(fill="x", padx=25)

carte.create_rectangle(
    20, 20, 490, 200,
    fill="#dcfce7", outline="#16a34a"
)
carte.create_rectangle(
    510, 20, 1000, 200,
    fill="#fee2e2", outline="#dc2626"
)

carte.create_text(
    255, 40, text="ZONE AUTORISEE",
    fill="#166534", font=("Arial", 12, "bold")
)
carte.create_text(
    755, 40, text="ZONE INTERDITE",
    fill="#991b1b", font=("Arial", 12, "bold")
)

carte.create_text(
    250, 110, text="DRONE 1",
    fill="#2563eb", font=("Arial", 16, "bold")
)
carte.create_text(
    900, 150, text="DRONE 2",
    fill="#2563eb", font=("Arial", 16, "bold")
)

# Historique des événements
tk.Label(
    fenetre,
    text="Historique des événements",
    bg="#eef2f7",
    font=("Arial", 14, "bold")
).pack(pady=10)

colonnes = ("heure", "id", "source", "position", "statut")

tableau = ttk.Treeview(
    fenetre, columns=colonnes,
    show="headings", height=6
)

titres = [
    "Heure", "Alerte", "Source",
    "Position voiture", "Statut"
]

for colonne, titre in zip(colonnes, titres):
    tableau.heading(colonne, text=titre)
    tableau.column(colonne, width=160, anchor="center")

tableau.pack(fill="both", expand=True, padx=25, pady=(0, 10))

tableau.tag_configure("alerte", foreground="#dc2626")
tableau.tag_configure("confirmation", foreground="#16a34a")

# Mise à jour de l'interface
def actualiser():
    while not messages.empty():
        topic, data = messages.get()

        if topic == "connexion":
            connexion.config(
                text=data,
                fg="#16a34a" if data == "MQTT connecté"
                else "#dc2626"
            )
            continue

        identifiant = data["id_alerte"]
        position = data["position_voiture"]
        x = position["x"]
        y = position["y"]

        heure = datetime.fromtimestamp(
            data["timestamp"]
        ).strftime("%H:%M:%S")

        if topic == TOPIC_ALERTE:
            alertes.add(identifiant)

            etat_d1.config(
                text="Drone 1 : Alerte transmise",
                fg="#dc2626"
            )

            source = "Drone 1"
            statut = "Stationnement interdit"
            tag = "alerte"

            carte.delete("voiture")
            carte.create_rectangle(
                710, 85, 790, 125,
                fill="#dc2626",
                outline="#991b1b",
                tags="voiture"
            )
            carte.create_text(
                750, 105, text="VOITURE",
                fill="white", tags="voiture"
            )
            carte.create_text(
                750, 145,
                text=f"Position : ({x}, {y})",
                tags="voiture"
            )

        elif topic == TOPIC_CONFIRMATION:
            confirmations.add(identifiant)

            etat_d2.config(
                text="Drone 2 : Confirmation transmise",
                fg="#16a34a"
            )

            source = "Drone 2"
            statut = "Confirmation simulée"
            tag = "confirmation"

        else:
            continue

        tableau.insert(
            "", 0,
            values=(
                heure, identifiant, source,
                f"({x}, {y})", statut
            ),
            tags=(tag,)
        )

        nb_alertes.config(text=len(alertes))
        nb_confirmations.config(
            text=len(alertes & confirmations)
        )
        nb_attente.config(
            text=len(alertes - confirmations)
        )

    fenetre.after(100, actualiser)

# Pied de page
tk.Label(
    fenetre,
    text="Mode simulation | MQTT - Mosquitto | localhost:1883",
    bg="#14263d", fg="white",
    font=("Arial", 10), pady=8
).pack(fill="x")

# Client MQTT
client = mqtt.Client(
    mqtt.CallbackAPIVersion.VERSION2,
    client_id="interface_graphique"
)

client.on_connect = on_connect
client.on_subscribe = on_subscribe
client.on_disconnect = on_disconnect
client.on_message = on_message

client.connect_async(BROKER, PORT, 60)
client.loop_start()

# Fermeture propre
def fermer():
    client.disconnect()
    client.loop_stop()
    fenetre.destroy()

fenetre.protocol("WM_DELETE_WINDOW", fermer)

actualiser()
fenetre.mainloop()
