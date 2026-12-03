# config.py — Paramètres centralisés du système multi-drones

# --- Position initiale au démarrage / relance ---
RESET_ON_START = True
RESET_ROTATION_ON_START = True

INITIAL_POSES = {
    "drone_1": (16.0, 1.0, 5.0),
    "drone_2": (28.0, 1.0, 5.0),
}
DEFAULT_INITIAL_POSE = (22.0, 1.5, 5.0)


# --- Contrôle PID ---
KP_XY = 1.8
KI_XY = 0.05
KD_XY = 0.45

KP_Z = 2.5
KI_Z = 0.10
KD_Z = 0.60

MAX_PID_SPEED = 2.5      # m/s max en sortie du PID
MAX_INTEGRAL_XY = 3.0    # anti-windup sur X et Y
MAX_INTEGRAL_Z = 2.0     # anti-windup sur Z


# --- Déplacement, stabilisation et trajectoire fluide ---
TARGET_Z = 5.0            # Altitude de vol cible (m)
MIN_SAFE_Z = 0.5          # Garde-fou d'altitude minimale (m)
MAX_SAFE_Z = 10.0         # Garde-fou d'altitude maximale (m)
MAX_COORD_ABS = 500.0     # Garde-fou anti-divergence de coordonnées (m)
MOVE_SPEED = 1.2          # Vitesse maximale de patrouille (m/s)
MAX_ACCEL = 2.5           # Accélération max pour lisser les changements de vitesse (m/s²)


# --- Limites de vol & Zone interdite ---
SAFE_X_BOUNDS = (10.0, 34.0)       # Bornes X autorisées (m)
SAFE_Y_BOUNDS = (-2.0, 10.0)       # Bornes Y autorisées (m)

# Zones interdites : liste de tuples (center_x, center_y, radius)
FORBIDDEN_ZONES = [
    (22.0, 4.0, 1.5),
]

# Position sûre de repli en cas d'urgence (x, y, z)
SAFE_POSE = {
    "drone_1": (16.0, 1.0, 5.0),
    "drone_2": (28.0, 1.0, 5.0),
}
DEFAULT_SAFE_POSE = (22.0, 1.5, 5.0)


# --- Navigation par waypoints (2 secteurs disjoints) ---
ENABLE_PATROL = True
WAYPOINT_REACH_RADIUS = 0.35
WAYPOINT_HOLD_S = 1.0

PATROL_ROUTES = {
    # Secteur Ouest (x ~ 14.0 à 18.5)
    "drone_1": [
        (16.0, 1.0),
        (18.5, 2.5),
        (18.0, 6.0),
        (14.5, 6.0),
        (14.0, 2.5),
    ],
    # Secteur Est (x ~ 25.0 à 29.5)
    "drone_2": [
        (28.0, 1.0),
        (29.5, 3.0),
        (29.0, 6.5),
        (25.5, 6.5),
        (25.0, 2.5),
    ],
}
DEFAULT_ROUTE = [(22.0, 1.5), (23.5, 2.5), (22.0, 1.5)]


# --- Évitement inter-drones ---
ENABLE_COLLISION_AVOIDANCE = True
COLLISION_AVOID_RADIUS = 1.50   # Rayon de sécurité entre drones (m)
REPULSION_GAIN = 1.40           # Gain de répulsion (m/s)
MAX_REPULSION_SPEED = 1.20      # Plafond de vitesse de répulsion (m/s)
PEER_TIMEOUT_S = 2.0            # Durée max avant d'ignorer une télémétrie reçue


# --- Vision, OpenCV & YOLO ---
YOLO_MODEL_PATH = "yolov8n.pt"
DETECTION_INTERVAL_S = 1.0
CONF_THRESHOLD = 0.30
SHOW_OPENCV_WINDOW = True
DISPLAY_SCALE = 1.0
TARGET_CLASSES = {"person", "dog", "car", "motorcycle", "bus", "truck"}


# --- Communication MQTT ---
ENABLE_MQTT = True
MQTT_BROKER = "localhost"
MQTT_PORT = 1883
MQTT_KEEPALIVE_S = 30
MQTT_PUBLISH_INTERVAL_S = 0.2
ALERT_LOG_COOLDOWN_S = 2.0


# --- Intervalles d'affichage console ---
LOG_INTERVAL_S = 0.2
AVOID_LOG_INTERVAL_S = 0.5