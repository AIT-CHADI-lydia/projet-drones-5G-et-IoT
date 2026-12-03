# config.py — Paramètres centralisés du système multi-drones

# --- Position initiale au démarrage / relance ---
RESET_ON_START = True
RESET_ROTATION_ON_START = True

INITIAL_POSES = {
    "drone_1": (16.0, -1.0, 5.0),   # Départ y = -1.0 (vers y = -20.0)
    "drone_2": (16.0, 1.0, 5.0),    # Départ y = 1.0  (vers y = 20.0)
}
DEFAULT_INITIAL_POSE = (16.0, 0.0, 5.0)


# --- Contrôle PID ---
KP_XY = 1.8
KI_XY = 0.05
KD_XY = 0.45

KP_Z = 8.0
KI_Z = 1.0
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
SAFE_X_BOUNDS = (9.0, 35.0)         # Bornes X autorisées (m)
SAFE_Y_BOUNDS = (-50.0, 50.0)       # Bornes Y autorisées (m)

# Zones interdites : liste de tuples (center_x, center_y, radius)
FORBIDDEN_ZONES = [
    (22.0, 4.0, 1.5),
]

# Position sûre de repli en cas d'urgence (x, y, z)
SAFE_POSE = {
    "drone_1": (16.0, -1.0, 5.0),
    "drone_2": (16.0, 1.0, 5.0),
}
DEFAULT_SAFE_POSE = (16.0, 0.0, 5.0)


# --- Navigation par waypoints (Aller-retour en Y, X = 16.0) ---
ENABLE_PATROL = True
WAYPOINT_REACH_RADIUS = 0.75
WAYPOINT_HOLD_S = 0.2


PATROL_ROUTES = {
    # Aller : -1.0 -> -10.5 -> -20.0 | Retour inverse : -20.0 -> -10.5 -> -1.0
    "drone_1": [
        (16.0, -1.0),
        (16.0, -10.5),
        (16.0, -20.0),
        (16.0, -10.5),
        (16.0, -1.0),
    ],
    # Aller : 1.0 -> 10.5 -> 20.0 | Retour inverse : 20.0 -> 10.5 -> 1.0
    "drone_2": [
        (16.0, 1.0),
        (16.0, 10.5),
        (16.0, 20.0),
        (16.0, 10.5),
        (16.0, 1.0),
    ],
}


DEFAULT_ROUTE = [(16.0, 0.0), (16.0, 5.0), (16.0, 0.0)]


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

ALERT_TTL_S = 6.0
AVOID_RADIUS_M = 6.0
AVOID_LATERAL_OFFSET_X = 2.0
ALERT_MIN_CONF = 0.50
MQTT_ALERT_DEDUP_S = 3.0
ALERT_MAX_RANGE_M = 15.0


# --- Intervalles d'affichage console ---
LOG_INTERVAL_S = 0.2
AVOID_LOG_INTERVAL_S = 0.5


