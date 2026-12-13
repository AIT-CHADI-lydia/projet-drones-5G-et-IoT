# config.py — Paramètres centralisés de la simulation multi-drones Webots + MQTT + 5G + YOLO

# --- Identité & simulation ---
DRONE_NAMES = ["drone_1", "drone_2"]
RESET_ON_START = True
RESET_ROTATION_ON_START = True
LOG_INTERVAL_S = 0.22

# --- Poses initiales & sécurité ---
TARGET_Z = 5.0
MIN_SAFE_Z = 0.5
MAX_SAFE_Z = 10.0
MAX_COORD_ABS = 500.0

SAFE_X_BOUNDS = (12.0, 28.0)
SAFE_Y_BOUNDS = (-30.0, 30.0)

INITIAL_POSES = {
    "drone_1": (20.0, 1.0, TARGET_Z),
    "drone_2": (20.0, -25.0, TARGET_Z),
}

SAFE_POSE = {
    "drone_1": (20.0, 1.0, TARGET_Z),
    "drone_2": (20.0, -25.0, TARGET_Z),
}
DEFAULT_SAFE_POSE = (20.0, 1.0, TARGET_Z)

# --- Zones interdites : (cx, cy, rayon) ---
FORBIDDEN_ZONES = [
    (22.0, 4.0, 1.5),
]


def _build_round_trip(points: list[tuple[float, float]]) -> list[tuple[float, float]]:
    if len(points) <= 1:
        return list(points)
    return list(points) + list(reversed(points[:-1]))


# --- Couloirs de patrouille & navigation ---
ENABLE_PATROL = True
DRONE1_ZONE_X = 20.0
DRONE2_ZONE_X = 20.0
MOVE_SPEED = 1.0
MAX_PID_SPEED = 1.8
MAX_ACCEL = 2.5
WAYPOINT_REACH_RADIUS = 1.2
WAYPOINT_HOLD_S = 0.15
WAYPOINT_REACH_THRESHOLD_M = 1.2
AVOID_LATERAL_OFFSET_X = 0.8
AVOID_LATERAL_OFFSET_Y = 0.8

_DRONE1_FORWARD = [
    (20.0, 1.0),
    (20.0, 7.0),
    (20.0, 13.0),
    (20.0, 19.0),
    (20.0, 25.0),
]
_DRONE2_FORWARD = [
    (20.0, -1.0),
    (20.0, -7.0),
    (20.0, -13.0),
    (20.0, -19.0),
    (20.0, -25.0),
]
PATROL_ROUTES = {
    "drone_1": _build_round_trip(_DRONE1_FORWARD),
    "drone_2": _build_round_trip(_DRONE2_FORWARD),
}
DEFAULT_ROUTE = _build_round_trip(_DRONE1_FORWARD)

# --- Contrôle PID altitude ---
KP_Z = 3.2
KI_Z = 0.55
MAX_INTEGRAL_Z = 1.2

# --- Évitement inter-drones ---
ENABLE_COLLISION_AVOIDANCE = True
COLLISION_AVOID_RADIUS = 2.8
COLLISION_AVOID_RADIUS_M = 2.8
MIN_DRONE_SEPARATION_M = 2.2
REPULSION_GAIN = 1.2
MAX_REPULSION_SPEED = 0.9
AVOID_LOG_INTERVAL_S = 1.0
AVOID_LOG_COOLDOWN_S = 1.0

# --- Perception caméra & YOLO ---
ENABLE_PERCEPTION = True
SHOW_CAMERA_WINDOW = True
SHOW_OPENCV_WINDOW = True
DISPLAY_SCALE = 1.0
DETECTION_INTERVAL_S = 1.0
YOLO_MODEL_PATH = "yolov8n.pt"
CONF_THRESHOLD = 0.50
YOLO_CONF_THRESHOLD = 0.50
TARGET_CLASSES = {"person", "car", "motorcycle", "bus", "truck", "dog", "cat", "bicycle"}

# --- MQTT & alertes ---
ENABLE_MQTT = True
MQTT_BROKER = "localhost"
MQTT_PORT = 1883
MQTT_KEEPALIVE_S = 60
MQTT_PUBLISH_INTERVAL_S = 0.20
MQTT_ALERT_DEDUP_S = 3.0
ALERT_LOG_COOLDOWN_S = 1.0
ALERT_MIN_CONF = 0.50
ALERT_TTL_S = 4.0
AVOID_RADIUS_M = 4.5
ALERT_MAX_RANGE_M = 8.0
PEER_TIMEOUT_S = 2.0

# --- Simulation 5G ---
ENABLE_5G_SIM = True
DEFAULT_5G_SLICE = "URLLC"
G5_DEGRADED_LATENCY_MS = 40.0
TOPIC_5G_SLICES = {
    "telemetry": "URLLC",
    "detections": "eMBB",
    "alert": "URLLC",
}
SLICES_5G = {
    "URLLC": {
        "latency_ms": 12.0,
        "jitter_ms": 3.0,
        "packet_loss": 0.001,
        "bandwidth_mbps": 50.0,
    },
    "eMBB": {
        "latency_ms": 35.0,
        "jitter_ms": 10.0,
        "packet_loss": 0.01,
        "bandwidth_mbps": 300.0,
    },
}