
# config.py — Paramètres centralisés de la simulation
# Multi-drones Webots + MQTT + 5G + YOLO
# Architecture maître-esclave avec autonomie locale

# ============================================================
# 1. IDENTITÉ & SIMULATION
# ============================================================

DRONE_NAMES = ["drone_1", "drone_2"]

RESET_ON_START = True
RESET_ROTATION_ON_START = True
LOG_INTERVAL_S = 0.22


# ============================================================
# 2. ARCHITECTURE MAÎTRE-ESCLAVE
# ============================================================

MASTER_DRONE = "drone_1"
SLAVE_DRONE = "drone_2"

DRONE_ROLES = {
    "drone_1": "MASTER",
    "drone_2": "SLAVE",
}

ENABLE_MASTER_SLAVE = True
ENABLE_LOCAL_AUTONOMY = True


# ============================================================
# 3. ZONES INDUSTRIELLES
# ============================================================

ZONE_BOUNDARY_Y = 0.0

INDUSTRIAL_ZONES = {
    "autorisee": {
        "x_bounds": (0.0, 50.0),
        "y_bounds": (-30.0, 0.0),
        "description": "Zone logistique",
    },
    "interdite": {
        "x_bounds": (0.0, 50.0),
        "y_bounds": (0.0, 30.0),
        "description": "Zone de production sensible",
    },
}

DRONE_ZONES = {
    "drone_1": "interdite",
    "drone_2": "autorisee",
}


# ============================================================
# 4. RÈGLES DE SURVEILLANCE INDUSTRIELLE
# ============================================================

NORMAL_CLASSES_BY_ZONE = {
    "autorisee": {
        "person",
        "car",
        "truck",
        "bus",
        "motorcycle",
        "bicycle",
        "agv",
    },

    "interdite": set(),
}

MONITORED_CLASSES = {
    "person",
    "car",
    "truck",
    "bus",
    "motorcycle",
    "bicycle",
    "agv",
    "dog",
    "cat",
}


# ============================================================
# 5. LOCALISATION ET SUIVI DES OBJETS
# ============================================================

ENABLE_OBJECT_TRACKING = True

# Localisation simulée par le Supervisor Webots
OBJECT_LOCALIZATION_MODE = "SUPERVISOR"

# Objets surveillés dans Webots
# Clé : nom DEF de l'objet
# Valeur : classe de l'objet

TRACKED_OBJECTS = {
    "TRUCK_01": "truck",
    
    # Objets à ajouter ultérieurement :
    # "CAR_01": "car",
    # "AGV_01": "agv",
    # "PERSON_01": "person",
}

# Intervalle de mise à jour des positions
OBJECT_TRACKING_INTERVAL_S = 0.20

# Intervalle de publication MQTT des objets
OBJECT_PUBLISH_INTERVAL_S = 0.50

# Portée horizontale maximale d'observation simulée
OBJECT_DETECTION_RANGE_M = 12.0

# Durée maximale de conservation d'une observation
OBJECT_TRACK_TIMEOUT_S = 3.0

# Seuil permettant de considérer un objet comme mobile
OBJECT_MIN_MOVING_SPEED_M_S = 0.15

# Lissage de l'estimation de vitesse
OBJECT_VELOCITY_ALPHA = 0.50

# Nombre maximal de positions mémorisées
OBJECT_HISTORY_SIZE = 20

# Limiter les observations à la portée locale du drone
ENABLE_LOCAL_OBSERVATION_FILTER = True

# Association visuelle YOLO à implémenter ultérieurement
REQUIRE_VISUAL_CONFIRMATION = True


# ============================================================
# 6. ANALYSE ET PRÉDICTION DU RISQUE
# ============================================================

ENABLE_RISK_ANALYSIS = True
ENABLE_RISK_PREDICTION = True

RISK_LEVELS = {
    "NORMAL": 0,
    "VIGILANCE": 1,
    "RISK": 2,
    "INTRUSION": 3,
}

# Distances par rapport à la frontière
RISK_VIGILANCE_DISTANCE_M = 10.0
RISK_CRITICAL_DISTANCE_M = 5.0

# Temps estimé avant franchissement
RISK_WARNING_TIME_S = 8.0
RISK_CRITICAL_TIME_S = 3.0

# Vitesse minimale vers la zone sensible
RISK_MIN_APPROACH_SPEED_M_S = 0.15

# Durée de persistance avant changement de niveau
RISK_CONFIRMATION_TIME_S = 0.40

# Marge pour éviter les changements répétés de zone
ZONE_HYSTERESIS_M = 0.20

# Horizon maximal de prédiction
RISK_PREDICTION_HORIZON_S = 10.0


# ============================================================
# 7. GESTION DES MISSIONS MAÎTRE-ESCLAVE
# ============================================================

ENABLE_MISSION_MANAGEMENT = True
ENABLE_MISSION_PREEMPTION = True
ENABLE_MISSION_VALIDATION = True

# Types de missions et commandes disponibles
MISSION_TYPES = {
    "PATROL",
    "FOLLOW_TARGET",
    "VERIFY_ZONE",
    "MONITOR_ACCESS",
    "INTERCEPT",
    "CANCEL_MISSION",
    "RESUME_PATROL",
    "REQUEST_ASSISTANCE",
    "CROSS_CHECK",
    "COVER_ZONE",
    "ANTICIPATE_TARGET",
    "HANDOVER",
    "SUSPEND_MISSION",
    "RESUME_MISSION",
}

# Priorité des missions
MISSION_PRIORITIES = {
    "PATROL": 1,
    "VERIFY_ZONE": 2,
    "FOLLOW_TARGET": 3,
    "MONITOR_ACCESS": 4,
    "INTERCEPT": 4,
    "EMERGENCY": 5,
    "REQUEST_ASSISTANCE": 3,
    "CROSS_CHECK": 2,
    "COVER_ZONE": 2,
    "ANTICIPATE_TARGET": 3,
    "HANDOVER": 4,
}

# États opérationnels des drones
DRONE_STATES = {
    "PATROL",
    "MISSION",
    "FOLLOWING",
    "VERIFYING",
    "MONITORING",
    "INTERCEPTING",
    "WAITING_HANDOVER",
    "ANTICIPATING",
    "CROSS_CHECKING",
    "ASSISTING",
    "COVERING",
    "RETURN_TO_PATROL",
    "AUTONOMOUS",
    "EMERGENCY",
}

# États d'une mission
MISSION_STATES = {
    "PENDING",
    "ACCEPTED",
    "REJECTED",
    "BUSY",
    "EXECUTING",
    "SUSPENDED",
    "COMPLETED",
    "FAILED",
    "CANCELLED",
    "TIMEOUT",
}

# Durée maximale par défaut
MISSION_DEFAULT_TIMEOUT_S = 30.0

# Durées spécifiques
MISSION_TIMEOUTS = {
    "FOLLOW_TARGET": 60.0,
    "VERIFY_ZONE": 30.0,
    "MONITOR_ACCESS": 30.0,
    "INTERCEPT": 30.0,
    "CROSS_CHECK": 20.0,
    "COVER_ZONE": 30.0,
    "ANTICIPATE_TARGET": 20.0,
    "REQUEST_ASSISTANCE": 30.0,
    "HANDOVER": 10.0,
}

# Temps d'observation lors d'une vérification
MISSION_VERIFY_DURATION_S = 5.0

# Temps minimal entre deux nouvelles missions
MISSION_COOLDOWN_S = 2.0

# Délai maximal d'attente d'un accusé de réception
MISSION_ACK_TIMEOUT_S = 2.0

# Nombre maximal de retransmissions
MISSION_MAX_RETRIES = 3

# Intervalle de publication de l'état d'une mission
MISSION_STATUS_INTERVAL_S = 0.50

# Retour automatique à la patrouille
AUTO_RESUME_PATROL = True

# Refuser une mission inaccessible ou dangereuse
REJECT_UNSAFE_MISSIONS = True


# ============================================================
# 8. NAVIGATION PENDANT LES MISSIONS
# ============================================================

MISSION_MOVE_SPEED = 1.2

MISSION_REACH_RADIUS_M = 1.0

# Distance horizontale souhaitée par rapport à l'objet
FOLLOW_DISTANCE_M = 3.0

# Distance horizontale minimale par rapport à l'objet
FOLLOW_MIN_DISTANCE_M = 2.0

# Distance maximale souhaitée pour le suivi
FOLLOW_MAX_DISTANCE_M = 8.0

# Fréquence d'actualisation de la cible
FOLLOW_UPDATE_INTERVAL_S = 0.20

# Délai maximal avant de considérer la cible perdue
FOLLOW_TARGET_LOST_TIMEOUT_S = 4.0

# Marge intérieure par rapport aux limites de vol
MISSION_BOUNDARY_MARGIN_M = 0.50

# Distance d'observation par rapport à la frontière
BOUNDARY_OBSERVATION_DISTANCE_M = 2.0


# ============================================================
# 9. TRANSFERT DE SURVEILLANCE (HANDOVER)
# ============================================================

ENABLE_HANDOVER = True

# Distance à la frontière pour préparer le transfert
HANDOVER_TRIGGER_DISTANCE_M = 5.0

# Temps avant franchissement pour préparer le transfert
HANDOVER_PREPARATION_TIME_S = 5.0

# Durée maximale d'attente du transfert
HANDOVER_TIMEOUT_S = 10.0

# Durée minimale de confirmation visuelle
HANDOVER_CONFIRMATION_DURATION_S = 1.0

# Nombre minimal de détections pour confirmer le relais
HANDOVER_MIN_DETECTIONS = 2

HANDOVER_STATES = {
    "IDLE",
    "PREPARING",
    "REQUESTED",
    "SEARCHING",
    "CONFIRMED",
    "FAILED",
}

# L'esclave doit rester dans sa zone pendant le transfert
HANDOVER_RESPECT_DRONE_ZONES = True

# Le transfert doit concerner le même objet
HANDOVER_REQUIRE_SAME_OBJECT_ID = True


# ============================================================
# 10. AUTONOMIE EN CAS DE PERTE DE COMMUNICATION
# ============================================================

ENABLE_COMMUNICATION_FALLBACK = True

# Intervalle des messages de présence
HEARTBEAT_INTERVAL_S = 0.50

# Communication considérée comme dégradée
COMMUNICATION_DEGRADED_TIMEOUT_S = 2.0

# Communication considérée comme perdue
COMMUNICATION_LOST_TIMEOUT_S = 5.0

# Durée maximale de poursuite d'une mission sans maître
AUTONOMOUS_MISSION_TIMEOUT_S = 10.0

# Reprise de la patrouille après perte de communication
FALLBACK_MODE = "PATROL"

# Synchronisation après rétablissement
ENABLE_MISSION_RESYNCHRONIZATION = True


# ============================================================
# 11. POSES INITIALES & SÉCURITÉ
# ============================================================

TARGET_Z = 5.0
MIN_SAFE_Z = 0.5
MAX_SAFE_Z = 10.0
MAX_COORD_ABS = 500.0

# Limites globales de vol
SAFE_X_BOUNDS = (12.0, 28.0)
SAFE_Y_BOUNDS = (-30.0, 30.0)

# Limites individuelles de vol
DRONE_FLIGHT_BOUNDS = {
    "drone_1": {
        "x": (12.0, 28.0),
        "y": (0.5, 30.0),
    },
    "drone_2": {
        "x": (12.0, 28.0),
        "y": (-30.0, -0.5),
    },
}

# Positions initiales
INITIAL_POSES = {
    "drone_1": (20.0, 2.0, TARGET_Z),
    "drone_2": (20.0, -2.0, TARGET_Z),
}

# Positions de sécurité
SAFE_POSE = {
    "drone_1": (20.0, 2.0, TARGET_Z),
    "drone_2": (20.0, -2.0, TARGET_Z),
}

DEFAULT_SAFE_POSE = (20.0, 2.0, TARGET_Z)

# Zones interdites au vol : (cx, cy, rayon)
FORBIDDEN_ZONES = [
    (22.0, 4.0, 1.5),
]


# ============================================================
# 12. COULOIRS DE PATROUILLE & NAVIGATION
# ============================================================

def _build_round_trip(
    points: list[tuple[float, float]]
) -> list[tuple[float, float]]:

    if len(points) <= 1:
        return list(points)

    return list(points) + list(reversed(points[:-1]))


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

# Drone maître : patrouille dans la zone sensible
_DRONE1_FORWARD = [
    (20.0, 2.0),
    (20.0, 7.0),
    (20.0, 13.0),
    (20.0, 19.0),
    (20.0, 25.0),
]

# Drone esclave : patrouille dans la zone logistique
_DRONE2_FORWARD = [
    (20.0, -2.0),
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


# ============================================================
# 13. CONTRÔLE PID ALTITUDE
# ============================================================

KP_Z = 3.2
KI_Z = 0.55
MAX_INTEGRAL_Z = 1.2


# ============================================================
# 14. ÉVITEMENT INTER-DRONES
# ============================================================

ENABLE_COLLISION_AVOIDANCE = True

COLLISION_AVOID_RADIUS = 2.8
COLLISION_AVOID_RADIUS_M = 2.8
MIN_DRONE_SEPARATION_M = 2.2

REPULSION_GAIN = 1.2
MAX_REPULSION_SPEED = 0.9

AVOID_LOG_INTERVAL_S = 1.0
AVOID_LOG_COOLDOWN_S = 1.0


# ============================================================
# 15. PERCEPTION CAMÉRA & YOLO
# ============================================================

ENABLE_PERCEPTION = True
SHOW_CAMERA_WINDOW = True
SHOW_OPENCV_WINDOW = True

DISPLAY_SCALE = 1.0
DETECTION_INTERVAL_S = 1.0

YOLO_MODEL_PATH = "yolov8n.pt"

CONF_THRESHOLD = 0.50
YOLO_CONF_THRESHOLD = 0.50

TARGET_CLASSES = {
    "person",
    "car",
    "motorcycle",
    "bus",
    "truck",
    "dog",
    "cat",
    "bicycle",
}


# ============================================================
# 16. MQTT & ALERTES
# ============================================================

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

# Topics MQTT existants et nouveaux
MQTT_TOPICS = {
    "telemetry": "swarm/{drone}/telemetry",
    "detections": "swarm/{drone}/detections",
    "objects": "swarm/{drone}/objects",
    "heartbeat": "swarm/{drone}/heartbeat",

    "alert": "mission/alerte",
    "confirmation": "mission/confirmation",

    "mission_command": "mission/command/{drone}",
    "mission_status": "mission/status/{drone}",
    "mission_result": "mission/result/{drone}",

    "handover": "mission/handover",

    "iot_alert": "iot/sensors/+/alert",
}

# Qualité de service MQTT
MQTT_TOPIC_QOS = {
    "telemetry": 0,
    "detections": 1,
    "objects": 0,
    "heartbeat": 0,

    "alert": 1,
    "confirmation": 1,

    "mission_command": 1,
    "mission_status": 1,
    "mission_result": 1,

    "handover": 1,
    "iot_alert": 1,
}


# ============================================================
# 17. INTÉGRATION IOT
# ============================================================

ENABLE_IOT_INTEGRATION = True
ENABLE_IOT_VERIFICATION_MISSION = True

IOT_ALERT_TIMEOUT_S = 10.0
IOT_ALERT_DEDUP_S = 5.0

IOT_DEFAULT_MISSION = "VERIFY_ZONE"

# Points d'observation accessibles associés aux capteurs
# À définir après validation de leur visibilité sous Webots

IOT_OBSERVATION_POINTS = {
    # "parking_meter_gate": (x, y),
}


# ============================================================
# 18. SIMULATION 5G
# ============================================================

ENABLE_5G_SIM = True

DEFAULT_5G_SLICE = "URLLC"
G5_DEGRADED_LATENCY_MS = 40.0

TOPIC_5G_SLICES = {
    "telemetry": "URLLC",
    "detections": "eMBB",
    "objects": "URLLC",
    "heartbeat": "URLLC",

    "alert": "URLLC",
    "confirmation": "URLLC",

    "mission_command": "URLLC",
    "mission_status": "URLLC",
    "mission_result": "URLLC",

    "handover": "URLLC",
    "iot_alert": "URLLC",

    "video": "eMBB",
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


# ============================================================
# 19. COOPÉRATION AVANCÉE (à exploiter dans les autres modules)
# ============================================================

ENABLE_DYNAMIC_ASSIGNMENT = True
ENABLE_ASSISTANCE = True
ENABLE_CROSS_CHECK = True
ENABLE_TARGET_ANTICIPATION = True
ENABLE_MISSION_SUSPENSION = True
ENABLE_MISSION_REASSESSMENT = True
ENABLE_OBSERVATION_BUFFER = True

# Décision du maître : critères normalisés entre 0 et 1.
# Un score élevé favorise une affectation ; sécurité et accessibilité
# restent des contraintes obligatoires, indépendantes du score.
ASSIGNMENT_WEIGHTS = {
    "urgency": 0.40,
    "proximity": 0.20,
    "availability": 0.20,
    "confidence": 0.10,
    "communication": 0.10,
}
MISSION_REASSESS_INTERVAL_S = 0.50
MISSION_CANCEL_RISK_CLEAR_S = 2.0
MISSION_PREEMPTION_MIN_PRIORITY_GAP = 1
MAX_SUSPENDED_MISSIONS = 3
SUSPENDED_MISSION_TIMEOUT_S = 30.0

# Anticipation et vérification collaborative
ANTICIPATION_HORIZON_S = 10.0
ANTICIPATION_BOUNDARY_OFFSET_M = 2.0
CROSS_CHECK_LOW_CONFIDENCE = 0.35
CROSS_CHECK_HIGH_CONFIDENCE = 0.70
CROSS_CHECK_TIMEOUT_S = 15.0
CROSS_CHECK_MIN_OBSERVERS = 2
CROSS_CHECK_MAX_OBSERVATION_AGE_S = 3.0
ASSISTANCE_REQUEST_TIMEOUT_S = 5.0

# Conservation temporaire des observations hors connexion
OBSERVATION_BUFFER_MAX_ITEMS = 500
OBSERVATION_BUFFER_TTL_S = 60.0
OBSERVATION_REPLAY_BATCH_SIZE = 20

# Nouveaux canaux à implémenter dans communication.py
MQTT_TOPICS.update({
    "assistance": "mission/assistance",
    "cross_check": "mission/cross_check",
    "resync": "mission/resync/{drone}",
    "observation_replay": "swarm/{drone}/observation_replay",
})
MQTT_TOPIC_QOS.update({
    "assistance": 1, "cross_check": 1,
    "resync": 1, "observation_replay": 1,
})
TOPIC_5G_SLICES.update({
    "assistance": "URLLC", "cross_check": "URLLC",
    "resync": "URLLC", "observation_replay": "eMBB",
})

# Comparaison expérimentale (sélection à implémenter dans main.py)
ARCHITECTURE_MODES = {"SINGLE_DRONE", "INDEPENDENT", "MASTER_SLAVE"}
ARCHITECTURE_MODE = "MASTER_SLAVE"
ENABLE_PERFORMANCE_METRICS = True
PERFORMANCE_METRICS = (
    "reaction_time_s", "mission_success_rate", "tracking_loss_s",
    "false_alert_count", "handover_success_rate", "zone_coverage_rate",
)

# 20. Adaptation dynamique du réseau (paramètres de simulation)
ENABLE_ADAPTIVE_5G = True
G5_LINK_PROFILES = {
    'NORMAL': {'latency_factor': 1.0, 'loss_factor': 1.0, 'bandwidth_factor': 1.0},
    'DEGRADED': {'latency_factor': 3.0, 'loss_factor': 4.0, 'bandwidth_factor': 0.3},
    'LOST': {'latency_factor': 1.0, 'loss_factor': 1.0, 'bandwidth_factor': 0.0},
}
G5_INITIAL_LINK_STATE = 'NORMAL'
G5_ADAPTATION_INTERVAL_S = 1.0
G5_RECOVERY_HOLD_S = 3.0
G5_DEGRADED_PUBLISH_INTERVALS = {'telemetry': 0.5, 'objects': 1.0, 'detections': 3.0}
G5_CRITICAL_TOPICS = {'heartbeat', 'alert', 'confirmation', 'mission_command', 'mission_status', 'mission_result', 'handover', 'assistance', 'cross_check', 'resync', 'health'}
G5_REPLAY_INTERVAL_S = 1.0
G5_FAULT_WINDOWS = []  # (drone, début simulation, fin simulation, état)

# 21. Fusion des observations (association à valider)
ENABLE_MULTISENSOR_FUSION = True
FUSION_MAX_OBSERVATION_AGE_S = 3.0
FUSION_MAX_TIME_DIFFERENCE_S = 2.0
FUSION_MAX_POSITION_DIFFERENCE_M = 3.0
FUSION_IOT_MAX_DISTANCE_M = 5.0
FUSION_IOT_MAX_AGE_S = 10.0
FUSION_MIN_CONFIDENCE = 0.70
FUSION_MIN_INDEPENDENT_OBSERVERS = 2
# Scores heuristiques, pas des probabilités calibrées.
FUSION_SOURCE_WEIGHTS = {'camera': 0.6, 'peer_camera': 0.6, 'iot': 0.4}
FUSION_REQUIRE_OBJECT_ASSOCIATION = True
FUSION_ALLOW_IOT_VISUAL_CONFIRMATION = False

# 22. Surveillance de santé et tolérance aux défaillances
ENABLE_HEALTH_MONITORING = True
ENABLE_FAULT_REASSIGNMENT = True
HEALTH_PUBLISH_INTERVAL_S = 0.5
HEALTH_TIMEOUT_S = 5.0
CAMERA_FAILURE_TIMEOUT_S = 3.0
IMMOBILITY_TIMEOUT_S = 5.0
IMMOBILITY_MIN_COMMAND_SPEED_M_S = 0.3
IMMOBILITY_MAX_DISPLACEMENT_M = 0.15
HEALTH_RECOVERY_HOLD_S = 3.0
HEALTH_STATES = {'NORMAL', 'DEGRADED', 'UNAVAILABLE', 'UNKNOWN'}
ENABLE_SIMULATED_BATTERY = True
BATTERY_INITIAL_PERCENT = 100.0
BATTERY_IDLE_DRAIN_PERCENT_S = 0.02
BATTERY_MOVE_DRAIN_PERCENT_PER_M = 0.03
BATTERY_LOW_PERCENT = 25.0
BATTERY_CRITICAL_PERCENT = 10.0
BATTERY_RETURN_POSES = dict(SAFE_POSE)
# Retour à une pose sûre en vol, pas un atterrissage automatique.
FAULT_INJECTION_WINDOWS = []  # (drone, début simulation, fin simulation, type)
FAULT_TYPES = {'CAMERA_FAILURE', 'IMMOBILITY', 'LOW_BATTERY'}
FAULT_REASSIGN_COOLDOWN_S = 2.0
FAULT_RESPECT_FLIGHT_BOUNDS = True
MQTT_TOPICS['health'] = 'swarm/{drone}/health'
MQTT_TOPIC_QOS['health'] = 1
TOPIC_5G_SLICES['health'] = 'URLLC'
