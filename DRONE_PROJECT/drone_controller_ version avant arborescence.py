from controller import Supervisor  # Utilise Supervisor pour piloter la position du nœud directement
import json
import numpy as np  # Calcul vectoriel

try:
    import cv2
    HAS_CV2 = True
except ImportError:
    cv2 = None
    HAS_CV2 = False

try:
    from ultralytics import YOLO
    HAS_YOLO = True
except ImportError:
    YOLO = None
    HAS_YOLO = False

try:
    import paho.mqtt.client as mqtt
    HAS_MQTT = True
except ImportError:
    mqtt = None
    HAS_MQTT = False

robot = Supervisor()
timestep = int(robot.getBasicTimeStep())
name = robot.getName()

self_node = robot.getSelf()
trans_field = self_node.getField("translation") if self_node is not None else None
rot_field = self_node.getField("rotation") if self_node is not None else None

gps = robot.getDevice("gps")
if gps is not None:
    gps.enable(timestep)

camera = robot.getDevice("camera")
if camera is not None:
    camera.enable(timestep)

# --- Position initiale automatique au démarrage / relance ---
RESET_ON_START = True
RESET_ROTATION_ON_START = True

INITIAL_POSES = {
    "drone_1": (16.0, 1.0, 2.8),
    "drone_2": (28.0, 1.0, 2.8),
}
default_initial_pose = (22.0, 1.5, 2.8)

# --- Paramètres de déplacement Supervisor ---
target_z = 5.0          # Altitude de vol cible (m)
min_safe_z = 0.5        # Garde-fou d'altitude minimale (m)
move_speed = 1.2        # Vitesse maximale de déplacement (m/s)
ENABLE_PATROL = True    # Active/désactive la patrouille sur waypoints
WAYPOINT_REACH_RADIUS = 0.35
WAYPOINT_HOLD_S = 1.0

# --- Évitement inter-drones ---
ENABLE_COLLISION_AVOIDANCE = True
COLLISION_AVOID_RADIUS = 1.50   # Rayon de sécurité entre drones (m)
REPULSION_GAIN = 1.40           # Gain du vecteur de répulsion (m/s)
MAX_REPULSION_SPEED = 1.20      # Plafond de vitesse de répulsion (m/s)
PEER_TIMEOUT_S = 2.0            # Durée max avant d'ignorer une télémétrie reçue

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
default_route = [(22.0, 1.5), (23.5, 2.5), (22.0, 1.5)]
waypoints = PATROL_ROUTES.get(name, default_route)
wp_index = 0
wp_reached_since = None

# --- Paramètres vision, OpenCV & YOLO ---
YOLO_MODEL_PATH = "yolov8n.pt"
DETECTION_INTERVAL_S = 1.0
CONF_THRESHOLD = 0.30
SHOW_OPENCV_WINDOW = True
DISPLAY_SCALE = 1.0

TARGET_CLASSES = {"person", "dog", "car", "motorcycle", "bus", "truck"}

# --- Paramètres MQTT (télémétrie + alertes YOLO) ---
ENABLE_MQTT = True
MQTT_BROKER = "localhost"
MQTT_PORT = 1883
MQTT_PUBLISH_INTERVAL_S = 0.2
ALERT_LOG_COOLDOWN_S = 2.0
peer_telemetry = {}
peer_detections = {}
pending_peer_alerts = []
last_peer_alert_print_t = {}
mqtt_connected = False
mqtt_client = None

model = None
if HAS_YOLO:
    try:
        model = YOLO(YOLO_MODEL_PATH)
        print(f"[{name}] Modèle YOLO chargé : {YOLO_MODEL_PATH}")
    except Exception as exc:
        print(f"[{name}] Impossible de charger YOLO ({exc}) : détection désactivée.")
        model = None
else:
    print(f"[{name}] 'ultralytics' non installé : lecture caméra seule.")

last_log_t = -0.1
last_det_t = -DETECTION_INTERVAL_S
last_mqtt_pub_t = -MQTT_PUBLISH_INTERVAL_S
last_avoid_log_t = -2.0
last_annotated_frame = None
window_name = f"{name} - Camera & YOLO"


def normalize_label(label: str) -> str:
    if label in {"car", "motorcycle", "bus", "truck"}:
        return f"vehicle ({label})"
    return label


def get_camera_bgr(cam):
    if cam is None or not HAS_CV2:
        return None
    raw_img = cam.getImage()
    if not raw_img:
        return None
    width = cam.getWidth()
    height = cam.getHeight()
    if width <= 0 or height <= 0:
        return None
    frame_bgra = np.frombuffer(raw_img, dtype=np.uint8).reshape((height, width, 4))
    return cv2.cvtColor(frame_bgra, cv2.COLOR_BGRA2BGR)


def prepare_display_frame(frame_bgr):
    if frame_bgr is None or not HAS_CV2:
        return None
    if DISPLAY_SCALE != 1.0 and DISPLAY_SCALE > 0:
        new_w = max(1, int(frame_bgr.shape[1] * DISPLAY_SCALE))
        new_h = max(1, int(frame_bgr.shape[0] * DISPLAY_SCALE))
        return cv2.resize(frame_bgr, (new_w, new_h), interpolation=cv2.INTER_AREA)
    return frame_bgr


def apply_supervisor_position(new_pos_xyz, reset_rot=False):
    if trans_field is None:
        return
    clean_pos = [float(new_pos_xyz[0]), float(new_pos_xyz[1]), float(new_pos_xyz[2])]
    trans_field.setSFVec3f(clean_pos)
    if reset_rot and rot_field is not None:
        rot_field.setSFRotation([0.0, 0.0, 1.0, 0.0])
    if self_node is not None:
        self_node.resetPhysics()


def compute_avoidance_velocity(current_pos, sim_t):
    if not ENABLE_COLLISION_AVOIDANCE or not peer_telemetry:
        return np.zeros(3, dtype=float), None

    repulsion = np.zeros(3, dtype=float)
    closest_info = None

    for peer_name, data in peer_telemetry.items():
        if peer_name == name:
            continue
        peer_t = float(data.get("t", sim_t))
        if abs(sim_t - peer_t) > PEER_TIMEOUT_S:
            continue
        peer_pos_raw = data.get("pos")
        if not peer_pos_raw or len(peer_pos_raw) < 3:
            continue

        peer_pos = np.array(peer_pos_raw[:3], dtype=float)
        if np.any(np.isnan(peer_pos)):
            continue

        diff = current_pos - peer_pos
        dist = float(np.linalg.norm(diff))
        if dist < COLLISION_AVOID_RADIUS:
            if dist > 1e-4:
                direction = diff / dist
            else:
                direction = np.array([1.0, 0.0, 0.0], dtype=float)
            strength = REPULSION_GAIN * ((COLLISION_AVOID_RADIUS - dist) / COLLISION_AVOID_RADIUS)
            repulsion += direction * strength
            if closest_info is None or dist < closest_info[1]:
                closest_info = (peer_name, dist)

    rep_norm = float(np.linalg.norm(repulsion))
    if rep_norm > MAX_REPULSION_SPEED and rep_norm > 1e-6:
        repulsion = (repulsion / rep_norm) * MAX_REPULSION_SPEED

    return repulsion, closest_info


def publish_yolo_detections(sim_t, current_pos, det_items):
    if mqtt_client is None or not mqtt_connected or not det_items:
        return
    payload = {
        "drone": name,
        "t": round(float(sim_t), 2),
        "pos": [round(float(current_pos[0]), 3), round(float(current_pos[1]), 3), round(float(current_pos[2]), 3)],
        "detections": det_items,
    }
    mqtt_client.publish(f"swarm/{name}/detections", json.dumps(payload), qos=0)


def setup_mqtt():
    global mqtt_client, mqtt_connected
    if not ENABLE_MQTT or not HAS_MQTT:
        if ENABLE_MQTT and not HAS_MQTT:
            print(f"[{name}] 'paho-mqtt' non installé : MQTT désactivé.")
        return

    def on_connect(client, userdata, flags, rc, properties=None):
        global mqtt_connected
        rc_code = getattr(rc, "value", rc)
        mqtt_connected = (rc_code == 0)
        if mqtt_connected:
            print(f"[{name}] Connecté au broker MQTT ({MQTT_BROKER}:{MQTT_PORT})")
            client.subscribe("swarm/+/telemetry")
            client.subscribe("swarm/+/detections")
        else:
            print(f"[{name}] Échec connexion MQTT (code={rc_code})")

    def on_disconnect(client, userdata, disconnect_flags=None, rc=None, properties=None):
        global mqtt_connected
        mqtt_connected = False

    def on_message(client, userdata, msg):
        try:
            payload = json.loads(msg.payload.decode("utf-8"))
        except Exception:
            return
        sender = payload.get("drone")
        if not sender or sender == name:
            return

        if msg.topic.endswith("/telemetry"):
            peer_telemetry[sender] = payload
        elif msg.topic.endswith("/detections"):
            peer_detections[sender] = payload
            pending_peer_alerts.append(payload)

    try:
        try:
            client = mqtt.Client(
                callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
                client_id=f"webots_{name}",
            )
        except AttributeError:
            client = mqtt.Client(client_id=f"webots_{name}")

        client.on_connect = on_connect
        client.on_disconnect = on_disconnect
        client.on_message = on_message
        client.connect(MQTT_BROKER, MQTT_PORT, keepalive=30)
        client.loop_start()
        mqtt_client = client
    except Exception as exc:
        print(f"[{name}] Broker MQTT injoignable ({exc}) : poursuite sans MQTT.")
        mqtt_client = None
        mqtt_connected = False


if RESET_ON_START and trans_field is not None:
    init_x, init_y, init_z = INITIAL_POSES.get(name, default_initial_pose)
    apply_supervisor_position([init_x, init_y, init_z], reset_rot=RESET_ROTATION_ON_START)
    print(f"[{name}] Position initiale appliquée : ({init_x:.2f}, {init_y:.2f}, {init_z:.2f})")

setup_mqtt()

if SHOW_OPENCV_WINDOW and HAS_CV2 and camera is not None:
    cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)

try:
    while robot.step(timestep) != -1:
        dt = timestep / 1000.0
        t = robot.getTime()

        if trans_field is not None:
            pos = np.array(trans_field.getSFVec3f(), dtype=float)
        elif gps is not None:
            pos = np.array(gps.getValues(), dtype=float)
        else:
            continue

        # Garde-fou anti-chute / anti-divergence
        if np.any(np.isnan(pos)) or np.any(np.abs(pos) > 500.0):
            init_x, init_y, init_z = INITIAL_POSES.get(name, default_initial_pose)
            fallback = np.array([init_x, init_y, init_z], dtype=float)
            apply_supervisor_position(fallback, reset_rot=True)
            pos = fallback
        elif pos[2] < min_safe_z:
            recovered = np.array([pos[0], pos[1], target_z], dtype=float)
            apply_supervisor_position(recovered, reset_rot=True)
            pos = recovered

        # --- Gestion des waypoints ---
        goal_x, goal_y = pos[0], pos[1]
        if ENABLE_PATROL and len(waypoints) > 0:
            goal_x, goal_y = waypoints[wp_index]
            dist_xy = float(np.hypot(goal_x - pos[0], goal_y - pos[1]))
            if dist_xy <= WAYPOINT_REACH_RADIUS:
                if wp_reached_since is None:
                    wp_reached_since = t
                elif (t - wp_reached_since) >= WAYPOINT_HOLD_S:
                    wp_index = (wp_index + 1) % len(waypoints)
                    wp_reached_since = None
                    goal_x, goal_y = waypoints[wp_index]
            else:
                wp_reached_since = None

        # --- Déplacement progressif + répulsion inter-drones ---
        target_pos = np.array([goal_x, goal_y, target_z], dtype=float)
        delta = target_pos - pos
        dist_3d = float(np.linalg.norm(delta))

        if dist_3d > 1e-4:
            patrol_vel = (delta / dist_3d) * min(move_speed, dist_3d / max(dt, 1e-6))
        else:
            patrol_vel = np.zeros(3, dtype=float)

        repulsion_vel, avoid_info = compute_avoidance_velocity(pos, t)
        total_vel = patrol_vel + repulsion_vel
        total_speed = float(np.linalg.norm(total_vel))
        max_allowed_speed = move_speed + MAX_REPULSION_SPEED
        if total_speed > max_allowed_speed and total_speed > 1e-6:
            total_vel = (total_vel / total_speed) * max_allowed_speed

        if trans_field is not None and total_speed > 1e-5:
            new_pos = pos + total_vel * dt
            if new_pos[2] < min_safe_z:
                new_pos[2] = min_safe_z
            apply_supervisor_position(new_pos)
            pos = new_pos

        if avoid_info is not None and (t - last_avoid_log_t) >= 0.5:
            last_avoid_log_t = t
            peer_id, peer_dist = avoid_info
            print(f"[{name}][AVOID t={t:.2f}s] Distance avec {peer_id}: {peer_dist:.2f}m (< {COLLISION_AVOID_RADIUS:.2f}m)")

        # --- Publication MQTT télémétrie ---
        if mqtt_client is not None and mqtt_connected and (t - last_mqtt_pub_t) >= MQTT_PUBLISH_INTERVAL_S:
            last_mqtt_pub_t = t
            msg_data = {
                "drone": name,
                "t": round(float(t), 2),
                "wp": int(wp_index),
                "pos": [round(float(pos[0]), 3), round(float(pos[1]), 3), round(float(pos[2]), 3)],
            }
            mqtt_client.publish(f"swarm/{name}/telemetry", json.dumps(msg_data), qos=0)

        # --- Affichage des alertes YOLO reçues par MQTT ---
        while pending_peer_alerts:
            alert = pending_peer_alerts.pop(0)
            sender = alert.get("drone", "peer")
            last_p = last_peer_alert_print_t.get(sender, -999.0)
            if (t - last_p) >= ALERT_LOG_COOLDOWN_S:
                last_peer_alert_print_t[sender] = t
                a_pos = alert.get("pos", [0.0, 0.0, 0.0])
                a_dets = alert.get("detections", [])
                det_str = ", ".join(f"{d.get('label')} ({d.get('conf', 0):.2f})" for d in a_dets)
                print(
                    f"[{name}][MQTT ALERT rx {sender} @ ({a_pos[0]:.2f},{a_pos[1]:.2f})] "
                    f"Détecté : {det_str}"
                )

        # --- Pipeline Caméra + OpenCV + YOLO ---
        if camera is not None and SHOW_OPENCV_WINDOW and HAS_CV2:
            if (t - last_det_t) >= DETECTION_INTERVAL_S:
                last_det_t = t
                frame_bgr = get_camera_bgr(camera)
                if frame_bgr is not None:
                    annotated = frame_bgr.copy()
                    detections = []
                    structured_dets = []

                    if model is not None:
                        results = model.predict(
                            source=frame_bgr,
                            conf=CONF_THRESHOLD,
                            verbose=False,
                        )
                        for r in results:
                            if r.boxes is None:
                                continue
                            for box in r.boxes:
                                cls_id = int(box.cls[0].item())
                                cls_name = model.names.get(cls_id, str(cls_id))
                                conf = float(box.conf[0].item())
                                if cls_name in TARGET_CLASSES:
                                    label = normalize_label(cls_name)
                                    detections.append(f"{label} ({conf:.2f})")
                                    structured_dets.append({"label": label, "conf": round(conf, 2)})
                                    x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
                                    cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 255, 0), 2)
                                    cv2.putText(
                                        annotated,
                                        f"{label} {conf:.2f}",
                                        (x1, max(15, y1 - 6)),
                                        cv2.FONT_HERSHEY_SIMPLEX,
                                        0.5,
                                        (0, 255, 0),
                                        2,
                                    )

                    mqtt_tag = "MQTT:ON" if mqtt_connected else "MQTT:OFF"
                    avoid_tag = " | AVOID" if avoid_info is not None else ""
                    info_text = f"{name} | wp={wp_index} | z={pos[2]:.2f}m | {mqtt_tag}{avoid_tag}"
                    cv2.putText(
                        annotated,
                        info_text,
                        (8, 18),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.45,
                        (255, 255, 0),
                        1,
                    )
                    last_annotated_frame = prepare_display_frame(annotated)

                    if detections:
                        print(f"[{name}][YOLO t={t:.2f}s] Détecté : {', '.join(detections)}")
                        publish_yolo_detections(t, pos, structured_dets)

            if last_annotated_frame is not None:
                cv2.imshow(window_name, last_annotated_frame)
            cv2.waitKey(1)

        if t - last_log_t >= 0.2:
            last_log_t = t
            peer_info = ""
            if peer_telemetry:
                first_peer = next(iter(peer_telemetry.values()))
                p_pos = first_peer.get("pos", [0.0, 0.0, 0.0])
                peer_info = f" | rx {first_peer.get('drone')}:({p_pos[0]:.2f},{p_pos[1]:.2f})"
            print(
                f"[{name}] t={t:.2f}s | wp={wp_index} | "
                f"x={pos[0]:.2f} y={pos[1]:.2f} z={pos[2]:.3f}{peer_info}"
            )
finally:
    if mqtt_client is not None:
        try:
            mqtt_client.loop_stop()
            mqtt_client.disconnect()
        except Exception:
            pass
    if HAS_CV2 and SHOW_OPENCV_WINDOW:
        cv2.destroyAllWindows()