from controller import Robot  # Importe la classe principale Robot de l'API Webots
import numpy as np  # Importe NumPy pour le calcul vectoriel et matriciel

try:  # Tente d'importer OpenCV pour le traitement d'image et l'affichage
    import cv2  # Bibliothèque OpenCV
    HAS_CV2 = True  # Indique que OpenCV est disponible
except ImportError:  # Si OpenCV n'est pas installé
    cv2 = None  # Référence nulle pour éviter les erreurs
    HAS_CV2 = False  # Indique que OpenCV est indisponible

try:  # Tente d'importer YOLO depuis Ultralytics
    from ultralytics import YOLO  # Classe du modèle YOLOv8
    HAS_YOLO = True  # Indique que YOLO est disponible
except ImportError:  # Si ultralytics n'est pas installé
    YOLO = None  # Référence nulle
    HAS_YOLO = False  # Indique que YOLO est indisponible

robot = Robot()  # Initialise l'instance du contrôleur robot dans Webots
timestep = int(robot.getBasicTimeStep())  # Récupère le pas de temps de base de la simulation (en ms)
name = robot.getName()  # Récupère le nom du nœud robot (ex: "drone_1" ou "drone_2")

motor_names = ["m1_motor", "m2_motor", "m3_motor", "m4_motor"]  # Liste des 4 moteurs du Crazyflie
motors = []  # Liste qui contiendra les objets moteurs Webots
for m_name in motor_names:  # Parcourt chaque nom de moteur
    motor = robot.getDevice(m_name)  # Récupère le périphérique moteur correspondant
    if motor is not None:  # Vérifie que le moteur existe bien sur le drone
        motor.setPosition(float("inf"))  # Passe le moteur en mode contrôle de vitesse (position infinie)
        motor.setVelocity(0.0)  # Initialise la vitesse du moteur à 0 rad/s
    motors.append(motor)  # Ajoute l'objet moteur (ou None) à la liste

motor_signs = np.array([-1.0, 1.0, -1.0, 1.0])  # Sens de rotation de chaque hélice (CW / CCW)

gps = robot.getDevice("gps")  # Récupère le capteur GPS du drone
if gps is not None:  # Vérifie que le GPS est présent
    gps.enable(timestep)  # Active la mesure GPS à chaque pas de simulation

imu = robot.getDevice("inertial_unit")  # Récupère la centrale inertielle (roll, pitch, yaw)
if imu is not None:  # Vérifie que l'IMU est présente
    imu.enable(timestep)  # Active l'IMU à chaque pas de simulation

gyro = robot.getDevice("gyro")  # Récupère le gyroscope (vitesses angulaires wx, wy, wz)
if gyro is not None:  # Vérifie que le gyroscope est présent
    gyro.enable(timestep)  # Active le gyroscope à chaque pas de simulation

camera = robot.getDevice("camera")  # Récupère la caméra embarquée du drone
if camera is not None:  # Vérifie que la caméra est présente
    camera.enable(timestep)  # Active la caméra à chaque pas de simulation

# --- Paramètres de vol PID ---
target_z = 4.2  # Altitude cible en mètres
hover_speed = 52.0  # Vitesse moteur de base autour de l'équilibre stationnaire
max_motor_speed = 65.0  # Vitesse moteur maximale autorisée (rad/s)
alpha = 0.3  # Coefficient de lissage (filtre passe-bas) pour la vitesse estimée

Kp_z = 2.0  # Gain proportionnel du PID d'altitude Z
Ki_z = 0.2  # Gain intégral du PID d'altitude Z
Kd_z = 8.0  # Gain dérivé du PID d'altitude Z

Kp_att = 0.8  # Gain proportionnel d'assiette (roll et pitch)
Kd_rate = 1.5  # Gain dérivé sur les vitesses angulaires du gyroscope
Kd_yaw = 0.8  # Gain dérivé sur la vitesse de lacet (yaw rate)
max_cmd_att = 0.4  # Saturation maximale des commandes d'assiette

# --- Paramètres de patrouille horizontale (x, y) ---
ENABLE_PATROL = True  # Active (True) ou désactive (False) le suivi de waypoints
WAYPOINT_REACH_RADIUS = 0.35  # Distance horizontale (m) considérée comme "point atteint"
WAYPOINT_HOLD_S = 2.0  # Temps d'attente (secondes) sur un waypoint avant de passer au suivant
Kp_xy = 0.02  # Gain proportionnel horizontal (erreur X/Y -> inclinaison cible)
Kd_xy = 0.15  # Gain dérivé horizontal (amortissement via vitesse horizontale)
max_tilt_cmd = 0.03  # Angle maximal d'inclinaison cible (rad)

PATROL_ROUTES = {  # Dictionnaire associant un parcours de points (x, y) à chaque drone
    "drone_1": [  # Parcours de patrouille pour drone_1
        (21.89, 0.29),  # Point 0 : position initiale de drone_1
        (22.50, 2.20),  # Point 1 : avancée vers la zone centrale
        (20.80, 3.80),  # Point 2 : décalage vers la zone du véhicule/terrain
        (21.89, 0.29),  # Point 3 : retour vers le point de départ
    ],  # Fin de la liste de waypoints de drone_1
    "drone_2": [  # Parcours de patrouille pour drone_2
        (25.03, 0.96),  # Point 0 : position initiale de drone_2
        (23.50, 2.80),  # Point 1 : déplacement diagonal vers l'intérieur de la zone
        (21.50, 4.50),  # Point 2 : progression vers la zone nord/véhicule
        (25.03, 0.96),  # Point 3 : retour vers la position initiale
    ],  # Fin de la liste de waypoints de drone_2
}  # Fin du dictionnaire PATROL_ROUTES
default_route = [(22.0, 1.5), (23.5, 2.5), (22.0, 1.5)]  # Parcours de secours si le nom du drone est inconnu
waypoints = PATROL_ROUTES.get(name, default_route)  # Sélectionne la route du drone courant
wp_index = 0  # Indice du waypoint actif dans la liste
wp_reached_since = None  # Horodatage auquel le drone est entré dans le rayon du waypoint

# --- Paramètres vision & YOLO ---
YOLO_MODEL_PATH = "yolov8n.pt"  # Chemin vers le fichier du modèle YOLOv8n
DETECTION_INTERVAL_S = 0.5  # Intervalle minimum (en secondes) entre deux inférences YOLO
CONF_THRESHOLD = 0.30  # Seuil minimum de confiance pour retenir une détection
SHOW_OPENCV_WINDOW = True  # Affiche ou non la fenêtre OpenCV annotée en direct

# Classes COCO ciblées : person (0), car (2), motorcycle (3), bus (5), truck (7), dog (16)
TARGET_CLASSES = {"person", "dog", "car", "motorcycle", "bus", "truck"}  # Ensemble des classes filtrées

model = None  # Variable qui contiendra le modèle YOLO chargé
if HAS_YOLO:  # Vérifie que le module YOLO est importé
    try:  # Tente de charger les poids du modèle
        model = YOLO(YOLO_MODEL_PATH)  # Charge le modèle YOLOv8n en mémoire
        print(f"[{name}] Modèle YOLO chargé : {YOLO_MODEL_PATH}")  # Confirme le chargement dans la console
    except Exception as exc:  # Capture toute erreur de chargement (fichier manquant, etc.)
        print(f"[{name}] Impossible de charger YOLO ({exc}) : détection désactivée.")  # Affiche l'erreur
        model = None  # Désactive le modèle en cas d'échec
else:  # Si ultralytics n'est pas installé
    print(f"[{name}] 'ultralytics' non installé : lecture caméra seule.")  # Informe dans la console

prev_pos = None  # Mémorise la position précédente pour calculer la vitesse
vel_filtered = np.zeros(3, dtype=float)  # Vecteur vitesse filtré [vx, vy, vz]
z_integral = 0.0  # Accumulateur de l'erreur intégrale en altitude
target_yaw = None  # Cap (yaw) de référence à maintenir
last_log_t = -0.1  # Dernier instant où les logs de télémétrie ont été affichés
last_det_t = -DETECTION_INTERVAL_S  # Dernier instant où YOLO a été exécuté


def normalize_label(label: str) -> str:  # Regroupe les classes de véhicules sous une étiquette lisible
    if label in {"car", "motorcycle", "bus", "truck"}:  # Si la classe détectée est un véhicule
        return f"vehicle ({label})"  # Retourne par exemple "vehicle (truck)" ou "vehicle (car)"
    return label  # Sinon retourne le nom de classe inchangé (ex: "person", "dog")


def get_camera_bgr(cam):  # Convertit l'image brute de la caméra Webots en image BGR OpenCV
    if cam is None or not HAS_CV2:  # Vérifie la présence de la caméra et d'OpenCV
        return None  # Retourne None si indisponible
    raw_img = cam.getImage()  # Lit le buffer brut de pixels renvoyé par Webots
    if not raw_img:  # Vérifie que l'image n'est pas vide
        return None  # Retourne None si aucune image n'est prête
    width = cam.getWidth()  # Récupère la largeur de l'image en pixels
    height = cam.getHeight()  # Récupère la hauteur de l'image en pixels
    if width <= 0 or height <= 0:  # Vérifie que les dimensions sont valides
        return None  # Retourne None si dimensions invalides
    frame_bgra = np.frombuffer(raw_img, dtype=np.uint8).reshape((height, width, 4))  # Forme le tableau BGRA
    return cv2.cvtColor(frame_bgra, cv2.COLOR_BGRA2BGR)  # Convertit BGRA vers BGR pour OpenCV et YOLO


try:  # Bloc principal protégé pour couper les moteurs proprement à l'arrêt
    while robot.step(timestep) != -1:  # Boucle principale exécutée à chaque pas de simulation Webots
        dt = timestep / 1000.0  # Convertit le pas de temps de millisecondes en secondes
        t = robot.getTime()  # Récupère le temps écoulé dans la simulation (en secondes)

        if gps is None or imu is None or gyro is None:  # Vérifie que tous les capteurs critiques existent
            continue  # Passe au pas suivant si un capteur manque

        pos = np.array(gps.getValues(), dtype=float)  # Lit la position [x, y, z] actuelle du drone
        roll, pitch, yaw = imu.getRollPitchYaw()  # Lit les angles d'Euler (roulis, tangage, lacet) en rad
        wx, wy, wz = gyro.getValues()  # Lit les vitesses angulaires autour des axes du corps

        # Sécurité anti-explosion physique : coupe les moteurs si le drone est projeté hors zone
        if np.any(np.isnan(pos)) or abs(pos[0]) > 500.0 or abs(pos[1]) > 500.0 or abs(pos[2]) > 500.0:
            for motor in motors:
                if motor is not None:
                    motor.setVelocity(0.0)
            continue

        if target_yaw is None:  # Au tout premier pas utile
            target_yaw = yaw  # Fixe l'orientation yaw initiale comme cap cible

        if prev_pos is None:  # Au tout premier pas utile
            prev_pos = pos.copy()  # Initialise la position précédente
            vel_filtered = np.zeros(3, dtype=float)  # Initialise la vitesse filtrée à zéro

        vel_raw = (pos - prev_pos) / max(dt, 1e-6)  # Calcule la vitesse instantanée par dérivation finie
        vel_filtered = alpha * vel_raw + (1.0 - alpha) * vel_filtered  # Applique le filtre passe-bas
        prev_pos = pos.copy()  # Met à jour la position précédente pour le prochain pas

        # --- Gestion des waypoints de patrouille ---
        goal_x, goal_y = pos[0], pos[1]  # Par défaut, la cible horizontale est la position actuelle
        if ENABLE_PATROL and len(waypoints) > 0:  # Si la patrouille est active et qu'il y a des points
            goal_x, goal_y = waypoints[wp_index]  # Récupère les coordonnées (x, y) du waypoint courant
            dist_xy = float(np.hypot(goal_x - pos[0], goal_y - pos[1]))  # Calcule la distance euclidienne 2D
            if dist_xy <= WAYPOINT_REACH_RADIUS:  # Si le drone est assez proche du waypoint
                if wp_reached_since is None:  # Première fois qu'il entre dans la zone d'arrivée
                    wp_reached_since = t  # Enregistre l'instant d'arrivée
                elif (t - wp_reached_since) >= WAYPOINT_HOLD_S:  # Si le temps d'attente est écoulé
                    wp_index = (wp_index + 1) % len(waypoints)  # Passe au waypoint suivant (en boucle)
                    wp_reached_since = None  # Réinitialise le chronomètre d'arrivée
                    goal_x, goal_y = waypoints[wp_index]  # Met immédiatement à jour la cible (x, y)
            else:  # Si le drone est encore hors du rayon d'arrivée
                wp_reached_since = None  # Réinitialise le chronomètre d'attente

        # Conversion erreur mondiale (dx, dy) -> repère corps du drone via yaw
        err_x_world = goal_x - pos[0]  # Erreur de position en X dans le repère monde
        err_y_world = goal_y - pos[1]  # Erreur de position en Y dans le repère monde
        cos_y = np.cos(yaw)  # Cosinus de l'angle yaw courant
        sin_y = np.sin(yaw)  # Sinus de l'angle yaw courant
        err_body_x = cos_y * err_x_world + sin_y * err_y_world  # Erreur longitudinale dans le repère drone
        err_body_y = -sin_y * err_x_world + cos_y * err_y_world  # Erreur latérale dans le repère drone

        vel_body_x = cos_y * vel_filtered[0] + sin_y * vel_filtered[1]  # Vitesse longitudinale (repère drone)
        vel_body_y = -sin_y * vel_filtered[0] + cos_y * vel_filtered[1]  # Vitesse latérale (repère drone)

        # Rampe douce sur les 0.5 premières secondes appliquée uniquement à la correction PID
        ramp = float(np.clip(t / 0.5, 0.0, 1.0))  # Monte progressivement de 0.0 à 1.0 sur 0.5 s

        z_error = target_z - pos[2]  # Calcule l'écart d'altitude entre consigne et mesure
        z_integral_candidate = float(np.clip(z_integral + z_error * dt, -5.0, 5.0))  # Calcule l'intégrale bornée

        # Sinon les moteurs démarrent presque à zéro et le drone perd de l'altitude.
        # La rampe agit uniquement sur la correction PID.
        pid_z_correction = (
            Kp_z * z_error
            + Ki_z * z_integral_candidate
            - Kd_z * vel_filtered[2]
        )
        unsat_base = hover_speed + ramp * pid_z_correction

        # Anti-windup : on accepte l'intégrale si la commande n'est pas saturée,
        # ou si l'erreur aide à sortir de la saturation.
        if (
            0.0 < unsat_base < max_motor_speed
            or (unsat_base >= max_motor_speed and z_error < 0.0)
            or (unsat_base <= 0.0 and z_error > 0.0)
        ):
            z_integral = z_integral_candidate

        base_speed = float(np.clip(unsat_base, 0.0, max_motor_speed))  # Borne la vitesse de base des moteurs

        # Consignes d'inclinaison (pitch/roll) combinant patrouille + stabilisation d'assiette
        target_pitch = float(np.clip(-Kp_xy * err_body_x + Kd_xy * vel_body_x, -max_tilt_cmd, max_tilt_cmd)) * ramp  # Pitch cible
        target_roll = float(np.clip(Kp_xy * err_body_y - Kd_xy * vel_body_y, -max_tilt_cmd, max_tilt_cmd)) * ramp  # Roll cible

        # Erreurs angulaires ramenées dans [-pi, pi] pour éviter les discontinuités
        roll_error = (target_roll - roll + np.pi) % (2.0 * np.pi) - np.pi
        pitch_error = (target_pitch - pitch + np.pi) % (2.0 * np.pi) - np.pi

        # Correcteur PD d'assiette
        roll_cmd = float(np.clip(Kp_att * roll_error - Kd_rate * wx, -max_cmd_att, max_cmd_att))
        pitch_cmd = float(np.clip(Kp_att * pitch_error - Kd_rate * wy, -max_cmd_att, max_cmd_att))
        yaw_error = (target_yaw - yaw + np.pi) % (2.0 * np.pi) - np.pi  # Erreur angulaire normalisée dans [-pi, pi]
        yaw_cmd = float(np.clip(0.5 * yaw_error - Kd_yaw * wz, -1.5, 1.5))  # Commande de lacet (yaw)

        mixing = np.array([  # Mixage quadricoptère combinant poussée, roll, pitch et yaw
            base_speed + roll_cmd - pitch_cmd + yaw_cmd,  # Commande moteur 1
            base_speed + roll_cmd + pitch_cmd + yaw_cmd,  # Commande moteur 2
            base_speed - roll_cmd + pitch_cmd - yaw_cmd,  # Commande moteur 3
            base_speed - roll_cmd - pitch_cmd + yaw_cmd,  # Commande moteur 4
        ])  # Fin du vecteur de mixage

        mixing_clipped = np.clip(mixing, 0.0, max_motor_speed)  # Borne chaque moteur entre 0 et max_motor_speed
        motor_speeds = mixing_clipped * motor_signs  # Applique le signe de rotation propre à chaque hélice
        for motor, speed in zip(motors, motor_speeds):  # Associe chaque moteur à sa vitesse calculée
            if motor is not None:  # Vérifie que le moteur est valide
                motor.setVelocity(float(speed))  # Envoie la consigne de vitesse au moteur dans Webots

        # --- Pipeline Caméra + OpenCV + YOLO ---
        if camera is not None and (t - last_det_t) >= DETECTION_INTERVAL_S:  # Vérifie l'intervalle de détection
            last_det_t = t  # Mémorise l'instant de cette détection
            frame_bgr = get_camera_bgr(camera)  # Récupère l'image caméra convertie en BGR
            if frame_bgr is not None and model is not None:  # Vérifie que l'image et YOLO sont prêts
                results = model.predict(  # Lance l'inférence YOLO sur l'image courante
                    source=frame_bgr,  # Image d'entrée au format BGR
                    conf=CONF_THRESHOLD,  # Seuil de confiance minimal
                    verbose=False,  # Désactive les logs verbeux d'Ultralytics
                )  # Fin de l'appel model.predict
                detections = []  # Liste des détections retenues pour l'affichage console
                for r in results:  # Parcourt les résultats retournés par YOLO
                    if r.boxes is None:  # Ignore s'il n'y a aucune boîte détectée
                        continue  # Passe au résultat suivant
                    for box in r.boxes:  # Parcourt chaque boîte englobante détectée
                        cls_id = int(box.cls[0].item())  # Récupère l'identifiant numérique de classe COCO
                        cls_name = model.names.get(cls_id, str(cls_id))  # Convertit l'ID en nom de classe
                        conf = float(box.conf[0].item())  # Récupère le score de confiance (entre 0 et 1)
                        if cls_name in TARGET_CLASSES:  # Filtre uniquement les classes ciblées
                            label = normalize_label(cls_name)  # Formate le label (ex: "vehicle (truck)")
                            detections.append(f"{label} ({conf:.2f})")  # Ajoute le texte formaté à la liste
                            if SHOW_OPENCV_WINDOW and HAS_CV2:  # Si l'affichage OpenCV est actif
                                x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())  # Coordonnées du rectangle en pixels
                                cv2.rectangle(frame_bgr, (x1, y1), (x2, y2), (0, 255, 0), 2)  # Dessine le cadre vert
                                cv2.putText(  # Écrit l'étiquette et le score au-dessus du cadre
                                    frame_bgr,  # Image sur laquelle dessiner le texte
                                    f"{label} {conf:.2f}",  # Texte affiché (classe + confiance)
                                    (x1, max(15, y1 - 6)),  # Position du texte au-dessus du coin supérieur gauche
                                    cv2.FONT_HERSHEY_SIMPLEX,  # Police OpenCV standard
                                    0.5,  # Échelle de la police
                                    (0, 255, 0),  # Couleur verte (BGR)
                                    2,  # Épaisseur du trait
                                )  # Fin de cv2.putText

                if detections:  # S'il y a au moins une détection ciblée sur cette image
                    print(f"[{name}][YOLO t={t:.2f}s] Détecté : {', '.join(detections)}")  # Affiche le résumé

                if SHOW_OPENCV_WINDOW and HAS_CV2:  # Si la fenêtre OpenCV doit être affichée
                    cv2.imshow(f"{name}_camera", frame_bgr)  # Affiche ou met à jour la fenêtre du drone
                    cv2.waitKey(1)  # Rafraîchit l'interface graphique OpenCV pendant 1 ms

        if t - last_log_t >= 0.1:  # Affiche la télémétrie toutes les 0.1 s environ
            last_log_t = t  # Met à jour le dernier instant de log
            print(  # Affiche l'état complet du drone dans la console Webots
                f"[{name}] t={t:.2f}s | wp={wp_index} | "  # Temps et index du waypoint actif
                f"x={pos[0]:.2f} y={pos[1]:.2f} z={pos[2]:.3f} | "  # Position 3D actuelle
                f"vz={vel_filtered[2]:.3f} | "  # Vitesse verticale filtrée
                f"roll={roll:.3f} | "  # Angle de roulis actuel
                f"pitch={pitch:.3f} | "  # Angle de tangage actuel
                f"base={base_speed:.2f}"  # Vitesse moteur de base
            )  # Fin du print de télémétrie
finally:  # Exécuté à l'arrêt ou au reset de la simulation
    for motor in motors:  # Parcourt tous les moteurs
        if motor is not None:  # Vérifie que le moteur existe
            motor.setVelocity(0.0)  # Coupe la rotation des moteurs par sécurité
    if HAS_CV2 and SHOW_OPENCV_WINDOW:  # Si des fenêtres OpenCV avaient été ouvertes
        cv2.destroyAllWindows()  # Ferme proprement toutes les fenêtres OpenCV
