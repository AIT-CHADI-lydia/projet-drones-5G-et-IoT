
# object_tracker.py
# Localisation et suivi des objets dans Webots

import numpy as np
from collections import deque

import config


class ObjectTracker:

    def __init__(self, supervisor, drone_name):

        self.supervisor = supervisor
        self.drone_name = drone_name

        self.role = config.DRONE_ROLES.get(
            drone_name, "UNKNOWN"
        )

        self.zone = config.DRONE_ZONES.get(
            drone_name, "unknown"
        )

        self.enabled = config.ENABLE_OBJECT_TRACKING

        self.object_nodes = {}
        self.tracks = {}

        self.last_update_t = -float("inf")

        if self.enabled:
            self._initialize_objects()

    # ========================================================
    # INITIALISATION DES OBJETS
    # ========================================================

    def _initialize_objects(self):

        for object_id, object_class in config.TRACKED_OBJECTS.items():

            node = self.supervisor.getFromDef(object_id)

            if node is None:

                print(
                    f"[{self.drone_name}][TRACKER] "
                    f"Objet {object_id} introuvable"
                )

                continue

            self.object_nodes[object_id] = {
                "node": node,
                "class": object_class,
            }

            print(
                f"[{self.drone_name}][TRACKER] "
                f"Objet {object_id} initialise "
                f"({object_class})"
            )

    # ========================================================
    # RECUPERATION DE LA POSITION
    # ========================================================

    def _get_object_position(self, node):

        try:

            position = np.asarray(
                node.getPosition(),
                dtype=float
            )

            if position.shape != (3,):
                return None

            if not np.all(np.isfinite(position)):
                return None

            return position

        except Exception:
            return None

    # ========================================================
    # DETERMINATION DE LA ZONE REELLE
    # ========================================================

    def _get_object_zone(self, position):

        x = float(position[0])
        y = float(position[1])

        for zone_name, zone_info in config.INDUSTRIAL_ZONES.items():

            x_min, x_max = zone_info["x_bounds"]
            y_min, y_max = zone_info["y_bounds"]

            if not (x_min <= x <= x_max):
                continue

            if zone_name == "autorisee":

                if y_min <= y < config.ZONE_BOUNDARY_Y:
                    return "autorisee"

            elif zone_name == "interdite":

                if config.ZONE_BOUNDARY_Y <= y <= y_max:
                    return "interdite"

        return "hors_zone"

    # ========================================================
    # PORTEE LOCALE D'OBSERVATION
    # ========================================================

    def _is_observable(self, drone_pos, object_pos):

        distance = float(
            np.linalg.norm(
                object_pos[:2] - drone_pos[:2]
            )
        )

        if not config.ENABLE_LOCAL_OBSERVATION_FILTER:
            return True, distance

        observable = (
            distance <= config.OBJECT_DETECTION_RANGE_M
        )

        return observable, distance

    # ========================================================
    # ESTIMATION DE LA VITESSE
    # ========================================================

    def _estimate_velocity(
        self,
        object_id,
        position,
        sim_t
    ):

        previous_track = self.tracks.get(object_id)

        if previous_track is None:

            return np.zeros(3, dtype=float), False

        previous_position = np.asarray(
            previous_track["position"],
            dtype=float
        )

        previous_t = previous_track["last_seen"]

        dt = sim_t - previous_t

        if dt <= 1e-6:

            return np.asarray(
                previous_track["velocity"],
                dtype=float
            ), previous_track["velocity_valid"]

        if dt > config.OBJECT_TRACK_TIMEOUT_S:

            return np.zeros(3, dtype=float), False

        # Estimation par difference de positions
        raw_velocity = (
            position - previous_position
        ) / dt

        if not previous_track["velocity_valid"]:
            return raw_velocity, True

        previous_velocity = np.asarray(
            previous_track["velocity"],
            dtype=float
        )

        alpha = config.OBJECT_VELOCITY_ALPHA

        alpha = float(np.clip(alpha, 0.0, 1.0))

        # Filtrage de la vitesse
        velocity = (
            alpha * raw_velocity
            + (1.0 - alpha) * previous_velocity
        )

        return velocity, True

    # ========================================================
    # DIRECTION DU DEPLACEMENT
    # ========================================================

    def _get_motion_direction(
        self,
        position,
        velocity,
        velocity_valid
    ):

        if not velocity_valid:
            return "UNKNOWN"

        speed = float(
            np.linalg.norm(velocity[:2])
        )

        if speed < config.OBJECT_MIN_MOVING_SPEED_M_S:
            return "STATIC"

        vy = float(velocity[1])

        threshold = config.RISK_MIN_APPROACH_SPEED_M_S

        if vy > threshold:
            return "TOWARDS_RESTRICTED_ZONE"

        if vy < -threshold:
            return "TOWARDS_AUTHORIZED_ZONE"

        return "PARALLEL_TO_BOUNDARY"

    # ========================================================
    # MISE A JOUR D'UN OBJET
    # ========================================================

    def _update_track(
        self,
        object_id,
        object_class,
        position,
        distance,
        sim_t
    ):

        previous_track = self.tracks.get(object_id)

        velocity, velocity_valid = self._estimate_velocity(
            object_id,
            position,
            sim_t
        )

        speed = float(
            np.linalg.norm(velocity[:2])
        )

        zone = self._get_object_zone(position)

        direction = self._get_motion_direction(
            position,
            velocity,
            velocity_valid
        )

        distance_to_boundary = abs(
            float(position[1])
            - config.ZONE_BOUNDARY_Y
        )

        # Recuperation ou creation de l'historique

        if previous_track is None:

            history = deque(
                maxlen=config.OBJECT_HISTORY_SIZE
            )

            previous_zone = zone

        else:

            history = previous_track["history"]

            previous_zone = previous_track["zone"]

        history.append({
            "t": float(sim_t),
            "position": position.tolist(),
        })

        # Detection d'un changement de zone

        zone_changed = previous_zone != zone

        crossed_into_restricted = (
            previous_zone == "autorisee"
            and zone == "interdite"
        )

        crossed_into_authorized = (
            previous_zone == "interdite"
            and zone == "autorisee"
        )

        track = {
            "object_id": object_id,
            "class": object_class,

            "position": position.tolist(),
            "velocity": velocity.tolist(),

            "velocity_valid": bool(velocity_valid),
            "speed": speed,

            "zone": zone,
            "previous_zone": previous_zone,
            "zone_changed": zone_changed,

            "crossed_into_restricted": (
                crossed_into_restricted
            ),

            "crossed_into_authorized": (
                crossed_into_authorized
            ),

            "direction": direction,

            "moving": (
                bool(
                    speed >=
                    config.OBJECT_MIN_MOVING_SPEED_M_S
                )
                if velocity_valid else None
            ),

            "distance_to_boundary": (
                distance_to_boundary
            ),

            "distance_to_drone": float(distance),

            "observer": self.drone_name,
            "observer_role": self.role,
            "observer_zone": self.zone,

            "position_source": "SUPERVISOR",
            "visual_confirmed": False,

            "visible": True,

            "last_seen": float(sim_t),
            "history": history,
        }

        self.tracks[object_id] = track

        # Affichage des changements de zone

        if zone_changed:

            print(
                f"[{self.drone_name}][TRACKER] "
                f"{object_id} : "
                f"{previous_zone} -> {zone}"
            )

        if crossed_into_restricted:

            print(
                f"[{self.drone_name}][TRACKER] "
                f"FRANCHISSEMENT : {object_id}"
            )

    # ========================================================
    # SUPPRESSION DES OBSERVATIONS ANCIENNES
    # ========================================================

    def _remove_stale_tracks(self, sim_t):

        stale_objects = []

        for object_id, track in self.tracks.items():

            age = sim_t - track["last_seen"]

            if age > config.OBJECT_TRACK_TIMEOUT_S:

                stale_objects.append(object_id)

        for object_id in stale_objects:

            del self.tracks[object_id]

            print(
                f"[{self.drone_name}][TRACKER] "
                f"Cible perdue : {object_id}"
            )

    # ========================================================
    # CONVERSION EN FORMAT COMPATIBLE MQTT
    # ========================================================

    def _serialize_track(self, track):

        data = {
            key: value
            for key, value in track.items()
            if key != "history"
        }

        data["history"] = list(track["history"])

        return data

    # ========================================================
    # BOUCLE PRINCIPALE DU TRACKER
    # ========================================================

    def update(self, drone_position, sim_t):

        if not self.enabled:
            return []

        if (
            sim_t - self.last_update_t
            < config.OBJECT_TRACKING_INTERVAL_S
        ):

            return self.get_visible_objects()

        self.last_update_t = sim_t

        drone_pos = np.asarray(
            drone_position,
            dtype=float
        )

        if drone_pos.shape != (3,):
            return []

        if not np.all(np.isfinite(drone_pos)):
            return []

        # Supprimer les observations trop anciennes
        self._remove_stale_tracks(sim_t)

        # Marquer les anciennes observations
        # comme non actualisees

        for track in self.tracks.values():

            track["visible"] = False

        # Parcours des objets declares dans config.py

        for object_id, object_info in self.object_nodes.items():

            node = object_info["node"]
            object_class = object_info["class"]

            position = self._get_object_position(node)

            if position is None:
                continue

            observable, distance = self._is_observable(
                drone_pos,
                position
            )

            if not observable:
                continue

            self._update_track(
                object_id,
                object_class,
                position,
                distance,
                sim_t
            )

        return self.get_visible_objects()

    # ========================================================
    # OBJETS ACTUELLEMENT OBSERVABLES
    # ========================================================

    def get_visible_objects(self):

        return [
            self._serialize_track(track)

            for track in self.tracks.values()

            if track["visible"]
        ]

    # ========================================================
    # TOUS LES OBJETS MEMORISES
    # ========================================================

    def get_all_tracks(self):

        return [
            self._serialize_track(track)

            for track in self.tracks.values()
        ]

    # ========================================================
    # RECUPERATION D'UN OBJET SPECIFIQUE
    # ========================================================

    def get_object(self, object_id):

        track = self.tracks.get(object_id)

        if track is None:
            return None

        return self._serialize_track(track)

    # ========================================================
    # OBJET OBSERVABLE LE PLUS PROCHE
    # ========================================================

    def get_nearest_object(self):

        visible_objects = self.get_visible_objects()

        if not visible_objects:
            return None

        return min(
            visible_objects,
            key=lambda obj: obj["distance_to_drone"]
        )

    # ========================================================
    # REINITIALISATION DU TRACKER
    # ========================================================

    def reset(self):

        self.tracks.clear()

        self.last_update_t = -float("inf")

        print(
            f"[{self.drone_name}][TRACKER] "
            "Reinitialisation"
        )
