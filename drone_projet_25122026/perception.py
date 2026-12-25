# perception.py
# Traitement caméra OpenCV, YOLO et association des objets

import time
import numpy as np
import config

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


class PerceptionSystem:

    def __init__(self, drone_name: str, camera, supervisor=None):

        self.name = drone_name
        self.camera = camera
        self.supervisor = supervisor
        self._projection_state = None

        self.role = config.DRONE_ROLES.get(
            drone_name, "UNKNOWN"
        )

        self.zone = config.DRONE_ZONES.get(
            drone_name, "unknown"
        )

        self.window_name = f"{drone_name} - Camera & YOLO"

        self.last_det_t = -config.DETECTION_INTERVAL_S

        self.last_annotated_frame = None
        self.last_detections = []
        self.visual_history = {}
        self.last_camera_ok_t = None
        self.camera_failure_since = None
        self.last_inference_ok = None
        self.iot_evidence = {}

        self.model = (
            self._load_model()
            if config.ENABLE_PERCEPTION
            else None
        )

        if (
            config.SHOW_OPENCV_WINDOW
            and HAS_CV2
            and self.camera is not None
        ):
            cv2.namedWindow(
                self.window_name,
                cv2.WINDOW_NORMAL
            )

    # ========================================================
    # CHARGEMENT DU MODELE YOLO
    # ========================================================

    def _load_model(self):

        if not HAS_YOLO:

            print(
                f"[{self.name}] Ultralytics non installe."
            )

            return None

        try:

            model = YOLO(config.YOLO_MODEL_PATH)

            print(
                f"[{self.name}] Modele YOLO charge : "
                f"{config.YOLO_MODEL_PATH}"
            )

            return model

        except Exception as exc:

            print(
                f"[{self.name}] Erreur YOLO : {exc}"
            )

            return None

    # ========================================================
    # NORMALISATION DES CLASSES
    # ========================================================

    @staticmethod
    def _normalize_label(label: str) -> str:

        if label in {
            "car",
            "motorcycle",
            "bus",
            "truck"
        }:

            return f"vehicle ({label})"

        return label

    # ========================================================
    # RECUPERATION DE L'IMAGE CAMERA
    # ========================================================

    def _get_camera_bgr(self):

        if self.camera is None or not HAS_CV2:
            return None

        raw_img = self.camera.getImage()

        if not raw_img:
            return None

        width = self.camera.getWidth()
        height = self.camera.getHeight()

        if width <= 0 or height <= 0:
            return None

        frame = np.frombuffer(
            raw_img,
            dtype=np.uint8
        )

        if frame.size != width * height * 4:
            return None

        frame_bgra = frame.reshape(
            (height, width, 4)
        )

        return cv2.cvtColor(
            frame_bgra,
            cv2.COLOR_BGRA2BGR
        )

    # ========================================================
    # PREPARATION DE L'AFFICHAGE
    # ========================================================

    @staticmethod
    def _prepare_display_frame(frame_bgr):

        if frame_bgr is None or not HAS_CV2:
            return None

        if (
            config.DISPLAY_SCALE != 1.0
            and config.DISPLAY_SCALE > 0
        ):

            new_w = max(
                1,
                int(
                    frame_bgr.shape[1]
                    * config.DISPLAY_SCALE
                )
            )

            new_h = max(
                1,
                int(
                    frame_bgr.shape[0]
                    * config.DISPLAY_SCALE
                )
            )

            return cv2.resize(
                frame_bgr,
                (new_w, new_h),
                interpolation=cv2.INTER_AREA
            )

        return frame_bgr

    # ========================================================
    # ASSOCIATION YOLO / OBJETS SUIVIS
    # ========================================================

    # Decalage du point d'ancrage par rapport a la position suivie.
    # Calibrage sur les logs du monde actuel : PERSON_01/02 ont deja
    # une coordonnee z proche de 1.3 m. Aucun ajout de hauteur.
    # Les autres classes restent provisoires jusqu'a leur calibrage.
    _DEFAULT_VISUAL_ANCHOR_Z_M = {"person": 0.0}

    def _get_camera_projection(self):
        """Parametres intrinseques et pose MONDE de la camera Webots.

        Camera planaire, pixels carres, repere FLU : +X devant,
        +Y a gauche, +Z en haut. Aucune orientation de drone codee en dur.
        """
        try:
            if self.supervisor is None or self.camera is None:
                raise RuntimeError("Supervisor ou camera non transmis")
            # Recuperer le tag numerique via l'API native Webots.
            # Camera.tag n'est pas disponible dans cette version.
            from controller.wb import wb

            camera_name = self.camera.getName()
            camera_tag = wb.wb_robot_get_device(camera_name.encode("utf-8"))
            if not camera_tag:
                raise RuntimeError(f"Camera introuvable : {camera_name}")

            node = self.supervisor.getFromDevice(camera_tag)
            if node is None:
                raise RuntimeError("Noeud Camera inaccessible")
            origin = np.asarray(node.getPosition(), dtype=float)
            rotation = np.asarray(node.getOrientation(), dtype=float).reshape(3, 3)
            width = int(self.camera.getWidth())
            height = int(self.camera.getHeight())
            hfov = float(self.camera.getFov())
            if (origin.shape != (3,) or not np.all(np.isfinite(origin))
                    or not np.all(np.isfinite(rotation))
                    or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-4)
                    or not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-4)
                    or width <= 0 or height <= 0
                    or not 0.0 < hfov < np.pi):
                raise ValueError("Pose ou parametres camera invalides")
            focal = width / (2.0 * np.tan(hfov / 2.0))
            if self._projection_state != "READY":
                print(f"[{self.name}][GEOMETRY] Projection camera active "
                      f"({width}x{height}, FOV={hfov:.3f} rad)")
            self._projection_state = "READY"
            return origin, rotation, width, height, focal
        except Exception as exc:
            if self._projection_state != "UNAVAILABLE":
                print(f"[{self.name}][GEOMETRY] Projection indisponible : {exc}. "
                      "Aucune confirmation geometrique.")
            self._projection_state = "UNAVAILABLE"
            return None

    @staticmethod
    def _project_world_point(point, projection):
        """Renvoie le pixel (u, v), ou None si le point est hors image."""
        origin, rotation, width, height, focal = projection
        x, y, z = rotation.T @ (np.asarray(point, dtype=float) - origin)
        if not np.all(np.isfinite([x, y, z])) or x <= 1e-6:
            return None
        u = (width - 1) / 2.0 - focal * y / x
        v = (height - 1) / 2.0 - focal * z / x
        if not (0 <= u < width and 0 <= v < height):
            return None
        return float(u), float(v)

    @staticmethod
    def _local_candidates(tracked_objects, object_class, observer, sim_t, max_age):
        candidates = []
        for obj in tracked_objects:
            if (not obj.get("visible", False)
                    or obj.get("class") != object_class
                    or obj.get("observer") != observer
                    or not obj.get("object_id")):
                continue
            try:
                age = sim_t - float(obj["last_seen"])
                position = np.asarray(obj["position"], dtype=float)
                if (not 0 <= age <= max_age or position.shape != (3,)
                        or not np.all(np.isfinite(position))):
                    continue
            except (KeyError, TypeError, ValueError):
                continue
            candidates.append(obj)
        return candidates

    def _project_object(self, obj, sim_t, projection, anchor_z):
        # Extrapolation courte jusqu'a l'instant de l'image YOLO,
        # uniquement si la vitesse locale est valide.
        point = np.asarray(obj["position"], dtype=float).copy()
        age = sim_t - float(obj["last_seen"])
        if obj.get("velocity_valid", False):
            try:
                velocity = np.asarray(obj["velocity"], dtype=float)
                if velocity.shape == (3,) and np.all(np.isfinite(velocity)):
                    point += age * velocity
            except (KeyError, TypeError, ValueError):
                pass
        point[2] += float(anchor_z)
        return self._project_world_point(point, projection)

    @staticmethod
    def _pixel_inside_bbox(pixel, det):
        try:
            x1, y1, x2, y2 = map(float, det["bbox"])
            if not np.all(np.isfinite([x1, y1, x2, y2])):
                return False
            if x2 <= x1 or y2 <= y1:
                return False
            u, v = pixel
            return x1 <= u <= x2 and y1 <= v <= y2
        except (KeyError, TypeError, ValueError):
            return False

    def _bind_detection(self, det, obj, confirmed=False, pixel=None):
        det.update({
            "object_id": obj["object_id"],
            "position": obj["position"],
            "velocity": obj.get("velocity"),
            "velocity_valid": obj.get("velocity_valid", False),
            "speed": obj.get("speed", 0.0),
            "zone": obj.get("zone", "unknown"),
            "zone_source": "OBJECT_POSITION",
            "direction": obj.get("direction", "UNKNOWN"),
            "moving": obj.get("moving"),
            "distance_to_boundary": obj.get("distance_to_boundary"),
            "distance_to_drone": obj.get("distance_to_drone"),
            "position_source": "SUPERVISOR",
            "association_status": "CONFIRMED" if confirmed else "PROVISIONAL",
            "association_method": ("YOLO_SUPERVISOR_PROJECTION" if confirmed
                                   else "UNIQUE_CLASS_AND_RANGE"),
            "visual_confirmed": bool(confirmed),
            "last_seen": obj["last_seen"],
            "crossed_into_restricted": obj.get("crossed_into_restricted", False),
        })
        if pixel is not None:
            det["projected_center"] = list(pixel)
            x1, y1, x2, y2 = map(float, det["bbox"])
            center = np.array([(x1 + x2) / 2, (y1 + y2) / 2])
            det["projection_error_px"] = float(np.linalg.norm(np.asarray(pixel) - center))

    def _log_person_projection(self, detections, tracked_objects, projection, sim_t, max_age):
        """Diagnostic uniquement : aucune modification des associations."""
        if not getattr(config, "DEBUG_PERSON_PROJECTION", True) or projection is None:
            return

        persons = [d for d in detections if d.get("class") == "person"]
        if not persons:
            return

        origin, rotation, width, height, focal = projection
        boxes = [(d.get("bbox"), round(float(d.get("conf", 0.0)), 2))
                 for d in persons]
        print(f"[{self.name}][GEOMETRY_DEBUG t={sim_t:.2f}s] "
              f"camera_world={np.round(origin, 3).tolist()} "
              f"rotation={np.round(rotation, 4).tolist()} "
              f"focal={focal:.2f} YOLO_boxes={boxes}")

        candidates = self._local_candidates(tracked_objects, "person", self.name,
                                            sim_t, max_age)
        if not candidates:
            available = [(o.get("object_id"), o.get("observer"), o.get("visible"),
                          o.get("last_seen"), o.get("position"))
                         for o in tracked_objects if o.get("class") == "person"]
            print(f"[{self.name}][GEOMETRY_DEBUG] AUCUN_CANDIDAT "
                  f"max_age={max_age:.2f}s tracks={available}")

        def pixel(depth, right, up):
            if not np.all(np.isfinite([depth, right, up])) or depth <= 1e-6:
                return "DERRIERE"
            u = (width - 1) / 2.0 + focal * right / depth
            v = (height - 1) / 2.0 - focal * up / depth
            return [round(float(u), 1), round(float(v), 1)]

        for obj in candidates:
            position = np.asarray(obj["position"], dtype=float).copy()
            age = sim_t - float(obj["last_seen"])
            if obj.get("velocity_valid", False):
                try:
                    velocity = np.asarray(obj["velocity"], dtype=float)
                    if velocity.shape == (3,) and np.all(np.isfinite(velocity)):
                        position += age * velocity
                except (KeyError, TypeError, ValueError):
                    pass
            projections = []
            for offset in (0.0, 0.85, 1.7):
                point = position + np.array([0.0, 0.0, offset])
                x, y, z = rotation.T @ (point - origin)
                # FLU = hypothese actuelle. L'autre convention est imprimee
                # uniquement pour comparaison; elle ne confirme aucun objet.
                projections.append({
                    "dz": offset,
                    "local": np.round([x, y, z], 3).tolist(),
                    "FLU": pixel(x, -y, z),
                    "OPT_MINUS_Z": pixel(-z, x, y),
                })
            print(f"[{self.name}][GEOMETRY_DEBUG] ID={obj['object_id']} "
                  f"world={np.round(position, 3).tolist()} "
                  f"age={age:.3f}s projections={projections}")

    def associate_detections(self, detections, tracked_objects, sim_t):
        """Associer YOLO et positions simulees sans confirmer par classe seule.

        CONFIRMED : detection reelle + projection dans une unique boite
        compatible + un seul objet dans cette boite + seuil de confiance.
        Ne signifie pas une identification autonome sans Supervisor.
        """
        tracked_objects = list(tracked_objects or [])
        detections = list(detections or [])
        projection = self._get_camera_projection() if detections else None
        anchors = getattr(config, "VISUAL_OBJECT_ANCHOR_Z_M",
                          self._DEFAULT_VISUAL_ANCHOR_Z_M)
        max_age = min(float(config.OBJECT_TRACK_TIMEOUT_S),
                      max(0.30, 2.0 * float(config.OBJECT_TRACKING_INTERVAL_S)))
        self._log_person_projection(detections, tracked_objects, projection,
                                    sim_t, max_age)
        associated = []
        edges = {}
        reverse_edges = {}
        geometry_classes = set()
        for i, original in enumerate(detections):
            det = dict(original)
            det.update({
                "object_id": None, "position": None, "velocity": None,
                "velocity_valid": False, "zone": "unknown",
                "zone_source": "UNKNOWN", "position_source": "UNKNOWN",
                "visual_detected": True, "visual_confirmed": False,
                "association_status": "UNMATCHED", "association_method": None,
                "observer": self.name, "observer_role": self.role,
                "observer_zone": self.zone, "t": float(sim_t),
                "projected_center": None, "projection_error_px": None,
            })
            associated.append(det)
            cls = det.get("class", "unknown")
            if projection is None or cls not in anchors:
                continue
            try:
                anchor_z = float(anchors[cls])
                if not np.isfinite(anchor_z):
                    continue
            except (TypeError, ValueError):
                continue
            geometry_classes.add(cls)
            candidates = self._local_candidates(tracked_objects, cls, self.name,
                                                sim_t, max_age)
            edges[i] = []
            for obj in candidates:
                pixel = self._project_object(obj, sim_t, projection, anchor_z)
                if pixel is not None and self._pixel_inside_bbox(pixel, det):
                    oid = obj["object_id"]
                    edges[i].append((obj, pixel))
                    reverse_edges.setdefault(oid, set()).add(i)

        # Aucun choix arbitraire si deux personnes se superposent dans une
        # boite, ou si un objet correspond a plusieurs boites du meme frame.
        for i, det in enumerate(associated):
            cls = det.get("class", "unknown")
            if i in edges:
                matches = edges[i]
                if not matches:
                    continue
                if len(matches) != 1:
                    det["association_status"] = "AMBIGUOUS"
                    continue
                obj, pixel = matches[0]
                if len(reverse_edges[obj["object_id"]]) != 1:
                    det["association_status"] = "AMBIGUOUS"
                    continue
                confidence = float(det.get("conf", 0.0))
                confirmed = (np.isfinite(confidence)
                             and float(config.CONF_THRESHOLD) <= confidence <= 1.0)
                self._bind_detection(det, obj, confirmed=confirmed, pixel=pixel)
                if not confirmed:
                    det["association_method"] = "PROJECTION_LOW_CONFIDENCE"
            elif cls not in geometry_classes:
                # Compatibilite avec l'ancien suivi : jamais une preuve
                # visuelle, meme apres plusieurs detections.
                candidates = self._local_candidates(
                    tracked_objects, cls, self.name, sim_t,
                    float(config.OBJECT_TRACK_TIMEOUT_S))
                same_class_count = sum(d.get("class") == cls for d in detections)
                if len(candidates) == 1 and same_class_count == 1:
                    self._bind_detection(det, candidates[0])
                elif len(candidates) > 1 or same_class_count > 1:
                    det["association_status"] = "AMBIGUOUS"

        # Compteur de frames geometriquement confirmees, pas de simple
        # repetition du nom de classe. MissionManager impose en plus
        # deux horodatages distincts avant de valider le handover.
        seen = set()
        for det in associated:
            oid = det.get("object_id")
            det["visual_confidence"] = float(det.get("conf", 0.0))
            det["needs_cross_check"] = False
            det["visual_evidence_count"] = 0
            if oid is None:
                continue
            det["needs_cross_check"] = (
                config.ENABLE_CROSS_CHECK and
                config.CROSS_CHECK_LOW_CONFIDENCE <= det["visual_confidence"] < config.CROSS_CHECK_HIGH_CONFIDENCE
            )
            if not det["visual_confirmed"]:
                continue
            seen.add(oid)
            previous = self.visual_history.get(oid)
            count = 1
            if previous:
                elapsed = sim_t - previous["t"]
                if 0 < elapsed <= 2 * config.DETECTION_INTERVAL_S:
                    count = previous["count"] + 1
                elif elapsed == 0:
                    count = previous["count"]
            self.visual_history[oid] = {"t": sim_t, "count": count}
            det["visual_evidence_count"] = count
        self.visual_history = {k: v for k, v in self.visual_history.items() if k in seen}
        return associated

    # ========================================================
    # FUSION DES OBSERVATIONS
    # ========================================================

    def fuse_observations(self, tracked_objects, detections=None, sim_t=None):
        if detections is None:
            detections = self.get_last_detections(sim_t)
        if sim_t is not None:
            detections = [d for d in detections if 0 <= sim_t - d.get("t", sim_t) <= config.CROSS_CHECK_MAX_OBSERVATION_AGE_S]

        fused_objects = []

        associated = {
            det["object_id"]: det

            for det in detections

            if det.get("object_id") is not None
            and det.get("association_status") in {
                "PROVISIONAL",
                "CONFIRMED"
            }
        }

        for obj in tracked_objects:

            fused = dict(obj)

            object_id = obj.get("object_id")

            fused["visual_detected"] = False
            fused["visual_confirmed"] = False
            fused["association_status"] = "UNMATCHED"

            fused["visual_confidence"] = None
            fused["needs_cross_check"] = False
            fused["visual_evidence_count"] = 0
            fused["conf"] = None
            fused["bbox"] = None
            fused["center"] = None

            if object_id in associated:

                det = associated[object_id]

                fused.update({
                    "visual_detected": True,

                    "visual_confirmed": det.get(
                        "visual_confirmed", False
                    ),

                    "association_status": det.get(
                        "association_status"
                    ),

                    "association_method": det.get(
                        "association_method"
                    ),

                    "visual_confidence": det.get("visual_confidence", det.get("conf")),
                    "needs_cross_check": det.get("needs_cross_check", False),
                    "visual_evidence_count": det.get("visual_evidence_count", 0),
                    "conf": det.get("conf"),
                    "bbox": det.get("bbox"),
                    "center": det.get("center"),

                    "visual_t": det.get("t"),
                    "projected_center": det.get("projected_center"),
                    "projection_error_px": det.get("projection_error_px"),
                })

            fused_objects.append(fused)

        return fused_objects

    @staticmethod
    def cross_check_observations(local_objects, remote_objects, sim_t):
        """Corroboration de deux detections, sans pretendre identifier la cible par geometrie."""
        results = []
        for local in local_objects:
            if not local.get("visual_detected") or not local.get("object_id"):
                continue
            candidates = []
            for remote in remote_objects:
                if (remote.get("object_id") != local["object_id"] or
                    remote.get("class") != local.get("class") or
                    not remote.get("observer") or remote.get("observer") == local.get("observer") or
                    not remote.get("visual_detected")):
                    continue
                try:
                    ages = [sim_t - float(o["visual_t"]) for o in (local, remote)]
                    confs = [float(o["visual_confidence"]) for o in (local, remote)]
                except (KeyError, TypeError, ValueError):
                    continue
                if not all(0 <= a <= config.CROSS_CHECK_MAX_OBSERVATION_AGE_S for a in ages):
                    continue
                if not all(config.CROSS_CHECK_LOW_CONFIDENCE <= c <= 1 for c in confs):
                    continue
                candidates.append((remote, min(confs)))
            if candidates:
                remote, confidence = max(candidates, key=lambda item: item[1])
                results.append({"object_id": local["object_id"], "observers": [local.get("observer"), remote["observer"]],
                                "visual_confidence": confidence, "collaborative_confirmed": confidence >= config.CROSS_CHECK_HIGH_CONFIDENCE,
                                "visual_confirmed": False, "association_status": "CORROBORATED_PROVISIONAL", "t": sim_t})
        return results

    def get_perception_health(self, sim_t):
        """Etat caméra et traitement distincts; aucune détection n'est pas une panne."""
        unavailable = self.camera is None or not HAS_CV2
        failed = unavailable or (self.camera_failure_since is not None and
            sim_t - self.camera_failure_since >= config.CAMERA_FAILURE_TIMEOUT_S)
        camera_state = ("DISABLED" if not config.ENABLE_PERCEPTION else
                        "UNAVAILABLE" if failed else "DEGRADED" if self.camera_failure_since is not None else
                        "UNKNOWN" if self.last_camera_ok_t is None else "NORMAL")
        return {"camera_state": camera_state, "camera_ok": camera_state == "NORMAL",
                "yolo_ok": self.model is not None and self.last_inference_ok is True,
                "last_camera_ok_t": self.last_camera_ok_t, "t": sim_t}

    def ingest_iot_alerts(self, alerts, sim_t):
        """Conserver une copie des alertes, sans consommer la file MQTT."""
        now = time.time()
        for alert in alerts:
            if alert.get("source_kind") != "iot" or not alert.get("id_alerte"):
                continue
            try:
                age = now - float(alert.get("timestamp", alert.get("ts_unix")))
            except (TypeError, ValueError):
                continue
            if 0 <= age <= config.FUSION_IOT_MAX_AGE_S:
                self.iot_evidence.setdefault(str(alert["id_alerte"]), (sim_t, dict(alert)))
        self.iot_evidence = {k: v for k, v in self.iot_evidence.items()
            if 0 <= sim_t-v[0] <= config.FUSION_IOT_MAX_AGE_S and
            0 <= now-float(v[1].get("timestamp", v[1].get("ts_unix"))) <= config.FUSION_IOT_MAX_AGE_S}

    @staticmethod
    def _fusion_distance(a, b):
        try:
            if isinstance(a, dict): a = [a["x"], a["y"]]
            if isinstance(b, dict): b = [b["x"], b["y"]]
            a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
            if a.ndim != 1 or b.ndim != 1 or min(a.size, b.size) < 2:
                return float("inf")
            d = float(np.linalg.norm(a[:2]-b[:2]))
            return d if np.isfinite(d) else float("inf")
        except (TypeError, ValueError, KeyError):
            return float("inf")

    def fuse_multisensor(self, local_objects, remote_objects, sim_t, iot_alerts=None):
        """Fusion heuristique par identité simulée, proximité et fraîcheur.
        Ne transforme jamais une association provisoire en confirmation visuelle.
        """
        if not config.ENABLE_MULTISENSOR_FUSION:
            return [dict(o) for o in local_objects]
        self.ingest_iot_alerts(iot_alerts or [], sim_t)
        def valid(o, visual=False):
            try:
                age = sim_t - float(o["visual_t" if visual else "last_seen"])
                return 0 <= age <= config.FUSION_MAX_OBSERVATION_AGE_S
            except (KeyError, ValueError, TypeError):
                return False
        def confidence(o):
            try:
                c = float(o.get("visual_confidence"))
                return c if 0 <= c <= 1 else 0.0
            except (TypeError, ValueError):
                return 0.0
        result = []
        for obj in local_objects:
            item = dict(obj)
            sources, scores, observers, alerts = [], [], set(), []
            oid = obj.get("object_id")
            if oid and valid(obj):
                candidates = [obj] + [r for r in remote_objects if r.get("object_id") == oid
                    and r.get("class") == obj.get("class") and valid(r)
                    and abs(float(r["last_seen"])-float(obj["last_seen"])) <= config.FUSION_MAX_TIME_DIFFERENCE_S
                    and self._fusion_distance(r.get("position"), obj.get("position")) <= config.FUSION_MAX_POSITION_DIFFERENCE_M]
                best = {}
                for o in candidates:
                    observer = o.get("observer")
                    if observer not in config.DRONE_NAMES or not o.get("visual_detected") or not valid(o, True):
                        continue
                    c = confidence(o)
                    if c >= config.CROSS_CHECK_LOW_CONFIDENCE:
                        best[observer] = max(best.get(observer, 0), c)
                for observer, c in best.items():
                    observers.add(observer)
                    source = "camera" if observer == self.name else "peer_camera"
                    sources.append(source)
                    scores.append(config.FUSION_SOURCE_WEIGHTS[source]*c)
                for aid, (_, alert) in self.iot_evidence.items():
                    # Sans identité explicite, proximité seule = contexte, pas preuve.
                    if self._fusion_distance(alert.get("pos", alert.get("position_voiture")), obj.get("position")) > config.FUSION_IOT_MAX_DISTANCE_M:
                        continue
                    alerts.append(aid)
                    if alert.get("object_id") == oid and "iot" not in sources:
                        sources.append("iot")
                        scores.append(config.FUSION_SOURCE_WEIGHTS["iot"])
            score = min(1.0, sum(scores))
            item.update(fusion_confidence=score, fusion_sources=sources,
                        fusion_observers=sorted(observers), iot_context_ids=alerts,
                        fusion_corroborated=(len(observers) >= config.FUSION_MIN_INDEPENDENT_OBSERVERS and score >= config.FUSION_MIN_CONFIDENCE),
                        fusion_t=sim_t)
            result.append(item)
        return result

    # ========================================================
    # COULEUR SELON LA ZONE DE L'OBJET
    # ========================================================

    @staticmethod
    def _get_detection_color(det):

        zone = det.get("zone", "unknown")

        object_class = det.get("class", "unknown")

        # Association non confirmee : jaune

        if not det.get("visual_confirmed", False):

            return (0, 255, 255)

        authorized_classes = (
            config.NORMAL_CLASSES_BY_ZONE.get(
                zone, set()
            )
        )

        # Objet autorise : vert

        if object_class in authorized_classes:

            return (0, 255, 0)

        # Objet non autorise : rouge

        if zone in {"autorisee", "interdite"}:

            return (0, 0, 255)

        return (0, 255, 255)

    # ========================================================
    # AFFICHAGE DES DETECTIONS
    # ========================================================

    def _draw_detection(self, frame, det):

        x1, y1, x2, y2 = det["bbox"]

        color = self._get_detection_color(det)

        label = det["label"]
        conf = det["conf"]

        object_id = det.get("object_id")
        zone = det.get("zone", "unknown")

        text = f"{label} {conf:.2f}"

        if object_id is not None:

            text += f" | {object_id}"

            if not det.get("visual_confirmed", False):
                text += "?"

        if zone != "unknown":

            text += f" | {zone}"

        cv2.rectangle(
            frame,
            (x1, y1),
            (x2, y2),
            color,
            2
        )

        pixel = det.get("projected_center")
        if pixel is not None:
            # Croix = projection du centre estime du corps dans l'image.
            cv2.drawMarker(
                frame, tuple(int(round(v)) for v in pixel),
                (255, 255, 255), cv2.MARKER_CROSS, 10, 1
            )

        cv2.putText(
            frame,
            text,
            (x1, max(15, y1 - 6)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            color,
            1
        )

    # ========================================================
    # BOUCLE PRINCIPALE DE PERCEPTION
    # ========================================================

    def step(
        self,
        sim_t: float,
        pos: np.ndarray,
        wp_index: int,
        mqtt_connected: bool,
        avoid_active: bool,
        tracked_objects=None,
        mission_state="PATROL"
    ):

        structured_dets = []

        if not config.ENABLE_PERCEPTION:
            return structured_dets

        if self.camera is None or not HAS_CV2:
            if self.camera_failure_since is None:
                self.camera_failure_since = sim_t
            return structured_dets

        if (
            sim_t - self.last_det_t
            >= config.DETECTION_INTERVAL_S
        ):

            self.last_det_t = sim_t

            injected = any(d == self.name and start <= sim_t < end and kind == "CAMERA_FAILURE"
                           for d, start, end, kind in config.FAULT_INJECTION_WINDOWS)
            try:
                frame_bgr = None if injected else self._get_camera_bgr()
            except Exception:
                frame_bgr = None
            if frame_bgr is None:
                if self.camera_failure_since is None:
                    self.camera_failure_since = sim_t
                self.last_annotated_frame = None
            else:
                self.last_camera_ok_t = sim_t
                self.camera_failure_since = None

            self.last_detections = []

            if frame_bgr is not None:

                annotated = frame_bgr.copy()

                raw_detections = []

                if self.model is not None:

                    try:

                        results = self.model.predict(
                            source=frame_bgr,
                            conf=min(config.CONF_THRESHOLD, config.CROSS_CHECK_LOW_CONFIDENCE) if config.ENABLE_CROSS_CHECK else config.CONF_THRESHOLD,
                            verbose=False,
                        )

                        self.last_inference_ok = True
                        for r in results:

                            if r.boxes is None:
                                continue

                            for box in r.boxes:

                                cls_id = int(
                                    box.cls[0].item()
                                )

                                cls_name = self.model.names[
                                    cls_id
                                ]

                                conf = float(
                                    box.conf[0].item()
                                )

                                if (
                                    cls_name
                                    not in config.TARGET_CLASSES
                                ):
                                    continue

                                label = self._normalize_label(
                                    cls_name
                                )

                                x1, y1, x2, y2 = map(
                                    int,
                                    box.xyxy[0].tolist()
                                )

                                raw_detections.append({
                                    "label": label,
                                    "class": cls_name,

                                    "conf": conf,

                                    "bbox": [
                                        x1, y1, x2, y2
                                    ],

                                    "center": [
                                        (x1 + x2) / 2.0,
                                        (y1 + y2) / 2.0,
                                    ],
                                })

                    except Exception as exc:
                        self.last_inference_ok = False
                        raw_detections = []

                        print(
                            f"[{self.name}][YOLO] "
                            f"Erreur : {exc}"
                        )

                # Association avec les objets Webots

                structured_dets = self.associate_detections(
                    raw_detections,
                    tracked_objects,
                    sim_t
                )

                self.last_detections = [
                    dict(det)
                    for det in structured_dets
                ]

                # Annotation des detections

                for det in structured_dets:

                    self._draw_detection(
                        annotated,
                        det
                    )

                # Informations generales

                mqtt_tag = (
                    "MQTT:ON"
                    if mqtt_connected
                    else "MQTT:OFF"
                )

                avoid_tag = (
                    " | AVOID"
                    if avoid_active
                    else ""
                )

                info_text = (
                    f"{self.name} | {self.role} | "
                    f"wp={wp_index} | "
                    f"z={pos[2]:.2f}m | "
                    f"{mqtt_tag}{avoid_tag}"
                )

                mission_text = (
                    f"Zone: {self.zone} | "
                    f"State: {mission_state}"
                )

                cv2.putText(
                    annotated,
                    info_text,
                    (8, 18),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.45,
                    (255, 255, 0),
                    1
                )

                cv2.putText(
                    annotated,
                    mission_text,
                    (8, 36),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.45,
                    (255, 255, 0),
                    1
                )

                self.last_annotated_frame = (
                    self._prepare_display_frame(
                        annotated
                    )
                )

                # Journal des detections

                if structured_dets:

                    detections_text = []

                    for det in structured_dets:

                        object_id = (
                            det.get("object_id")
                            or "UNKNOWN"
                        )

                        detections_text.append(
                            f"{det['label']} "
                            f"({det['conf']:.2f}) "
                            f"ID={object_id} "
                            f"zone={det['zone']} "
                            f"association="
                            f"{det['association_status']}"
                        )

                    print(
                        f"[{self.name}]"
                        f"[YOLO t={sim_t:.2f}s] "
                        + ", ".join(detections_text)
                    )

        # La detection fonctionne meme si
        # la fenetre OpenCV est desactivee

        if config.SHOW_OPENCV_WINDOW:

            if self.last_annotated_frame is not None:

                cv2.imshow(
                    self.window_name,
                    self.last_annotated_frame
                )

            cv2.waitKey(1)

        return structured_dets

    # ========================================================
    # RECUPERATION DES DERNIERES DETECTIONS
    # ========================================================

    def get_last_detections(self, sim_t=None):

        if sim_t is not None:

            if (
                sim_t - self.last_det_t
                > config.DETECTION_INTERVAL_S
            ):
                return []

        return [
            dict(det)
            for det in self.last_detections
        ]

    # ========================================================
    # FERMETURE
    # ========================================================

    def close(self) -> None:

        if HAS_CV2 and config.SHOW_OPENCV_WINDOW:

            try:

                cv2.destroyWindow(
                    self.window_name
                )

            except cv2.error:

                pass
