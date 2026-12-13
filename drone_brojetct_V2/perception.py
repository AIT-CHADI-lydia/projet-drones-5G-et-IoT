# perception.py — Traitement caméra OpenCV et détection d'objets YOLOv8n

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
    def __init__(self, drone_name: str, camera):
        self.name = drone_name
        self.camera = camera
        self.window_name = f"{drone_name} - Camera & YOLO"
        self.last_det_t = -config.DETECTION_INTERVAL_S
        self.last_annotated_frame = None
        self.model = self._load_model()

        if config.SHOW_OPENCV_WINDOW and HAS_CV2 and self.camera is not None:
            cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL)

    def _load_model(self):
        if not HAS_YOLO:
            print(f"[{self.name}] 'ultralytics' non installé : lecture caméra seule.")
            return None
        try:
            model = YOLO(config.YOLO_MODEL_PATH)
            print(f"[{self.name}] Modèle YOLO chargé : {config.YOLO_MODEL_PATH}")
            return model
        except Exception as exc:
            print(f"[{self.name}] Impossible de charger YOLO ({exc}) : détection désactivée.")
            return None

    @staticmethod
    def _normalize_label(label: str) -> str:
        if label in {"car", "motorcycle", "bus", "truck"}:
            return f"vehicle ({label})"
        return label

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
        frame_bgra = np.frombuffer(raw_img, dtype=np.uint8).reshape((height, width, 4))
        return cv2.cvtColor(frame_bgra, cv2.COLOR_BGRA2BGR)

    @staticmethod
    def _prepare_display_frame(frame_bgr):
        if frame_bgr is None or not HAS_CV2:
            return None
        if config.DISPLAY_SCALE != 1.0 and config.DISPLAY_SCALE > 0:
            new_w = max(1, int(frame_bgr.shape[1] * config.DISPLAY_SCALE))
            new_h = max(1, int(frame_bgr.shape[0] * config.DISPLAY_SCALE))
            return cv2.resize(frame_bgr, (new_w, new_h), interpolation=cv2.INTER_AREA)
        return frame_bgr

    def step(self, sim_t: float, pos: np.ndarray, wp_index: int, mqtt_connected: bool, avoid_active: bool):
        """Exécute la détection YOLO si l'intervalle est atteint et met à jour l'affichage OpenCV."""
        structured_dets = []

        if self.camera is None or not config.SHOW_OPENCV_WINDOW or not HAS_CV2:
            return structured_dets

        if (sim_t - self.last_det_t) >= config.DETECTION_INTERVAL_S:
            self.last_det_t = sim_t
            frame_bgr = self._get_camera_bgr()
            if frame_bgr is not None:
                annotated = frame_bgr.copy()
                detections_text = []

                if self.model is not None:
                    results = self.model.predict(
                        source=frame_bgr,
                        conf=config.CONF_THRESHOLD,
                        verbose=False,
                    )
                    for r in results:
                        if r.boxes is None:
                            continue
                        for box in r.boxes:
                            cls_id = int(box.cls[0].item())
                            cls_name = self.model.names.get(cls_id, str(cls_id))
                            conf = float(box.conf[0].item())
                            if cls_name in config.TARGET_CLASSES:
                                label = self._normalize_label(cls_name)
                                detections_text.append(f"{label} ({conf:.2f})")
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
                avoid_tag = " | AVOID" if avoid_active else ""
                info_text = (
                    f"{self.name} | wp={wp_index} | z={pos[2]:.2f}m | {mqtt_tag}{avoid_tag}"
                )
                cv2.putText(
                    annotated,
                    info_text,
                    (8, 18),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.45,
                    (255, 255, 0),
                    1,
                )
                self.last_annotated_frame = self._prepare_display_frame(annotated)

                if detections_text:
                    print(
                        f"[{self.name}][YOLO t={sim_t:.2f}s] "
                        f"Détecté : {', '.join(detections_text)}"
                    )

        if self.last_annotated_frame is not None:
            cv2.imshow(self.window_name, self.last_annotated_frame)
        cv2.waitKey(1)

        return structured_dets

    def close(self) -> None:
        if HAS_CV2 and config.SHOW_OPENCV_WINDOW:
            cv2.destroyAllWindows()