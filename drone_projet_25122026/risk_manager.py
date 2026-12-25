
# risk_manager.py
# Analyse et prediction intelligente du risque d'intrusion

import math
import config


class RiskManager:

    def __init__(self, drone_name):

        self.drone_name = drone_name

        self.role = config.DRONE_ROLES.get(
            drone_name, "UNKNOWN"
        )

        self.enabled = config.ENABLE_RISK_ANALYSIS

        self.object_risks = {}

    # ========================================================
    # VERIFICATION DE L'AUTORISATION
    # ========================================================

    def _is_authorized(self, object_class, zone):

        authorized_classes = (
            config.NORMAL_CLASSES_BY_ZONE.get(
                zone, set()
            )
        )

        return object_class in authorized_classes

    # ========================================================
    # CORRECTION DE LA VITESSE APRES UN VIRAGE
    # ========================================================

    def _correct_velocity(
        self,
        position,
        velocity,
        velocity_valid,
        previous,
        last_seen,
        observer
    ):

        corrected_velocity = list(velocity)

        if previous is None:
            return corrected_velocity, velocity_valid

        # Ne pas melanger les mesures de deux observateurs
        if previous.get("observer") != observer:
            return corrected_velocity, velocity_valid

        dt = last_seen - previous["last_seen"]

        if dt < 0.05 or dt > 1.0:
            return corrected_velocity, velocity_valid

        previous_position = previous.get("position")

        if previous_position is None:
            return corrected_velocity, velocity_valid

        measured_velocity = [
            (position[i] - previous_position[i]) / dt
            for i in range(3)
        ]

        if not all(
            math.isfinite(v) for v in measured_velocity
        ):
            return corrected_velocity, velocity_valid

        # Si la vitesse initiale est indisponible,
        # utiliser le deplacement observe

        if not velocity_valid:
            return measured_velocity, True

        min_speed = config.RISK_MIN_APPROACH_SPEED_M_S

        measured_vy = measured_velocity[1]
        filtered_vy = velocity[1]

        measured_approach = measured_vy >= min_speed
        filtered_approach = filtered_vy >= min_speed

        # Correction rapide lorsque la cible change
        # de direction par rapport a la frontiere

        if measured_approach != filtered_approach:

            corrected_velocity = measured_velocity

        elif abs(measured_vy) < min_speed:

            corrected_velocity[1] = measured_vy

        elif measured_vy * filtered_vy < 0:

            corrected_velocity = measured_velocity

        return corrected_velocity, True

    # ========================================================
    # ESTIMATION DU TEMPS AVANT FRANCHISSEMENT
    # ========================================================

    def _estimate_crossing_time(
        self,
        position,
        velocity,
        velocity_valid
    ):

        if not config.ENABLE_RISK_PREDICTION:
            return None

        y = float(position[1])
        vy = float(velocity[1])

        boundary = config.ZONE_BOUNDARY_Y

        # Objet deja au-dela de la frontiere

        if y >= boundary:
            return 0.0

        if not velocity_valid:
            return None

        # Objet immobile, parallele ou s'eloignant

        if vy < config.RISK_MIN_APPROACH_SPEED_M_S:
            return None

        crossing_time = (boundary - y) / vy

        if crossing_time < 0:
            return None

        if not math.isfinite(crossing_time):
            return None

        return float(crossing_time)

    # ========================================================
    # PREDICTION DE LA POSITION FUTURE
    # ========================================================

    def _predict_position(
        self,
        position,
        velocity,
        horizon
    ):

        return [
            float(position[i] + velocity[i] * horizon)
            for i in range(3)
        ]

    # ========================================================
    # PREDICTION DU POINT DE FRANCHISSEMENT
    # ========================================================

    def _predict_crossing_point(
        self,
        position,
        velocity,
        crossing_time
    ):

        if crossing_time is None:
            return None

        if crossing_time <= 0.0:
            return None

        if (
            crossing_time
            > config.RISK_PREDICTION_HORIZON_S
        ):
            return None

        point = self._predict_position(
            position,
            velocity,
            crossing_time
        )

        point[1] = config.ZONE_BOUNDARY_Y

        if not all(math.isfinite(v) for v in point):
            return None

        return point

    # ========================================================
    # VERIFICATION DU POINT DE FRANCHISSEMENT
    # ========================================================

    def _crossing_point_in_industrial_zone(
        self,
        crossing_point
    ):

        if crossing_point is None:
            return None

        zone = config.INDUSTRIAL_ZONES["interdite"]

        x_min, x_max = zone["x_bounds"]

        x = crossing_point[0]

        return x_min <= x <= x_max

    # ========================================================
    # DETERMINATION DU NIVEAU DE RISQUE
    # ========================================================

    def _classify_risk(
        self,
        object_class,
        zone,
        authorized,
        distance,
        approaching,
        crossing_time,
        crossing_point_valid
    ):

        # Objet hors du perimetre industriel

        if zone not in config.INDUSTRIAL_ZONES:

            return (
                "NORMAL",
                "Objet hors du perimetre industriel"
            )

        # Classe non surveillee

        if object_class not in config.MONITORED_CLASSES:

            return (
                "NORMAL",
                "Classe non surveillee"
            )

        # Niveau 3 : intrusion effective

        if zone == "interdite" and not authorized:

            return (
                "INTRUSION",
                "Presence non autorisee en zone sensible"
            )

        # Objet non autorise dans sa zone actuelle

        if not authorized:

            return (
                "RISK",
                "Objet non autorise dans cette zone"
            )

        # Franchissement hors de la zone sensible

        if crossing_point_valid is False:

            return (
                "NORMAL",
                "Trajectoire hors de la zone sensible"
            )

        # Objet ne se dirigeant pas vers la frontiere

        if not approaching:

            return (
                "NORMAL",
                "Pas de rapprochement de la frontiere"
            )

        # Priorite au temps avant franchissement

        if crossing_time is not None:

            if (
                crossing_time
                <= config.RISK_CRITICAL_TIME_S
            ):

                return (
                    "RISK",
                    "Franchissement imminent"
                )

            if (
                crossing_time
                <= config.RISK_WARNING_TIME_S
            ):

                return (
                    "VIGILANCE",
                    "Franchissement possible"
                )

            return (
                "NORMAL",
                "Pas de franchissement imminent"
            )

        # TTC indisponible :
        # utilisation de la distance comme critere secondaire

        if distance <= config.RISK_CRITICAL_DISTANCE_M:

            return (
                "RISK",
                "Rapprochement critique de la frontiere"
            )

        if distance <= config.RISK_VIGILANCE_DISTANCE_M:

            return (
                "VIGILANCE",
                "Rapprochement de la frontiere"
            )

        return (
            "NORMAL",
            "Circulation normale"
        )

    # ========================================================
    # STABILISATION DU NIVEAU DE RISQUE
    # ========================================================

    def _stabilize_risk(
        self,
        object_id,
        raw_level,
        sim_t
    ):

        previous = self.object_risks.get(object_id)

        if previous is None:

            return raw_level, raw_level, sim_t

        previous_level = previous["risk_level"]

        previous_candidate = previous.get(
            "candidate_level",
            previous_level
        )

        candidate_since = previous.get(
            "candidate_since",
            sim_t
        )

        # Une intrusion est signalee immediatement

        if raw_level == "INTRUSION":

            return raw_level, raw_level, sim_t

        # Le niveau ne change pas

        if raw_level == previous_level:

            return previous_level, raw_level, sim_t

        # Nouveau niveau candidat

        if raw_level != previous_candidate:

            return previous_level, raw_level, sim_t

        # Confirmation apres une duree minimale

        confirmation_time = (
            config.RISK_CONFIRMATION_TIME_S
        )

        if sim_t - candidate_since >= confirmation_time:

            return raw_level, raw_level, sim_t

        return (
            previous_level,
            previous_candidate,
            candidate_since
        )

    # ========================================================
    # RECOMMANDATION D'UNE ACTION
    # ========================================================

    def _recommend_action(
        self,
        risk_level,
        zone,
        authorized,
        approaching
    ):

        if risk_level == "INTRUSION":

            return "TRACK_INTRUSION"

        if risk_level == "RISK":

            if not authorized:

                return "VERIFY_ZONE"

            if approaching:

                return "FOLLOW_TARGET"

            return "MONITOR_ACCESS"

        if risk_level == "VIGILANCE":

            return "MONITOR_TARGET"

        return "CONTINUE_PATROL"

    # ========================================================
    # PRIORITE DE L'EVENEMENT
    # ========================================================

    def _get_priority(self, risk_level):

        priorities = {
            "NORMAL": 1,
            "VIGILANCE": 2,
            "RISK": 3,
            "INTRUSION": 4,
        }

        return priorities.get(risk_level, 1)

    # ========================================================
    # CRITERE DE TRI DES RISQUES
    # ========================================================

    def _risk_sort_key(self, risk):

        crossing_time = risk.get("crossing_time_s")

        if crossing_time is None:

            crossing_time = float("inf")

        return (
            -risk["risk_value"],
            crossing_time,
            risk["distance_to_boundary"]
        )

    # ========================================================
    # ANALYSE COMPLETE D'UN OBJET
    # ========================================================

    def evaluate_object(self, obj, sim_t):

        if not self.enabled:
            return None

        if not obj.get("visible", True):
            return None

        object_id = obj.get("object_id")

        if object_id is None:
            return None

        object_class = str(
            obj.get("class", "unknown")
        ).lower()

        position = obj.get("position")

        velocity = obj.get(
            "velocity", [0.0, 0.0, 0.0]
        )

        velocity_valid = bool(
            obj.get("velocity_valid", False)
        )

        zone = obj.get("zone", "hors_zone")

        observer = obj.get(
            "observer", self.drone_name
        )

        # ----------------------------------------------------
        # Verification des donnees
        # ----------------------------------------------------

        try:

            if len(position) != 3:
                return None

            if len(velocity) != 3:
                return None

            position = [float(v) for v in position]
            velocity = [float(v) for v in velocity]

            if not all(
                math.isfinite(v)
                for v in position + velocity
            ):
                return None

            last_seen = float(
                obj.get("last_seen", sim_t)
            )

            if not math.isfinite(last_seen):
                return None

        except (
            TypeError,
            ValueError,
            OverflowError
        ):
            return None

        # ----------------------------------------------------
        # Verification de la fraicheur de l'observation
        # ----------------------------------------------------

        observation_age = sim_t - last_seen

        if not (
            0 <= observation_age
            <= config.OBJECT_TRACK_TIMEOUT_S
        ):
            return None

        previous = self.object_risks.get(object_id)

        if previous is not None:

            if last_seen < previous["last_seen"]:
                return None

            # Ne pas confirmer un risque plusieurs fois
            # avec la meme observation

            if last_seen == previous["last_seen"]:

                return dict(previous)

        # ----------------------------------------------------
        # Correction de la vitesse apres un virage
        # ----------------------------------------------------

        original_velocity = list(velocity)

        velocity, velocity_valid = self._correct_velocity(
            position,
            velocity,
            velocity_valid,
            previous,
            last_seen,
            observer
        )

        velocity_corrected = any(
            abs(velocity[i] - original_velocity[i]) > 1e-6
            for i in range(3)
        )

        # ----------------------------------------------------
        # Distance a la frontiere
        # ----------------------------------------------------

        boundary = config.ZONE_BOUNDARY_Y

        distance = abs(position[1] - boundary)

        min_approach_speed = (
            config.RISK_MIN_APPROACH_SPEED_M_S
        )

        # ----------------------------------------------------
        # Analyse de la direction
        # ----------------------------------------------------

        approaching = bool(
            velocity_valid
            and zone == "autorisee"
            and position[1] < boundary
            and velocity[1] >= min_approach_speed
        )

        moving_away = bool(
            velocity_valid
            and zone == "autorisee"
            and velocity[1] <= -min_approach_speed
        )

        moving_parallel = bool(
            velocity_valid
            and zone == "autorisee"
            and abs(velocity[1]) < min_approach_speed
            and abs(velocity[0]) >= min_approach_speed
        )

        stationary = bool(
            velocity_valid
            and math.hypot(
                velocity[0],
                velocity[1]
            ) < min_approach_speed
        )

        # ----------------------------------------------------
        # Verification de l'autorisation
        # ----------------------------------------------------

        authorized = self._is_authorized(
            object_class,
            zone
        )

        # ----------------------------------------------------
        # Prediction du franchissement
        # ----------------------------------------------------

        crossing_time = self._estimate_crossing_time(
            position,
            velocity,
            velocity_valid
        )

        crossing_point = self._predict_crossing_point(
            position,
            velocity,
            crossing_time
        )

        crossing_point_valid = (
            self._crossing_point_in_industrial_zone(
                crossing_point
            )
        )

        # Verification meme au-dela de l'horizon

        if crossing_time is not None and crossing_time > 0:

            x_cross = (
                position[0]
                + velocity[0] * crossing_time
            )

            x_min, x_max = (
                config.INDUSTRIAL_ZONES[
                    "interdite"
                ]["x_bounds"]
            )

            crossing_point_valid = bool(
                math.isfinite(x_cross)
                and x_min <= x_cross <= x_max
            )

        # Ne pas anticiper un franchissement
        # situe hors du perimetre sensible

        approaching = bool(
            approaching
            and crossing_point_valid is not False
        )

        # TTC non pertinent hors de la zone sensible

        if crossing_point_valid is False:

            crossing_time = None
            crossing_point = None

        # ----------------------------------------------------
        # Prediction de la position future
        # ----------------------------------------------------

        predicted_position = None

        if (
            velocity_valid
            and config.ENABLE_RISK_PREDICTION
        ):

            predicted_position = self._predict_position(
                position,
                velocity,
                config.RISK_PREDICTION_HORIZON_S
            )

        # ----------------------------------------------------
        # Classification du risque instantane
        # ----------------------------------------------------

        raw_level, raw_reason = self._classify_risk(
            object_class,
            zone,
            authorized,
            distance,
            approaching,
            crossing_time,
            crossing_point_valid
        )

        # Explication du comportement normal

        if (
            authorized
            and zone == "autorisee"
            and raw_level == "NORMAL"
        ):

            if moving_away:

                raw_reason = (
                    "Objet s eloignant de la frontiere"
                )

            elif moving_parallel:

                raw_reason = (
                    "Deplacement parallele a la frontiere"
                )

            elif stationary:

                raw_reason = "Objet immobile"

            elif not velocity_valid:

                raw_reason = (
                    "Direction non confirmee"
                )

        # ----------------------------------------------------
        # Stabilisation du risque
        # ----------------------------------------------------

        risk_level, candidate_level, candidate_since = (
            self._stabilize_risk(
                object_id,
                raw_level,
                last_seen
            )
        )

        previous_level = (
            previous["risk_level"]
            if previous is not None
            else "NORMAL"
        )

        risk_changed = previous_level != risk_level

        if risk_level == raw_level:

            reason = raw_reason

        elif previous is not None:

            reason = previous["reason"]

        else:

            reason = raw_reason

        # ----------------------------------------------------
        # Recommandation et priorite
        # ----------------------------------------------------

        action = self._recommend_action(
            risk_level,
            zone,
            authorized,
            approaching
        )

        priority = self._get_priority(risk_level)

        # ----------------------------------------------------
        # Detection de la disparition du risque
        # ----------------------------------------------------

        risk_cleared = bool(
            authorized
            and zone == "autorisee"
            and velocity_valid
            and not approaching
            and risk_level == "NORMAL"
        )

        direction_changed = bool(
            previous is not None
            and velocity_valid
            and previous.get("velocity_valid", False)
            and bool(
                previous.get("approaching_boundary")
            ) != approaching
        )

        # ----------------------------------------------------
        # Confiance de l'observation visuelle
        # ----------------------------------------------------

        confidence = obj.get(
            "visual_confidence",
            obj.get("conf")
        )

        try:

            confidence = float(confidence)

            if (
                not math.isfinite(confidence)
                or not 0 <= confidence <= 1
            ):
                confidence = None

        except (
            TypeError,
            ValueError,
            OverflowError
        ):

            confidence = None

        # ----------------------------------------------------
        # Preparation du resultat
        # ----------------------------------------------------

        result = {

            "object_id": object_id,

            "class": object_class,

            "position": position,

            "velocity": velocity,

            "velocity_valid": velocity_valid,

            "original_velocity": original_velocity,

            "velocity_corrected": velocity_corrected,

            "zone": zone,

            "authorized": authorized,

            "approaching_boundary": approaching,

            "moving_away": moving_away,

            "moving_parallel": moving_parallel,

            "stationary": stationary,

            "direction_changed": direction_changed,

            "risk_cleared": risk_cleared,

            "visual_confidence": (
                confidence
                if confidence is not None
                else (
                    1.0
                    if obj.get("visual_confirmed")
                    else 0.5
                )
            ),

            "visual_confidence_available": (
                confidence is not None
            ),

            "crossed_into_authorized": bool(
                obj.get(
                    "crossed_into_authorized",
                    False
                )
            ),

            "distance_to_boundary": distance,

            "crossing_time_s": crossing_time,

            "predicted_crossing_point": crossing_point,

            "crossing_point_valid": crossing_point_valid,

            "predicted_position": predicted_position,

            "risk_level": risk_level,

            "risk_value": config.RISK_LEVELS.get(
                risk_level, 0
            ),

            "raw_risk_level": raw_level,

            "previous_risk_level": previous_level,

            "risk_changed": risk_changed,

            "candidate_level": candidate_level,

            "candidate_since": candidate_since,

            "reason": reason,

            "raw_reason": raw_reason,

            "recommended_action": action,

            "priority": priority,

            "observer": observer,

            "analyzed_by": self.drone_name,

            "position_source": obj.get(
                "position_source",
                "UNKNOWN"
            ),

            "visual_confirmed": bool(
                obj.get("visual_confirmed", False)
            ),

            "crossed_into_restricted": bool(
                obj.get(
                    "crossed_into_restricted",
                    False
                )
            ),

            "last_seen": last_seen,

            "t": float(sim_t),
        }

        self.object_risks[object_id] = result

        # ----------------------------------------------------
        # Journalisation des changements
        # ----------------------------------------------------

        if direction_changed:

            print(
                f"[{self.drone_name}][RISK] "
                f"{object_id} | Changement de direction | "
                f"Vy={velocity[1]:.2f}m/s | "
                f"Approche={approaching}"
            )

        if risk_changed:

            print(
                f"[{self.drone_name}][RISK] "
                f"{object_id} : "
                f"{previous_level} -> {risk_level}"
            )

            print(
                f"[{self.drone_name}][RISK] "
                f"Raison : {reason}"
            )

            print(
                f"[{self.drone_name}][RISK] "
                f"Action recommandee : {action}"
            )

            if crossing_time is not None:

                print(
                    f"[{self.drone_name}][RISK] "
                    f"TTC={crossing_time:.2f}s"
                )

            if crossing_point is not None:

                print(
                    f"[{self.drone_name}][RISK] "
                    f"Franchissement prevu : "
                    f"x={crossing_point[0]:.2f} "
                    f"y={crossing_point[1]:.2f}"
                )

        if risk_cleared and not (
            previous is not None
            and previous.get("risk_cleared", False)
        ):

            if (
                previous is not None
                and previous_level != "NORMAL"
            ):

                print(
                    f"[{self.drone_name}][RISK] "
                    f"{object_id} | Risque termine"
                )

        return dict(result)

    # ========================================================
    # ANALYSE DE PLUSIEURS OBJETS
    # ========================================================

    def evaluate_objects(self, objects, sim_t):

        if not self.enabled:
            return []

        self.remove_stale_risks(sim_t)

        results = []

        for obj in objects:

            result = self.evaluate_object(
                obj,
                sim_t
            )

            if result is not None:

                results.append(result)

        # Priorite :
        # 1. Niveau de risque
        # 2. Temps avant franchissement
        # 3. Distance a la frontiere

        results.sort(
            key=self._risk_sort_key
        )

        return results

    # ========================================================
    # SUPPRESSION DES RISQUES OBSOLETES
    # ========================================================

    def remove_stale_risks(self, sim_t):

        stale_objects = []

        for object_id, risk in self.object_risks.items():

            age = sim_t - risk["last_seen"]

            if not (
                0 <= age
                <= config.OBJECT_TRACK_TIMEOUT_S
            ):

                stale_objects.append(object_id)

        for object_id in stale_objects:

            del self.object_risks[object_id]

    # ========================================================
    # RECUPERATION DU RISQUE D'UN OBJET
    # ========================================================

    def get_object_risk(self, object_id):

        risk = self.object_risks.get(object_id)

        if risk is None:
            return None

        return dict(risk)

    # ========================================================
    # RECUPERATION DU RISQUE LE PLUS IMPORTANT
    # ========================================================

    def get_highest_risk(self, sim_t):

        self.remove_stale_risks(sim_t)

        if not self.object_risks:
            return None

        highest = min(
            self.object_risks.values(),
            key=self._risk_sort_key
        )

        return dict(highest)

    # ========================================================
    # RECUPERATION DES EVENEMENTS CRITIQUES
    # ========================================================

    def get_critical_events(self, sim_t):

        self.remove_stale_risks(sim_t)

        critical_events = [

            dict(risk)

            for risk in self.object_risks.values()

            if risk["risk_level"] in {
                "RISK",
                "INTRUSION"
            }
        ]

        critical_events.sort(
            key=self._risk_sort_key
        )

        return critical_events

    # ========================================================
    # REINITIALISATION
    # ========================================================

    def reset(self):

        self.object_risks.clear()

        print(
            f"[{self.drone_name}][RISK] "
            "Reinitialisation"
        )
