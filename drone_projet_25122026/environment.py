
# environment.py
# Gestion des objets mobiles dans l'environnement

import numpy as np
import math


class MobileVehicle:

    def __init__(self, robot, object_id, speed, points):

        self.robot = robot
        self.object_id = object_id
        self.speed = speed

        self.node = robot.getFromDef(object_id)

        self.index = 1
        self.last_log_t = -float("inf")

        if self.node is None:

            print(f"[ENV] {object_id} introuvable")
            return

        self.translation = self.node.getField("translation")
        self.rotation = self.node.getField("rotation")

        initial = self.translation.getSFVec3f()

        self.z = initial[2]

        # ==================================================
        # CONSTRUCTION DE LA TRAJECTOIRE ALLER-RETOUR
        # ==================================================

        forward = [
            np.array([x, y, self.z], dtype=float)
            for x, y in points
        ]

        self.waypoints = (
            forward + list(reversed(forward[:-1]))
        )

        self.translation.setSFVec3f(
            self.waypoints[0].tolist()
        )

        self.current_zone = (
            "interdite"
            if self.waypoints[0][1] >= 0.0
            else "autorisee"
        )

        print(
            f"[ENV] {self.object_id} initialise | "
            f"vitesse={self.speed:.2f}m/s | "
            f"waypoints={len(self.waypoints)}"
        )

    # ======================================================
    # DEPLACEMENT DU VEHICULE
    # ======================================================

    def update(self, dt):

        if self.node is None:
            return

        if dt <= 0:
            return

        pos = np.array(
            self.translation.getSFVec3f(),
            dtype=float
        )

        target = self.waypoints[self.index]

        direction = target - pos

        distance = np.linalg.norm(direction)

        # ==================================================
        # PASSAGE AU WAYPOINT SUIVANT
        # ==================================================

        if distance < 0.05:

            self.translation.setSFVec3f(
                target.tolist()
            )

            print(
                f"[ENV] {self.object_id} | "
                f"Waypoint {self.index} atteint | "
                f"x={target[0]:.2f} "
                f"y={target[1]:.2f}"
            )

            self.index += 1

            if self.index >= len(self.waypoints):

                self.index = 1

                print(
                    f"[ENV] {self.object_id} | "
                    "Nouveau cycle de circulation"
                )

            return

        # ==================================================
        # CALCUL DU DEPLACEMENT
        # ==================================================

        direction = direction / distance

        step = min(
            self.speed * dt,
            distance
        )

        new_pos = pos + step * direction

        new_pos[2] = self.z

        # ==================================================
        # ORIENTATION DU VEHICULE
        # ==================================================

        yaw = math.atan2(
            direction[1],
            direction[0]
        )

        self.rotation.setSFRotation(
            [0.0, 0.0, 1.0, yaw]
        )

        self.translation.setSFVec3f(
            new_pos.tolist()
        )

        # ==================================================
        # VERIFICATION DE LA ZONE
        # ==================================================

        if new_pos[1] >= 0.0:

            zone = "interdite"

        else:

            zone = "autorisee"

        if zone != self.current_zone:

            self.current_zone = zone

            print(
                f"[ENV] {self.object_id} | "
                f"Entree dans la zone {zone}"
            )

        # ==================================================
        # AFFICHAGE PERIODIQUE
        # ==================================================

        t = self.robot.getTime()

        if t - self.last_log_t >= 1.0:

            print(
                f"[ENV] t={t:.2f}s | "
                f"{self.object_id} | "
                f"x={new_pos[0]:.2f} "
                f"y={new_pos[1]:.2f} "
                f"z={new_pos[2]:.2f} | "
                f"v={self.speed:.2f}m/s | "
                f"zone={self.current_zone} | "
                f"wp={self.index}"
            )

            self.last_log_t = t


# ==========================================================
# CONTROLEUR GLOBAL DE L'ENVIRONNEMENT
# ==========================================================

class EnvironmentController:

    def __init__(self, robot):

        self.robot = robot

        # ==================================================
        # 1. VOITURE MOBILE
        # ==================================================

        car_points = [

            (16.3, -9.0),     # P1 : parking

            (16.3, -1.5),     # P2 : route horizontale

            (-15.0, -1.5),    # P3 : intersection

            (-15.0, 30.0)     # P4 : zone interdite

        ]

        self.car = MobileVehicle(

            robot=robot,

            object_id="CAR_MOBILE_01",

            speed=3.0,

            points=car_points

        )

        # ==================================================
        # 2. CAMION MOBILE
        # ==================================================

        truck_points = [

            (25.7, -14.0),    # T1 : parking logistique

            (43.0, -14.0),    # T2 : sortie du parking

            (43.0, 1.5),      # T3 : route horizontale

            (-15.0, 1.5),     # T4 : intersection

            (-15.0, -35.0)    # T5 : route verticale

        ]

        self.truck = MobileVehicle(

            robot=robot,

            object_id="TRUCK_01",

            speed=3.0,

            points=truck_points

        )

        # ==================================================
        # LISTE DES VEHICULES MOBILES
        # ==================================================

        self.vehicles = [

            self.car,

            self.truck

        ]

        print("[ENV] Environnement dynamique initialise")

    # ======================================================
    # MISE A JOUR DE L'ENVIRONNEMENT
    # ======================================================

    def update(self, dt):

        for vehicle in self.vehicles:

            vehicle.update(dt)
