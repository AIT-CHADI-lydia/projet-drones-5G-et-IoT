# flight_controller.py
# Controle de vol par translation Webots avec regulation PD en altitude
# Architecture : 1 maitre a 10 m et 2 esclaves a 6 m.

import math
import config


class FlightController:
    def __init__(self, robot, timestep: int, name: str) -> None:
        self.robot = robot
        self.timestep = timestep
        self.name = name

        self.node = self.robot.getFromDef(name) or self.robot.getSelf()

        self.trans_field = (
            self.node.getField("translation")
            if self.node is not None else None
        )

        self.rot_field = (
            self.node.getField("rotation")
            if self.node is not None else None
        )

        # Altitude specifique a chaque drone
        self.target_z = float(
            getattr(config, "DRONE_TARGET_Z", {}).get(
                self.name, getattr(config, "TARGET_Z", 6.0)
            )
        )

        if not (
            math.isfinite(self.target_z)
            and config.MIN_SAFE_Z <= self.target_z <= config.MAX_SAFE_Z
        ):
            raise ValueError(
                f"{self.name}: altitude cible invalide : {self.target_z}"
            )

        # Orientation individuelle des trois drones
        rotations = {
            "drone_1": [0.0, 0.0, 1.0, 0.0],
            "drone_2": [0.0, 0.0, 1.0, math.pi],
            "drone_3": [0.0, 0.0, 1.0, -math.pi / 2],
        }

        self.fixed_rotation = rotations.get(self.name)

        if self.fixed_rotation is None:
            self.fixed_rotation = (
                list(self.rot_field.getSFRotation())
                if self.rot_field is not None
                else [0.0, 0.0, 1.0, 0.0]
            )

        # Initialisation de la camera
        self.camera = self.robot.getDevice("camera")

        if self.camera is not None:
            self.camera.enable(timestep)

        self.current_vel = [0.0, 0.0, 0.0]
        self._prev_z_err = None

    def lock_rotation(self, reset_physics: bool = False) -> None:

        if (
            self.rot_field is not None
            and getattr(config, "RESET_ROTATION_ON_START", True)
        ):
            self.rot_field.setSFRotation(self.fixed_rotation)

        if (
            reset_physics
            and self.node is not None
            and hasattr(self.node, "resetPhysics")
        ):
            self.node.resetPhysics()

    def reset_pid(self) -> None:

        self.current_vel = [0.0, 0.0, 0.0]
        self._prev_z_err = None

    def reset_to_initial_pose(self) -> None:

        init_pos = list(
            config.INITIAL_POSES.get(
                self.name, (0.0, 0.0, self.target_z)
            )
        )

        # Utilisation de l'altitude individuelle
        init_pos[2] = self.target_z

        if self.trans_field is not None:
            self.trans_field.setSFVec3f(init_pos)

        self.lock_rotation(reset_physics=True)
        self.reset_pid()

    def get_position(self):

        if self.trans_field is None:
            return None

        vec = self.trans_field.getSFVec3f()

        return [
            float(vec[0]),
            float(vec[1]),
            float(vec[2])
        ]

    def _clamp_xy(
        self,
        vx: float,
        vy: float,
        max_speed: float
    ):

        norm = math.hypot(vx, vy)

        if norm > max_speed and norm > 1e-9:

            scale = max_speed / norm

            return vx * scale, vy * scale

        return vx, vy

    def _compute_z_pd(
        self,
        current_z: float,
        target_z: float,
        dt: float
    ):

        kp = float(getattr(config, "KP_Z", 2.5))
        kd = float(getattr(config, "KD_Z", 0.5))

        max_vz = float(
            getattr(config, "MAX_VZ", 0.8)
        )

        tol_z = float(
            getattr(config, "Z_TOLERANCE_M", 0.015)
        )

        # Erreur d'altitude
        err = target_z - current_z

        if abs(err) <= tol_z:

            self._prev_z_err = err

            return target_z, 0.0

        # Terme derive
        d_err = (
            0.0
            if self._prev_z_err is None
            else (err - self._prev_z_err) / dt
        )

        self._prev_z_err = err

        # Commande PD
        vz = kp * err + kd * d_err

        # Saturation de la vitesse verticale
        vz = max(-max_vz, min(max_vz, vz))

        new_z = current_z + vz * dt

        # Eviter le depassement de la consigne
        if (
            (err > 0.0 and new_z >= target_z)
            or (err < 0.0 and new_z <= target_z)
        ):
            return target_z, 0.0

        return new_z, vz

    def step_velocity(
        self,
        pos,
        desired_vel,
        dt: float
    ):

        if (
            self.trans_field is None
            or pos is None
            or not math.isfinite(dt)
            or dt <= 0.0
        ):
            return pos

        # Verification de la position
        if not (
            math.isfinite(pos[0])
            and math.isfinite(pos[1])
            and math.isfinite(pos[2])
        ):

            self.reset_to_initial_pose()

            return self.get_position()

        # Vitesses horizontales
        vx = float(desired_vel[0])
        vy = float(desired_vel[1])

        # Protection contre une consigne invalide
        if not (
            math.isfinite(vx)
            and math.isfinite(vy)
        ):
            vx, vy = 0.0, 0.0

        vx, vy = self._clamp_xy(
            vx,
            vy,
            config.MAX_PID_SPEED
        )

        # Regulation individuelle de l'altitude
        new_z, vz = self._compute_z_pd(
            float(pos[2]),
            self.target_z,
            dt
        )

        self.current_vel = [vx, vy, vz]

        # Calcul de la nouvelle position
        new_pos = [
            float(pos[0]) + vx * dt,
            float(pos[1]) + vy * dt,
            new_z,
        ]

        self.trans_field.setSFVec3f(new_pos)

        # Maintien de l'orientation et
        # reinitialisation de la physique
        self.lock_rotation(reset_physics=True)

        return new_pos