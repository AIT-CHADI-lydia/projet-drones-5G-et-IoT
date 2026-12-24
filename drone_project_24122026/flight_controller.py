# flight_controller.py — Contrôleur de vol avec régulation PD sur l'altitude TARGET_Z

import math
import config


class FlightController:
    def __init__(self, robot, timestep: int, name: str) -> None:
        self.robot = robot
        self.timestep = timestep
        self.name = name

        self.node = self.robot.getFromDef(name) or self.robot.getSelf()
        self.trans_field = self.node.getField("translation") if self.node is not None else None
        self.rot_field = self.node.getField("rotation") if self.node is not None else None
        if self.name == "drone_1":
            self.fixed_rotation = [0.0, 0.0, 1.0, -math.pi / 2]

        elif self.name == "drone_2":
            self.fixed_rotation = [0.0, 0.0, 1.0, math.pi]

        self.camera = self.robot.getDevice("camera")
        if self.camera is not None:
            self.camera.enable(timestep)

        self.current_vel = [0.0, 0.0, 0.0]
        self._prev_z_err = None

    def lock_rotation(self, reset_physics: bool = False) -> None:
        if self.rot_field is not None and getattr(config, "RESET_ROTATION_ON_START", True):
            self.rot_field.setSFRotation(self.fixed_rotation)

        if reset_physics and self.node is not None and hasattr(self.node, "resetPhysics"):
            self.node.resetPhysics()

    def reset_pid(self) -> None:
        self.current_vel = [0.0, 0.0, 0.0]
        self._prev_z_err = None

    def reset_to_initial_pose(self) -> None:
        default_z = float(getattr(config, "TARGET_Z", 5.0))

        init_pos = list(
            config.INITIAL_POSES.get(
                self.name, (0.0, 0.0, default_z)
            )
        )

        init_pos[2] = default_z

        if self.trans_field is not None:
            self.trans_field.setSFVec3f(init_pos)

        self.lock_rotation(reset_physics=True)
        self.reset_pid()

    def get_position(self):
        if self.trans_field is None:
            return None

        vec = self.trans_field.getSFVec3f()

        return [float(vec[0]), float(vec[1]), float(vec[2])]

    def _clamp_xy(self, vx: float, vy: float, max_speed: float):
        norm = math.hypot(vx, vy)

        if norm > max_speed and norm > 1e-9:
            scale = max_speed / norm
            return vx * scale, vy * scale

        return vx, vy

    def _compute_z_pd(self, current_z: float, target_z: float, dt: float):
        kp = float(getattr(config, "KP_Z", 2.5))
        kd = float(getattr(config, "KD_Z", 0.5))
        max_vz = float(getattr(config, "MAX_VZ", 0.8))
        tol_z = float(getattr(config, "Z_TOLERANCE_M", 0.015))

        err = target_z - current_z

        if abs(err) <= tol_z:
            self._prev_z_err = err
            return target_z, 0.0

        d_err = (
            0.0 if self._prev_z_err is None
            else (err - self._prev_z_err) / dt
        )

        self._prev_z_err = err

        vz = kp * err + kd * d_err

        vz = max(-max_vz, min(max_vz, vz))

        new_z = current_z + vz * dt

        if (
            (err > 0.0 and new_z >= target_z)
            or (err < 0.0 and new_z <= target_z)
        ):
            return target_z, 0.0

        return new_z, vz

    def step_velocity(self, pos, desired_vel, dt: float):
        if self.trans_field is None or pos is None or dt <= 0.0:
            return pos

        if not (
            math.isfinite(pos[0])
            and math.isfinite(pos[1])
            and math.isfinite(pos[2])
        ):
            self.reset_to_initial_pose()
            return self.get_position()

        vx, vy = self._clamp_xy(
            float(desired_vel[0]),
            float(desired_vel[1]),
            config.MAX_PID_SPEED,
        )

        target_z = float(getattr(config, "TARGET_Z", 5.0))

        new_z, vz = self._compute_z_pd(
            float(pos[2]),
            target_z,
            dt
        )

        self.current_vel = [vx, vy, vz]

        new_pos = [
            float(pos[0]) + vx * dt,
            float(pos[1]) + vy * dt,
            new_z,
        ]

        self.trans_field.setSFVec3f(new_pos)

        # maintien de l'orientation et réinitialisation
        # de la physique à chaque déplacement
        self.lock_rotation(reset_physics=True)

        return new_pos