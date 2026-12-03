# flight_controller.py — Contrôleur de vol sans saut d'altitude et orientation verrouillée

import math
import config


class _AxisController:
    def __init__(self, kp: float, ki: float, max_integral: float) -> None:
        self.kp = kp
        self.ki = ki
        self.max_integral = max_integral
        self.integral = 0.0

    def reset(self) -> None:
        self.integral = 0.0

    def step(self, error: float, dt: float) -> float:
        if dt <= 0.0:
            return 0.0
        self.integral += error * dt
        self.integral = max(-self.max_integral, min(self.max_integral, self.integral))
        return (self.kp * error) + (self.ki * self.integral)


class FlightController:
    def __init__(self, robot, timestep: int, name: str) -> None:
        self.robot = robot
        self.timestep = timestep
        self.name = name

        self.node = self.robot.getFromDef(name) or self.robot.getSelf()
        self.trans_field = self.node.getField("translation") if self.node is not None else None
        self.rot_field = self.node.getField("rotation") if self.node is not None else None
        self.fixed_rotation = (
            [float(v) for v in self.rot_field.getSFRotation()]
            if self.rot_field is not None
            else None
        )

        self.camera = self.robot.getDevice("camera")
        if self.camera is not None:
            self.camera.enable(timestep)

        self.ctrl_z = _AxisController(config.KP_Z, config.KI_Z, config.MAX_INTEGRAL_Z)
        self.current_vel = [0.0, 0.0, 0.0]

    def lock_rotation(self) -> None:
        if self.rot_field is not None and self.fixed_rotation is not None:
            if getattr(config, "RESET_ROTATION_ON_START", True):
                self.rot_field.setSFRotation(self.fixed_rotation)

    def reset_pid(self) -> None:
        self.ctrl_z.reset()
        self.current_vel = [0.0, 0.0, 0.0]

    def reset_to_initial_pose(self) -> None:
        default_z = getattr(config, "TARGET_Z", 5.0)
        init_pos = list(config.INITIAL_POSES.get(self.name, (0.0, 0.0, default_z)))
        if self.trans_field is not None:
            self.trans_field.setSFVec3f(init_pos)
        self.lock_rotation()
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

    def step_velocity(self, pos, desired_vel, dt: float):
        if self.trans_field is None or pos is None or dt <= 0.0:
            return pos

        if not (math.isfinite(pos[0]) and math.isfinite(pos[1]) and math.isfinite(pos[2])):
            self.reset_to_initial_pose()
            return self.get_position()

        # Vitesse horizontale bornée proprement
        vx, vy = self._clamp_xy(
            float(desired_vel[0]),
            float(desired_vel[1]),
            config.MAX_PID_SPEED,
        )

        # Cible Z : vise TARGET_Z (5.0 m) en douceur sans saut
        target_z = getattr(config, "TARGET_Z", 5.0)
        if abs(float(desired_vel[2])) > 1e-4:
            target_z = max(
                getattr(config, "MIN_SAFE_Z", 0.5),
                min(getattr(config, "MAX_SAFE_Z", 10.0), pos[2] + float(desired_vel[2]) * dt),
            )

        err_z = target_z - pos[2]
        vz = self.ctrl_z.step(err_z, dt)
        vz = max(-1.5, min(1.5, vz))

        self.current_vel = [vx, vy, vz]

        new_pos = [
            pos[0] + vx * dt,
            pos[1] + vy * dt,
            pos[2] + vz * dt,
        ]
        self.trans_field.setSFVec3f(new_pos)
        self.lock_rotation()
        return new_pos