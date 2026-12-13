# main.py — Point d'entrée et orchestration de la boucle de simulation

import numpy as np
from controller import Supervisor
import config
from flight_controller import FlightController
from navigation import Navigator
from collision_avoidance import CollisionAvoidance
from perception import PerceptionSystem
from communication import MqttCommunicator
from swarm_manager import SwarmManager
from safety_manager import SafetyManager, STATE_NORMAL


def _format_peer_status(peer_telemetry: dict) -> str:
    if not peer_telemetry:
        return ""
    first_peer = next(iter(peer_telemetry.values()))
    p_pos = first_peer.get("pos", [0.0, 0.0, 0.0])
    return f" | rx {first_peer.get('drone')}:({float(p_pos[0]):.2f},{float(p_pos[1]):.2f})"


def run() -> None:
    robot = Supervisor()
    timestep = int(robot.getBasicTimeStep())
    name = robot.getName()

    flight = FlightController(robot, timestep, name)
    navigator = Navigator(name)
    avoidance = CollisionAvoidance(name)
    communicator = MqttCommunicator(name)
    swarm = SwarmManager(name, navigator, avoidance, communicator)
    safety = SafetyManager(name)
    perception = PerceptionSystem(name, flight.camera)

    if getattr(config, "RESET_ON_START", True):
        flight.reset_to_initial_pose()
    navigator.reset()
    safety.reset()
    if hasattr(avoidance, "reset"):
        avoidance.reset()

    communicator.connect()

    last_log_t = -config.LOG_INTERVAL_S
    safety_state = STATE_NORMAL
    safety_reason = ""

    try:
        while robot.step(timestep) != -1:
            dt = timestep / 1000.0
            t = robot.getTime()

            pos = flight.get_position()
            if pos is None:
                continue

            pos_arr = np.asarray(pos, dtype=float)

            if hasattr(safety, "check_and_recover_pose"):
                pos = safety.check_and_recover_pose(pos, t)
                pos_arr = np.asarray(pos, dtype=float)
            if hasattr(safety, "monitor_peer_telemetry"):
                safety.monitor_peer_telemetry(t, communicator.peer_telemetry)

            total_vel, wp_index, avoid_info = swarm.compute_command_velocity(pos, t, dt)
            mqtt_state, alert_vel, alert_reason = swarm.get_mqtt_alert_adjustment(pos_arr, t)
            total_vel_arr = np.asarray(total_vel, dtype=float)

            avoid_vel_arr = np.zeros(3, dtype=float)
            if avoid_info is not None and hasattr(avoidance, "last_repulsion_vel"):
                avoid_vel_arr = np.asarray(avoidance.last_repulsion_vel, dtype=float)
            nominal_vel_arr = total_vel_arr - avoid_vel_arr

            if hasattr(safety, "evaluate_and_filter_velocity"):
                safe_vel_arr, safety_state, safety_reason = safety.evaluate_and_filter_velocity(
                    pos=pos_arr,
                    nominal_vel=nominal_vel_arr,
                    avoidance_vel=avoid_vel_arr,
                    peers=communicator.peer_telemetry,
                    sim_t=t,
                )
                if safety_state != "EMERGENCY":
                    safe_vel_arr = safe_vel_arr + np.asarray(alert_vel, dtype=float)
                    if safety_state == "NORMAL" and mqtt_state != "NORMAL":
                        safety_state = mqtt_state
                        safety_reason = alert_reason
                cmd_vel = safe_vel_arr.tolist()
            else:
                safety_state = mqtt_state
                safety_reason = alert_reason
                cmd_vel = (total_vel_arr + np.asarray(alert_vel, dtype=float)).tolist()

            pos = flight.step_velocity(pos, cmd_vel, dt)

            communicator.publish_telemetry(t, pos, wp_index)
            swarm.process_incoming_alerts(t)

            detections = perception.step(
                sim_t=t,
                pos=pos,
                wp_index=wp_index,
                mqtt_connected=communicator.connected,
                avoid_active=(avoid_info is not None) or (safety_state == "AVOIDANCE"),
            )
            swarm.share_detections(t, pos, detections)

            if (t - last_log_t) >= config.LOG_INTERVAL_S:
                last_log_t = t
                peer_info = _format_peer_status(communicator.peer_telemetry)
                reason_suffix = f" ({safety_reason})" if safety_reason else ""
                print(
                    f"[{name}] t={t:.2f}s | wp={wp_index} | "
                    f"x={pos[0]:.2f} y={pos[1]:.2f} z={pos[2]:.3f} | "
                    f"state={safety_state}{reason_suffix}{peer_info}"
                )
    finally:
        communicator.disconnect()
        perception.close()


if __name__ == "__main__":
    run()