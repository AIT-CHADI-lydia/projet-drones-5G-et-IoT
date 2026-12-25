# main.py
# Orchestration de la simulation : 1 maitre stationnaire + 2 esclaves

import numpy as np
from collections import deque
from controller import Supervisor

import config

from flight_controller import FlightController
from navigation import Navigator
from collision_avoidance import CollisionAvoidance
from perception import PerceptionSystem
from communication import MqttCommunicator
from swarm_manager import SwarmManager
from safety_manager import SafetyManager, STATE_NORMAL
from object_tracker import ObjectTracker
from environment import EnvironmentController


# ==========================================================
# INFORMATIONS SUR LES DRONES DISTANTS
# ==========================================================

def _format_peer_status(peer_telemetry):

    if not peer_telemetry:
        return ""

    messages = []

    for peer_id, info in sorted(peer_telemetry.items()):
        if peer_id not in config.DRONE_NAMES or not isinstance(info, dict):
            continue
        try:
            pos = np.asarray(info.get("pos"), dtype=float)
            if pos.shape != (3,) or not np.all(np.isfinite(pos)):
                continue
        except (TypeError, ValueError):
            continue
        messages.append(
            f"{peer_id}:({pos[0]:.2f},{pos[1]:.2f},{pos[2]:.2f})"
        )

    if not messages:
        return ""

    return " | RX " + ", ".join(messages)


# ==========================================================
# INFORMATIONS SUR LE RISQUE PRINCIPAL
# ==========================================================

def _format_risk_status(swarm):

    risk = swarm.get_highest_risk()

    if risk is None:
        return " | risk=NONE"

    object_id = risk.get("object_id", "unknown")
    level = risk.get("risk_level", "NORMAL")

    crossing_time = risk.get("crossing_time_s")

    text = f" | risk={level} | object={object_id}"

    if crossing_time is not None:
        try:
            ttc = float(crossing_time)
            if np.isfinite(ttc):
                text += f" | TTC={ttc:.2f}s"
        except (TypeError, ValueError):
            pass

    return text


# ==========================================================
# VERIFICATION DE L'ARCHITECTURE ET DES OBSERVATIONS
# ==========================================================

def _validate_startup(name, timestep):
    if (len(config.DRONE_NAMES) != 3
            or len(config.SLAVE_DRONES) != 2
            or len(set(config.DRONE_NAMES)) != 3
            or set(config.DRONE_NAMES) != {config.MASTER_DRONE, *config.SLAVE_DRONES}
            or set(config.SLAVE_DRONES) != {config.AUTHORIZED_SLAVE, config.RESTRICTED_SLAVE}):
        raise ValueError("config.py : architecture attendue = un maitre + deux esclaves")
    if name not in config.DRONE_NAMES:
        raise ValueError(
            f"Nom Webots inconnu : {name!r}. Le champ name doit etre un de "
            f"{config.DRONE_NAMES}"
        )
    for drone in config.DRONE_NAMES:
        expected = "MASTER" if drone == config.MASTER_DRONE else "SLAVE"
        if config.DRONE_ROLES.get(drone) != expected:
            raise ValueError(f"{drone}: role incorrect dans config.py")
        if drone not in config.INITIAL_POSES or drone not in config.DRONE_FLIGHT_BOUNDS:
            raise ValueError(f"{drone}: position initiale ou enveloppe manquante")
    if timestep <= 0:
        raise ValueError("basicTimeStep Webots doit etre positif")


def _physical_zone(position):
    # Convention commune a MissionManager et SwarmManager :
    # la frontiere y=0 appartient a la zone autorisee.
    try:
        p = np.asarray(position, dtype=float)
        if p.shape != (3,) or not np.all(np.isfinite(p)):
            return None
    except (TypeError, ValueError):
        return None
    zone = "interdite" if p[1] > config.ZONE_BOUNDARY_Y else "autorisee"
    bounds = config.INDUSTRIAL_ZONES[zone]
    return (zone if bounds["x_bounds"][0] <= p[0] <= bounds["x_bounds"][1]
            and bounds["y_bounds"][0] <= p[1] <= bounds["y_bounds"][1]
            else "hors_zone")


def _normalize_local_zones(objects):
    # Compatibilite avec les anciens trackers qui classaient y=0 en
    # zone interdite. Ne modifie pas les positions ni les preuves visuelles.
    result = []
    for obj in objects:
        item = dict(obj)
        zone = _physical_zone(item.get("position"))
        if zone is not None:
            history = item.get("history") or []
            previous = _physical_zone(history[-2].get("position")) if len(history) >= 2 else zone
            if previous is None:
                previous = item.get("previous_zone", zone)
            item.update(
                zone=zone,
                previous_zone=previous,
                zone_changed=(previous != zone),
                crossed_into_restricted=(previous == "autorisee" and zone == "interdite"),
                crossed_into_authorized=(previous == "interdite" and zone == "autorisee"),
            )
        result.append(item)
    return result


# ==========================================================
# PROGRAMME PRINCIPAL
# ==========================================================

def run():

    # ------------------------------------------------------
    # INITIALISATION WEBOTS
    # ------------------------------------------------------

    robot = Supervisor()

    timestep = int(robot.getBasicTimeStep())

    dt = timestep / 1000.0

    name = robot.getName()
    _validate_startup(name, timestep)
    is_master = name == config.MASTER_DRONE
    environment = None

    role = config.DRONE_ROLES[name]

    zone = config.DRONE_ZONES.get(
        name, "unknown"
    )

    print("=" * 60)

    print(
        f"[{name}] Demarrage du controleur"
    )

    print(
        f"[{name}] Role={role} | Zone={zone} | "
        f"Altitude cible={config.get_target_z(name):.1f}m"
    )
    print(f"[{name}] Pose initiale={config.INITIAL_POSES[name]} | "
          f"Activite={'COORDINATION STATIONNAIRE' if is_master else 'PATROUILLE DE ZONE'}")

    print("=" * 60)

    # ------------------------------------------------------
    # INITIALISATION DES MODULES
    # ------------------------------------------------------

    flight = FlightController(
        robot,
        timestep,
        name
    )

    # Le pilote doit modifier son propre noeud, pas celui d'un autre drone.
    own_node = robot.getSelf()
    if own_node is None or flight.trans_field is None or flight.rot_field is None:
        raise RuntimeError(
            f"{name}: acces au noeud impossible. Verifier supervisor TRUE "
            "et les champs translation/rotation dans Webots."
        )
    if (hasattr(own_node, "getId") and hasattr(flight.node, "getId")
            and own_node.getId() != flight.node.getId()):
        raise RuntimeError(f"{name}: le DEF et le name designent deux robots differents")

    # Un seul superviseur anime les vehicules et camions.
    if is_master:
        environment = EnvironmentController(robot)

    navigator = Navigator(name)

    avoidance = CollisionAvoidance(name)

    communicator = MqttCommunicator(name)

    safety = SafetyManager(name)

    object_tracker = ObjectTracker(
        robot,
        name
    )

    perception = PerceptionSystem(
        name,
        flight.camera,
        supervisor=robot
    )

    swarm = SwarmManager(
        name,
        navigator,
        avoidance,
        communicator
    )

    # RiskManager et MissionManager sont deja
    # initialises dans SwarmManager.

    # ------------------------------------------------------
    # REINITIALISATION
    # ------------------------------------------------------

    if config.RESET_ON_START:

        flight.reset_to_initial_pose()

    navigator.reset()

    safety.reset()

    object_tracker.reset()

    if hasattr(avoidance, "reset"):

        avoidance.reset()

    # ------------------------------------------------------
    # CONNEXION MQTT
    # ------------------------------------------------------

    communicator.connect()

    last_log_t = -float("inf")

    safety_state = STATE_NORMAL

    safety_reason = ""
    replay_history = deque(maxlen=config.OBSERVATION_BUFFER_MAX_ITEMS)
    last_cross_check = {}
    peer_mission_snapshot = {}
    previous_cmd_vel = np.zeros(3, dtype=float)
    previous_health_state = None
    previous_link_state = None

    # ======================================================
    # BOUCLE PRINCIPALE DE SIMULATION
    # ======================================================

    try:

        while robot.step(timestep) != -1:

            t = robot.getTime()
            if environment is not None:
                environment.update(dt)

            # Actualiser la 5G AVANT toutes les publications du pas courant.
            link_state = communicator.update_link(t)
            if link_state != previous_link_state:
                print(f"[{name}][5G] Etat du lien : {link_state}")
                previous_link_state = link_state

            # ==============================================
            # 1. RECUPERATION DE LA POSITION DU DRONE
            # ==============================================

            pos = flight.get_position()

            if pos is None:
                continue

            raw_pos = pos
            pos = safety.check_and_recover_pose(
                pos,
                t
            )

            pos_arr = np.asarray(
                pos,
                dtype=float
            )

            # ==============================================
            # 2. SURVEILLANCE DE LA COMMUNICATION
            # ==============================================

            peer_telemetry = (
                communicator.get_peer_telemetry()
            )

            safety.monitor_peer_telemetry(
                t,
                peer_telemetry
            )

            peer_health = communicator.get_peer_health()

            # Les alertes IoT doivent etre disponibles avant la fusion.
            # SwarmManager vide la file MQTT et conserve leur contexte.
            swarm.process_incoming_alerts(t)
            iot_alerts = swarm.get_recent_iot_alerts(t)

            # ==============================================
            # 3. LOCALISATION ET SUIVI DES OBJETS
            # ==============================================

            local_objects = _normalize_local_zones(
                object_tracker.update(
                    drone_position=pos_arr,
                    sim_t=t
                )
            )

            # Les objets sont localises dans Webots
            # avec leur position, vitesse et direction.

            # ==============================================
            # 4. PERCEPTION CAMERA ET DETECTION YOLO
            # ==============================================

            detections = perception.step(
                sim_t=t,

                pos=pos_arr,

                wp_index=navigator.wp_index,

                mqtt_connected=communicator.connected,

                avoid_active=(
                    safety_state == "AVOIDANCE"
                ),

                tracked_objects=local_objects,
                mission_state=swarm.get_mission_state()
            )

            # Etat de sante evalue une seule fois par pas, avec la
            # commande effectivement appliquee au pas precedent.
            perception_health = perception.get_perception_health(t)
            health = safety.update_health(
                sim_t=t,
                pos=raw_pos,
                commanded_velocity=previous_cmd_vel,
                perception_health=perception_health,
                peer_health=peer_health
            )
            health_command = safety.get_health_navigation_command()

            if health.get("health_state") != previous_health_state:
                print(f"[{name}][HEALTH] {health.get('health_state')} | "
                      f"defauts={health.get('faults', [])}")
                previous_health_state = health.get("health_state")

            # Une panne camera simulee ne doit pas produire de nouvelles
            # confirmations visuelles. Les positions Webots restent des
            # donnees de simulation, non des mesures camera.
            camera_fault = "CAMERA_FAILURE" in health.get("faults", [])
            camera_fault = camera_fault or perception_health.get("camera_state") == "UNAVAILABLE"
            if camera_fault:
                detections = []
                enriched_objects = perception.fuse_observations(
                    local_objects, detections=[], sim_t=t
                )
                for item in enriched_objects:
                    item.update(visual_detected=False,
                                visual_confirmed=False,
                                visual_confidence=0.0)
                    item.pop("visual_t", None)
            else:
                enriched_objects = perception.fuse_observations(local_objects, sim_t=t)

            remote_objects = communicator.get_peer_objects(t)
            if config.ENABLE_CROSS_CHECK:
                checks = perception.cross_check_observations(enriched_objects, remote_objects, t)
                by_id = {check["object_id"]: check for check in checks}
                for item in enriched_objects:
                    check = by_id.get(item.get("object_id"))
                    if check is None:
                        continue
                    item["collaborative_confirmed"] = check["collaborative_confirmed"]
                    item["collaborative_observers"] = check["observers"]
                    # La corroboration ne constitue pas une identification geometrique.
                    oid = check["object_id"]
                    if t - last_cross_check.get(oid, -float("inf")) >= config.CROSS_CHECK_TIMEOUT_S:
                        if communicator.publish_cross_check(check):
                            last_cross_check[oid] = t

            # Fusion multisource : camera locale, camera distante et IoT.
            # Le score reste heuristique, distinct de la confirmation visuelle.
            enriched_objects = perception.fuse_multisensor(
                local_objects=enriched_objects,
                remote_objects=remote_objects,
                sim_t=t,
                iot_alerts=iot_alerts
            )

            # Les observations historiques ne servent jamais au pilotage courant.
            replay_history.extend(communicator.pop_observation_replay())
            for message in communicator.pop_resync():
                sender = message.get("sender")
                if sender not in config.DRONE_NAMES or sender == name:
                    continue
                peer_mission_snapshot[sender] = message
                print(f"[{name}][RESYNC] {sender}: {message.get('mission_state')} | ID={message.get('mission_id')}")
                # Seul le maitre recoit les etats de mission des esclaves.
                # Une resynchronisation entre esclaves reste informative.
                if name in config.SLAVE_DRONES and sender == config.MASTER_DRONE:
                    active = swarm.mission_manager.get_active_mission()
                    if active is not None:
                        swarm.mission_manager._publish_status(active, active["status"], t)
            for message in communicator.pop_cross_check():
                print(f"[{name}][CROSS_CHECK] {message.get('object_id')} | corroboration={message.get('collaborative_confirmed', False)}")
            for message in communicator.pop_assistance():
                print(f"[{name}][ASSISTANCE] {message.get('sender')} | cible={message.get('object_id')}")

            # Transmission des detections normales
            # et anormales.

            swarm.share_detections(
                t,
                pos_arr,
                detections
            )

            # ==============================================
            # 5. ANALYSE DES RISQUES ET COORDINATION
            # ==============================================

            # SwarmManager assure :
            # - Reception des messages MQTT
            # - Partage des objets observes
            # - Analyse des risques
            # - Decisions du maitre
            # - Execution independante des missions des deux esclaves
            # - Gestion du relais
            # - Autonomie locale

            swarm.update_coordination(
                current_pos=pos_arr,

                local_objects=enriched_objects,

                sim_t=t,

                safety_state=safety_state,
                local_health=health,
                health_navigation_command=health_command
            )

            # ==============================================
            # 6. CALCUL DE LA COMMANDE DE NAVIGATION
            # ==============================================

            total_vel, wp_index, avoid_info = (
                swarm.compute_command_velocity(
                    pos_arr,
                    t,
                    dt
                )
            )

            # Recuperer separement les commandes pour
            # eviter d'appliquer deux fois la repulsion.

            nominal_vel = np.asarray(
                swarm.last_nominal_vel,
                dtype=float
            )

            avoidance_vel = np.asarray(
                swarm.last_repulsion_vel,
                dtype=float
            )

            # ==============================================
            # 7. EVALUATION DE LA SECURITE
            # ==============================================

            # Relire les positions des deux voisins avant le filtre de securite.
            peer_telemetry = communicator.get_peer_telemetry()

            safe_vel, safety_state, safety_reason = (
                safety.evaluate_and_filter_velocity(
                    pos=pos_arr,

                    nominal_vel=nominal_vel,

                    avoidance_vel=avoidance_vel,

                    peers=peer_telemetry,

                    sim_t=t,

                    dt=dt
                )
            )

            # La securite est prioritaire sur toutes
            # les commandes de mission.

            cmd_vel = np.asarray(
                safe_vel,
                dtype=float
            )

            # ==============================================
            # 8. FILTRAGE FINAL
            # ==============================================

            cmd_vel = safety.filter_final_velocity(
                pos_arr,
                cmd_vel,
                dt
            )

            safety_state = safety.get_state()

            safety_reason = safety.get_reason()

            # ==============================================
            # 9. APPLICATION DE LA COMMANDE
            # ==============================================

            pos = flight.step_velocity(
                pos_arr.tolist(),
                cmd_vel.tolist(),
                dt
            )

            if pos is None:
                previous_cmd_vel = np.zeros(3, dtype=float)
                continue

            # Le FlightController peut limiter la commande horizontale et
            # calcule sa propre correction verticale. Conserver la commande appliquee.
            previous_cmd_vel = np.asarray(flight.current_vel, dtype=float).copy()

            # ==============================================
            # 10. PUBLICATION DE LA TELEMETRIE
            # ==============================================

            communicator.publish_telemetry(
                t,
                pos,
                wp_index,
                mission_state=swarm.get_mission_state(),
                safety_state=safety_state,
                mission_id=swarm.get_mission_id()
            )

            # Les observations, risques, missions
            # et heartbeats sont deja transmis
            # par SwarmManager et MissionManager.

            # ==============================================
            # 11. RECUPERATION DES ETATS
            # ==============================================

            mission_state = swarm.get_mission_state()

            mission_id = swarm.get_mission_id()

            navigation_mode = navigator.get_mode()

            mqtt_state = (
                "CONNECTED"
                if communicator.connected
                else "DISCONNECTED"
            )

            # ==============================================
            # 12. AFFICHAGE CONSOLE
            # ==============================================

            if (
                t - last_log_t
                >= config.LOG_INTERVAL_S
            ):

                last_log_t = t

                peer_info = _format_peer_status(
                    peer_telemetry
                )

                risk_info = _format_risk_status(
                    swarm
                )

                reason_suffix = (
                    f" ({safety_reason})"
                    if safety_reason
                    else ""
                )

                mission_suffix = (
                    mission_id
                    if mission_id is not None
                    else "NONE"
                )

                speed = float(
                    np.linalg.norm(previous_cmd_vel[:2])
                )
                fusion_count = sum(
                    bool(obj.get("fusion_corroborated", False))
                    for obj in enriched_objects
                )
                coverage = swarm.coverage_status
                coverage_text = ",".join(
                    f"{drone}:{state}" for drone, state in coverage.items()
                )
                peer_links = communicator.get_peer_connection_states()
                links_text = ",".join(f"{peer}:{state}" for peer, state in peer_links.items())
                handover_state = swarm.mission_manager.handover_state
                waypoint_text = "STATION" if is_master else str(wp_index)
                remote_missions_text = ""
                if is_master:
                    missions = swarm.mission_manager.get_remote_missions().values()
                    running = {"PENDING", "ACCEPTED", "EXECUTING"}
                    assignments = [
                        f"{r['mission']['receiver']}:{r['mission']['command']}:{r['status']}"
                        for r in missions if r["status"] in running
                    ]
                    remote_missions_text = " | missions_distantes=" + (
                        ",".join(assignments) if assignments else "NONE"
                    )
                comm_stats = communicator.get_communication_stats()
                latency_ms = comm_stats.get("last_5g_info", {}).get("latency_ms", 0.0)
                autonomy = swarm.mission_manager.autonomy_active
                battery = health.get("battery_percent", 0.0)

                print(
                    f"[{name}][{role}] "
                    f"t={t:.2f}s | "
                    f"wp={waypoint_text} | "
                    f"x={pos[0]:.2f} "
                    f"y={pos[1]:.2f} "
                    f"z={pos[2]:.2f} | "
                    f"v={speed:.2f}m/s | "
                    f"nav={navigation_mode} | "
                    f"mission={mission_state} | "
                    f"id={mission_suffix} | "
                    f"safety={safety_state}"
                    f"{reason_suffix} | "
                    f"objects={len(enriched_objects)} | "
                    f"MQTT={mqtt_state} | "
                    f"5G={link_state} ({latency_ms}ms) | "
                    f"health={health.get('health_state')} | "
                    f"battery={battery:.1f}% | "
                    f"fusion={fusion_count} | "
                    f"autonomy={'ON' if autonomy else 'OFF'} | "
                    f"coverage={coverage_text} | "
                    f"links={links_text} | "
                    f"handover={handover_state}"
                    f"{remote_missions_text}"
                    f"{risk_info}"
                    f"{peer_info}"
                )

    # ======================================================
    # GESTION DES ERREURS
    # ======================================================

    except KeyboardInterrupt:

        print(
            f"[{name}] Simulation interrompue."
        )

    except Exception as exc:

        print(
            f"[{name}][ERROR] {exc}"
        )

        raise

    # ======================================================
    # FERMETURE DES MODULES
    # ======================================================

    finally:

        communicator.disconnect()

        perception.close()

        print(
            f"[{name}] Controleur arrete."
        )


if __name__ == "__main__":

    run()
