"""Laço de controle embarcado. O PC pode sair após a entrega do mapa."""
import contextlib
import math
import os
import time

import numpy as np
from message_filters import Subscriber, TimeSynchronizer
from nav_msgs.msg import Odometry
from mavros_msgs.msg import StatusText
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool

import cobertura
from acesso_p2 import (AcessoP2, avoidance_enabled, direct_path, floor_radius, immediate_contact,
                       obstacle_on_axis, protection_radius)
from common.ros_cloud import cloud_xyz
from docking_apriltag.entrar import Controle, stamp
from dominio_ros import domain
from filtro_movimento import FiltroMovimento
from localizacao_xy import (DOCK_ARRIVAL_M, P2_ENTRY_RADIUS_M, P2_DRIFT_RADIUS_M, command, Localizacao, ParadaXY, Percurso, SaidaDock,
                            dock_cost, dock_stop_requested, load_p2_calibration)
from ordem_xy import ROOT, floor_segment_checker
from recuperacao_dock import StableFix, wait_fix
from servidor import Map


class DockTelemetry:
    def __init__(self, node):
        self.publisher = node.create_publisher(StatusText, '/mavros/statustext/send', 5)
        self.logger = node.get_logger()
        self.latest = None
        self.last_sent = -math.inf

    def measure(self, result):
        self.latest = result
        if time.monotonic()-self.last_sent >= 5.:
            self.send('Dock')

    def send(self, label):
        if self.latest is None:
            text = f'{label} sem pose'
        else:
            e = self.latest
            text = (f"{label} XY={e['xy_error_cm']:.2f}cm "
                    f"R={e['heading_error_deg']:+.2f}deg J={e['dock_cost']:.2f}")
        self.last_sent = time.monotonic()
        try:
            self.publisher.publish(StatusText(severity=StatusText.INFO, text=text))
        except RuntimeError as exc:
            self.logger.warning(f'Envio dos erros de docking ao MAVROS falhou: {exc}')


def direct_proximity_enabled(approach, measured):
    """Only a confirmed crossing in this job releases the final approach."""
    if approach.index != 2 or approach.p1_error is None:
        return True
    # Recheck the current side of P1 after a stop or relocalization.
    delta = np.asarray(measured[:2]) - approach.points[1]
    return not (float(delta @ approach.arrival.axis) >= 0.)


def navigate(meta, reference, cancelled, update, passive=False, *, resume=None):
    registration = Localizacao(reference)
    motion = None
    filter_until = -math.inf
    geometry = Map(meta['yaw'], meta['sign'] == -1, meta['origin'])
    initial_pose = resume['raw'] if resume else meta['pose']
    native = meta.get('station_token')
    exiting = meta.get('kind') == 'saida'
    docking = meta.get('kind') == 'docking'
    if exiting:
        approach = SaidaDock(meta['charging_xy'], meta['wall'])
        if math.dist(approach.points[-1], meta['goal']) > .001:
            raise ValueError('Destino de saída incompatível com o eixo da estação')
    else:
        calibration = load_p2_calibration(ROOT / 'giro_p2.json') if docking else None
        approach = Percurso(meta['goal'], meta['wall'] if meta.get('wall_center') is not None else None,
                            p2_calibration=calibration, require_p1=docking)
    if docking and approach.heading is None:
        raise ValueError('Entrada exige um eixo da estação cadastrado')
    floor = cobertura.from_runs(meta.get('floor_runs', []))
    floor_covers = floor_segment_checker(meta, floor)
    radius = protection_radius(meta['exclusion'], docking=docking)
    survey_radius = floor_radius(radius) if docking else radius
    direct = docking and not avoidance_enabled()
    access = AcessoP2(reference, approach, meta['wall'], meta['exclusion'],floor,
                      native_floor=floor_covers if meta.get('map_pose') is not None else None) if docking and not direct else None
    flip = np.array([1, meta['sign'], meta['sign']], dtype=np.float32)
    latest = None
    def pair(scan, odom):
        nonlocal latest
        if scan.header.frame_id == 'camera_init':
            pose = geometry.lidar_pose(odom)
            if pose is not None:
                q = odom.pose.pose.orientation
                latest = stamp(odom), pose, scan, (q.x, q.y, q.z, q.w)

    with contextlib.ExitStack() as stack:
        lidar = stack.enter_context(domain('localizar_docking_xy', 21))
        cloud = Subscriber(lidar, PointCloud2, '/lio_pi/cloud_registered', qos_profile=qos_profile_sensor_data)
        odometry = Subscriber(lidar, Odometry, '/lio_pi/odometry', qos_profile=qos_profile_sensor_data)
        sync = TimeSynchronizer([cloud, odometry], 12)
        sync.registerCallback(pair)
        hold_since = hold_start_monotonic = awaiting_lidar_since = None
        hold_check = ParadaXY(exiting=exiting)
        measured_arrival = ParadaXY(exiting=exiting)
        stopped_observations = StableFix()
        terminal_result = None
        ctl = mission = telemetry = source = None
        waiting_for_source = None
        if not passive:
            node = stack.enter_context(domain('controlar_docking_xy', int(os.getenv('ROS_DOMAIN_ID', 20))))
            from home_xy import HomeDestino
            home = None if exiting else HomeDestino(node, meta)
            if native:
                from estacao import StationControl
                ctl = StationControl(node, native, exiting)
            else:
                ctl = Controle(node)

            def held():
                return ctl.held() if native else ctl.state.mode == 'HOLD'


            def select_filter(message):
                nonlocal filter_until
                # mapScan renews the operator's selection every 0.5 s.
                filter_until = time.monotonic() + 2. if message.data else -math.inf

            node.create_subscription(Bool, '/mapscan/motion_filter_enabled', select_filter, 1)

            if native or (docking and os.getenv('LIO_DOCK_GATE') == '1'):
                from externalnav_dock import DockSource
                source = DockSource(node)

            def send_velocity(v, w):
                nonlocal waiting_for_source
                if source is not None and ctl.phase == 'controle':
                    if source.ready():
                        waiting_for_source = None
                    else:
                        v = w = 0.
                        if waiting_for_source is None:
                            waiting_for_source = time.monotonic()
                            update(message='Aguardando confirmação ExternalNav da Cube', externalnav_ready=False)
                if (v or w) and last_position is not None:
                    x,y,_,yaw = last_position
                    reach = math.copysign(abs(v)*.6, v)
                    ahead = [x+reach*math.cos(yaw), y+reach*math.sin(yaw)]
                    if not floor_covers(last_position,ahead,survey_radius):
                        ctl.velocity(0.,0.)
                        raise ValueError('Comando bloqueado na borda do piso mapeado.')
                ctl.velocity(v, w)
                if motion is not None:
                    motion.sent(time.time(), v, w)

            if docking and approach.heading is not None:
                telemetry = DockTelemetry(node)
            def finish(exc_type, exc, traceback):
                try:
                    if hold_since is None:
                        ctl.finish(require_hold=exc_type is None)
                finally:
                    if telemetry:
                        telemetry.send('Dock fim' if exc_type is None and hold_since is not None else 'Dock interr')
            stack.push(finish)
            if meta.get('mission_token'):
                from missao_tag import MissionFeed, matches_handoff
                mission = MissionFeed(node)
        started = time.monotonic()
        if not -.5 <= time.time() - (resume['stamp'] if resume else meta['stamp']) <= 65:
            raise ValueError('A coleta enviada expirou')
        previous_stamp = last_good = last_report = 0.
        previous_raw = None
        started_exit = False
        best_angle = best_distance = best_lateral = math.inf
        last_progress = started
        v = w = 0.
        matches = 0
        reason = 'Aguardando nuvem e odometria simultâneas'
        last_position = None
        first_failure = None
        resumes = 0
        final_retried = False

        def dock_needs_hold(pose):
            if approach.index != len(approach.points)-1:
                return False
            remaining = float((approach.arrival.goal - pose[:2]) @ approach.arrival.axis)
            return dock_stop_requested(math.dist(approach.arrival.goal, pose[:2]), remaining)

        def recover(cause):
            nonlocal previous_raw, previous_stamp, last_position, last_good, last_progress
            nonlocal motion, matches, v, w, hold_since, hold_start_monotonic, terminal_result, awaiting_lidar_since, first_failure
            nonlocal best_angle, best_distance, best_lateral, resumes, approach, waiting_for_source
            anchor = last_position if last_position is not None else initial_pose
            interrupted_leg = approach.index
            choose_start = approach.choose_start
            passage_error = approach.p1_error
            def authorize():
                with ctl.lock:
                    ctl.check()
                    if ctl.phase != 'hold_do_executor' or not held() or cancelled():
                        raise ValueError('Recuperação cancelada pelo operador')
                    if ctl.node.count_publishers('/mavros/setpoint_raw/local') > (0 if native else 1):
                        raise ValueError('Outro controlador assumiu a saída')
                if mission:
                    plan = mission.refresh()
                    if plan is not None and not matches_handoff(plan, meta):
                        raise ValueError('Missão mudou durante a recuperação')
                    return plan is not None
                return True
            motion = None
            update(recovering=True, stage='recuperando localização em HOLD', recovery_reason=cause,
                   motion_filter_active=False, model_weight=0., model_innovation_m=None,
                   message=cause, speed_command_m_s=0., yaw_rate_command_rad_s=0.)
            print(f'Docking em recuperação: {cause}', flush=True)
            if hold_since is None:
                ctl.hold_for_recovery()
            braked_at = time.monotonic()
            waiting_for_source = None

            def ready(ts):
                # The last AUX 307 request expires after 3 s. Let the Cube leave
                # a lost external-only source before requesting it again.
                now = time.monotonic()
                if now-braked_at >= 4. and source.ready():
                    return True
                update(realign_token=native, realign_at=now, realign_scan=ts,
                       externalnav_ready=False, stage='confirmando ExternalNav com freio ativo')
                return False

            while True:
                ts, raw, pose, residual, fix_source, arrived = wait_fix(
                    ctl, meta, registration, lambda:latest, anchor, authorize, update, dock_needs_hold,
                    ready=ready if native and docking else None)
                if not authorize() and not arrived:
                    update(message='Aguardando confirmação do item de missão')
                    continue
                distance = math.dist(meta['goal'], pose[:2])
                if arrived:
                    heading = 0. if approach.heading is None else math.remainder(approach.heading-pose[3], math.tau)
                    degrees = math.degrees(heading)
                    hold_since = time.time()
                    result = dict(pose=pose, registered_pose=pose, fast_lio_pose=raw, residual=residual,
                                  distance=distance, leg_distance=distance, xy_error_cm=100*distance,
                                  heading_error_deg=degrees, dock_cost=dock_cost(distance,degrees),
                                  motion_filter_active=False, model_weight=0., model_innovation_m=None,
                                  speed_command_m_s=0., yaw_rate_command_rad_s=0., recovering=False,
                                  leg_index=len(approach.points)-1, recovery_source=fix_source)
                    if telemetry:
                        telemetry.measure(result)
                    # The Cube is already in our HOLD. Use the same passive
                    # measurement phase as a normal stop, without requesting GUIDED.
                    hold_start_monotonic = time.monotonic()
                    with ctl.lock:
                        ctl.measuring_final_stop = True
                    terminal_result = result
                    update(**dict(result, checking_final_hold=True, hold_confirmed=True,
                                  stage='medindo parada em HOLD', message='HOLD confirmado pela Cube. Medindo a posição final.'))
                    return None
                if not authorize():
                    continue
                if native and docking:
                    if not -.1 <= time.time()-ts < .55 or not source.ready():
                        continue
                    update(realign_token=None, externalnav_ready=True)
                ctl.request_guided(expected_mode='HOLD')
                resumes += 1
                previous_raw, previous_stamp, last_position = raw, ts, pose
                # Discard speed, pivot and arrival histories from before braking.
                approach = Percurso(meta['goal'], meta.get('wall') if meta.get('wall_center') is not None else None,
                                    p2_calibration=calibration, require_p1=docking)
                if access is not None:
                    access.reset()
                approach.choose_start = choose_start
                approach.index = interrupted_leg
                approach.p1_error = passage_error
                measured_arrival.reset()
                hold_check.reset()
                hold_since = awaiting_lidar_since = first_failure = None
                last_good = last_progress = time.monotonic()
                best_angle = best_distance = best_lateral = math.inf
                matches = 0
                v = w = 0.
                update(recovering=False, checking_final_hold=False, stage=approach.stage,
                       resume_count=resumes, recovery_source=fix_source, message='Docking retomado por '+fix_source)
                return None

        while (docking and not passive) or time.monotonic() - started < 600:
            if cancelled():
                raise ValueError('Cancelado pelo operador')
            now = time.monotonic()
            if waiting_for_source is not None and now-waiting_for_source > 7. and ctl.phase == 'controle':
                ctl.velocity(0., 0.)
                if not docking:
                    raise ValueError('Cube sem confirmação de ExternalNav para a saída')
                waiting_for_source = None
                completed = recover('Cube sem confirmação de ExternalNav para docking')
                if completed: return completed
                continue
            if motion is not None and (now >= filter_until or hold_since is not None):
                motion = None
                v = w = 0.
                matches = 0
                update(motion_filter_active=False, model_weight=0., model_innovation_m=None)
            if hold_since is not None:
                with ctl.lock:
                    if docking or exiting:
                        ctl.check()
                    state = ctl.state
                    if (not state.connected or not held() or
                            not -.05 <= time.time()-stamp(state) < 2.5):
                        raise ValueError('Cube deixou de confirmar HOLD durante a medição final')
                if docking and now-hold_start_monotonic > 8.:
                    update(checking_final_hold=False, hold_confirmed=True, final_pose_stable=False,
                           stage='parada sem confirmação do FAST-LIO')
                    raise ValueError(f'HOLD confirmado, mas o FAST-LIO não confirmou repouso dentro de {100*DOCK_ARRIVAL_M:g} cm do destino')
                if not docking and now-hold_start_monotonic > 6:
                    raise ValueError('Parada final instável em HOLD. Confira o erro X,Y e o rumo no mapa.')
            elif ctl is not None:
                if now-started < 4 and (ctl.state is None or not ctl.pub.get_subscription_count() or (native and not ctl.request())):
                    time.sleep(.03)
                    continue
                if native and docking and ctl.phase == 'preparo' and meta.get('station_preheld'):
                    if not ctl.held():
                        raise ValueError('Frenagem inicial da estação não confirmada')
                    ctl.phase = 'hold_do_executor'
                    recover('Mapa recuperado após espera inicial. Revalidando a posição e a fonte')
                    continue
                with ctl.lock:
                    ctl.check()
                    if mission is not None and ctl.phase == 'preparo':
                        if ctl.state.mode != 'AUTO':
                            raise ValueError('Operador saiu de AUTO antes do docking')
                        plan = mission.refresh()
                        if plan is None:
                            if now-started > 10:
                                raise ValueError('Lista da missão indisponível no MAVROS')
                            time.sleep(.03)
                            continue
                        if not matches_handoff(plan, meta):
                            raise ValueError('Comando da missão mudou antes do docking')
                    elif not native and ctl.state.mode != 'GUIDED':
                        raise ValueError('Operador deve selecionar GUIDED')
                    if ctl.phase == 'preparo' and mission is None:
                        ctl.request_guided()
                    if ctl.node.count_publishers('/mavros/setpoint_raw/local') > (0 if native else 1):
                        raise ValueError('Outro controlador está publicando velocidades')
            sample = latest
            if sample and sample[0] != previous_stamp:
                ts, raw, scan, _ = sample
                if ts < previous_stamp:
                    raise ValueError('Relógio do FAST-LIO reiniciado')
                if previous_stamp and ts-previous_stamp > .55:
                    matches = 0
                if mission is not None and ctl.phase == 'preparo':
                    if (math.dist(raw[:3], meta['pose'][:3]) > .025 or
                            abs(math.remainder(raw[3]-meta['pose'][3], 2*math.pi)) > math.radians(1.5)):
                        raise ValueError('Rover se moveu entre a projeção e a transferência para GUIDED')
                if previous_raw is None:
                    if (math.dist(raw[:3], initial_pose[:3]) > .8 or
                            abs(math.remainder(raw[3]-initial_pose[3], 2*math.pi)) > .65):
                        raise ValueError('Pose inicial incompatível com o mapa enviado')
                previous_stamp = ts
                try:
                    if previous_raw is not None and (math.dist(previous_raw[:3], raw[:3]) > .35 or
                            abs(math.remainder(raw[3]-previous_raw[3], 2*math.pi)) > .35):
                        raise ValueError('Salto de posição ou rumo do FAST-LIO')
                    if not -.1 <= time.time()-ts < .55:
                        raise ValueError('Varredura atrasada')
                    previous_correction = registration.correction.copy()
                    scan_points = cloud_xyz(scan) * flip
                    measured, residual = registration.track(
                        scan_points, raw, meta['exclusion'],
                        tag_registered=docking and meta.get('registration_source') == 'apriltag_lidar')
                    if time.time()-ts > .55:
                        registration.correction = previous_correction
                        raise ValueError('Registro atrasado')
                    # HOLD and passive checks report the independent sensor measurement.
                    pose = measured
                    use_filter = hold_since is None and time.monotonic() < filter_until and not docking
                    if use_filter:
                        if motion is None:
                            motion = FiltroMovimento(meta['goal'])
                        try:
                            pose = motion.observe(ts, measured)
                        except ValueError:
                            registration.correction = previous_correction
                            raise
                except ValueError as exc:
                    hold_check.reset()
                    stopped_observations = StableFix()
                    measured_arrival.reset()
                    approach.arrival.settling.reset()
                    if docking:
                        approach.p2_pivot.reset()
                    reason = str(exc)
                    first_failure = first_failure or reason
                    matches = 0
                    v = w = 0.
                else:
                    previous_raw = raw
                    last_position = measured
                    first_failure = None
                    matches += 1
                    last_good = time.monotonic()
                    result = dict(pose=pose, distance=math.dist(pose[:2], meta['goal']),
                                  approach_points=approach.points, residual=residual,
                                  fast_lio_pose=raw, registered_pose=measured,
                                  motion_filter_active=use_filter,
                                  model_weight=motion.model_weight if use_filter else 0.,
                                  model_innovation_m=motion.innovation_m if use_filter else None)
                    yaw_error = 0.
                    if approach.heading is not None:
                        yaw_error = math.remainder(approach.heading-pose[3], 2*math.pi)
                        result.update(axis_heading_deg=math.degrees(approach.heading),
                                      heading_error_deg=math.degrees(yaw_error))
                    if exiting:
                        result.update(arrival_tolerance_m=hold_check.radius, xy_error_cm=100. * result['distance'])
                    if docking and approach.heading is not None and matches >= 3:
                        delta = approach.arrival.goal - pose[:2]
                        axis = approach.arrival.axis
                        projection = np.clip(delta @ axis, 0., math.dist(approach.points[0], approach.points[-1]))
                        result['cross_track_m'] = float(axis[1]*delta[0] - axis[0]*delta[1])
                        result['along_from_p2_m'] = float((pose[:2]-np.asarray(approach.points[0])) @ axis)
                        result['segment_error_cm'] = 100. * float(np.linalg.norm(delta - projection*axis))
                        result['target_bearing_error_deg'] = (math.degrees(math.remainder(
                            math.atan2(delta[1], delta[0])-pose[3], math.tau))
                            if result['distance'] > 1e-6 else None)
                        result.update(arrival_tolerance_m=DOCK_ARRIVAL_M, xy_error_cm=100. * result['distance'],
                                      dock_cost=dock_cost(result['distance'], result['heading_error_deg']))
                        if approach.p2_heading_error_deg is not None:
                            result['p2_heading_error_deg'] = approach.p2_heading_error_deg
                        if telemetry and (hold_since is None or ts > hold_since):
                            telemetry.measure(result)
                    if docking:
                        result.update(p1_confirmed=approach.p1_error is not None, p1_error_cm=(
                            100*approach.p1_error if approach.p1_error is not None else None))
                    if hold_since is not None:
                        # Ignore scans acquired before the Cube acknowledged HOLD.
                        if ts > hold_since and matches >= 3:
                            result.update(stage='medindo parada em HOLD' if docking else approach.stage,
                                          leg_index=approach.index,
                                          leg_distance=result['distance'], speed_command_m_s=0.,
                                          yaw_rate_command_rad_s=0.)
                            update(**result)
                            if docking:
                                inside = result['distance'] <= DOCK_ARRIVAL_M
                                if inside != (terminal_result['distance'] <= DOCK_ARRIVAL_M):
                                    stopped_observations = StableFix()
                                terminal_result = result
                                if stopped_observations.observe(ts, raw, measured):
                                    terminal = inside or final_retried or dock_needs_hold(measured)
                                    if terminal:
                                        def em_hold():
                                            with ctl.lock:
                                                state = ctl.state
                                                return (state.connected and held() and not cancelled()
                                                        and -.05 <= time.time()-stamp(state) < 2.5)
                                        try:
                                            from medicao_final_dock import medir_apos_hold
                                            result['medicao_tag2'] = medir_apos_hold(
                                                node, meta, em_hold, ROOT/'evidencias_docking'/'logsdedocking.txt')
                                        except Exception as exc:
                                            # Optical evidence is independent of the confirmed physical arrival.
                                            result['erro_log_tag2'] = str(exc)
                                            node.get_logger().error(f'Falha ao registrar distância da tag 2: {exc}')
                                    if inside:
                                        return dict(result, stage='parada final na estação' if native else 'parada final em HOLD',
                                                    hold_confirmed=True,
                                                    final_pose_stable=True, recovering=False, checking_final_hold=False,
                                                    arrival_tolerance_m=DOCK_ARRIVAL_M,
                                                    message=('Frenagem na estação' if native else 'HOLD') +
                                                            f' e repouso até {100*DOCK_ARRIVAL_M:g} cm do destino confirmados pelo FAST-LIO')
                                    if final_retried or dock_needs_hold(measured):
                                        update(**dict(result, hold_confirmed=True, final_pose_stable=True,
                                                      checking_final_hold=False, stage='parada fora do destino', terminal_precision_miss=True))
                                        raise ValueError(f"HOLD fora do raio de {100*DOCK_ARRIVAL_M:g} cm: erro X,Y {result['xy_error_cm']:.1f} cm")
                                    final_retried = True
                                    stopped_observations = StableFix()
                                    recover('Parada antes do destino. Revalidando a posição para a aproximação final.')
                            else:
                                if exiting:
                                    if not stopped_observations.observe(ts, raw, measured):
                                        continue
                                    if (approach.index != len(approach.points)-1 or
                                            not all(map(math.isfinite, (result['distance'], yaw_error)))):
                                        raise ValueError('Saída sem confirmação da etapa ou da pose final')
                                    miss = not hold_check.accepts(result['distance'], yaw_error)
                                    message = (f"Saída concluída em repouso. Erro X,Y {result['xy_error_cm']:.1f} cm "
                                               f"e rumo {math.degrees(yaw_error):+.1f}°.")
                                    if miss:
                                        message += ' Fora da referência de precisão, sem bloquear a missão.'
                                        node.get_logger().warning(message)
                                    return dict(result, message=message, stage='saída concluída',
                                                hold_confirmed=True, final_pose_stable=True,
                                                checking_final_hold=False, terminal_precision_miss=miss)
                                if not hold_check.observe(pose[:2], result['distance'], ts, yaw_error):
                                    continue
                                return dict(result, message='Parada confirmada no destino do MID360')
                        continue
                    access_command = None
                    if docking and matches >= 3:
                        approach.select_start(pose)
                        result['obstacle_avoidance'] = not direct
                    if access is not None and approach.index == 0:
                        access.observe(ts,scan_points,raw,registration.correction)
                        if matches >= 3:
                            try:
                                access_command = access.step(pose)
                                if not -.1 <= time.time()-ts < .55:
                                    raise ValueError('Varredura expirada durante o planejamento até P2.')
                            except ValueError as exc:
                                v = w = 0.
                                if ctl is not None and ctl.phase == 'controle':
                                    send_velocity(0.,0.)
                                if access.blocked_since is None:
                                    access.blocked_since = now
                                if last_good-last_report >= .7:
                                    update(stage='acesso a P2 bloqueado', message=str(exc), via_p2=[],
                                           speed_command_m_s=0., yaw_rate_command_rad_s=0.)
                                    last_report = last_good
                                if now-access.blocked_since > 4.:
                                    raise ValueError(f'Acesso a P2 interrompido: {exc}') from exc
                                continue
                            access.blocked_since = None
                            alignment_target = access.rejoin if access.rejoin is not None else access.p2
                            if not np.allclose(approach.alignment_target, alignment_target):
                                approach.aligning_p2 = False
                                approach.p2_pivot.reset()
                                best_angle = best_distance = math.inf
                                last_progress = last_good
                            approach.alignment_target = alignment_target
                            result.update(via_p2=access.path, p2_staging=access.staging,
                                          p2_rejoin=access.rejoin.tolist() if access.rejoin is not None else None,
                                          message='P2 sem acesso. Aproximação até o ponto livre de espera.'
                                          if access.staging else 'Acesso a P2 validado pelo MID360')
                    if matches >= 3 and direct:
                        path = direct_path(approach, measured, meta['wall'], radius)
                        vertices = [measured,*path]
                        if approach.index:
                            vertices.insert(1, approach.axis_target(measured))
                        else:
                            access_command = command(pose, path[0])
                        result.update(via_p2=path[:1] if not approach.index else [],
                                      p2_staging=False, p2_rejoin=None,
                                      message='Entrada direta sem desvio de obstáculos')
                    elif matches >= 3 and (access is None or approach.index != 0 or not access.staging):
                        start = access.path[-1] if docking and approach.index==0 and access.path else measured
                        vertices = [start]
                        if docking and approach.index in (1,2):
                            vertices.append(approach.axis_target(measured))
                        if docking and approach.index < 2:
                            vertices.append(approach.points[1])
                        vertices.append(meta['goal'])
                    else:
                        vertices = []
                    if vertices:
                        for a,b in zip(vertices,vertices[1:]):
                            if not floor_covers(a,b,survey_radius):
                                raise ValueError('Trajeto até o destino atravessa piso desconhecido no mapa.')
                            if access is not None and obstacle_on_axis(access.saved_xy,a,b,radius) is not None:
                                raise ValueError('Eixo bloqueado por retorno no raio de proteção.')
                    if passive and matches >= 3:
                        return result
                    if exiting and not started_exit:
                        if resume:
                            approach.resume_passage(measured, resume)
                        elif not approach.inside(measured):
                            raise ValueError('FAST-LIO não confirma o rover no destino de recarga')
                    if mission is not None and matches >= 3 and ctl.phase=='preparo':
                        with ctl.lock:
                            ctl.check()
                            if (ctl.state.mode != 'AUTO' or
                                    not matches_handoff(mission.refresh(), meta)):
                                raise ValueError('Comando da missão deixou de estar ativo')
                        ctl.request_guided(expected_mode='AUTO')
                    if passive or matches < 3:
                        v = w = 0.
                        if ctl is not None and ctl.phase == 'controle':
                            send_velocity(0., 0.)
                        continue
                    brake_now = docking and dock_needs_hold(measured)
                    if source is not None and not brake_now and not source.ready():
                        send_velocity(0., 0.)
                        v = w = 0.
                        continue
                    if source is not None and not brake_now:
                        source.publish_fix(ts)
                        result['externalnav_ready'] = True
                    started_exit = exiting
                    if exiting and approach.brake_at_exit(measured, ts):
                        update(**dict(result, checking_final_hold=True, speed_command_m_s=0.,
                                      yaw_rate_command_rad_s=0., stage='frenagem final da ré'))
                        ctl.hold_for_recovery(final_measurement=True)
                        hold_since = time.time()
                        hold_start_monotonic = time.monotonic()
                        v = w = 0.
                        continue
                    previous_stage = approach.stage
                    p2_radius = P2_DRIFT_RADIUS_M if docking and approach.aligning_p2 else P2_ENTRY_RADIUS_M
                    routing = (access_command is not None and (
                               (access is not None and (access.staging or len(access.path) > 1)) or
                               math.dist(pose[:2],approach.alignment_target) > p2_radius))
                    if routing:
                        approach.aligning_p2 = False
                        approach.p2_pivot.reset()
                        v,w,distance = access_command
                        done = False
                        target = np.asarray(approach.points[0] if direct else access.path[0])-pose[:2]
                        approach.steering_error = math.remainder(math.atan2(target[1],target[0])-pose[3],math.tau)
                    elif docking:
                        v, w, distance, done = approach.step(pose, ts, motion_yaw=raw[3])
                        if brake_now or done:
                            # Cut both outputs before telemetry or any more navigation work.
                            ctl.hold_for_recovery(final_measurement=True)
                            hold_since = time.time()
                            hold_start_monotonic = time.monotonic()
                            waiting_for_source = None
                            v = w = 0.
                            terminal_result = dict(result, stage='medindo parada em HOLD',
                                                   leg_index=len(approach.points)-1, leg_distance=result['distance'],
                                                   speed_command_m_s=0., yaw_rate_command_rad_s=0.,
                                                   checking_final_hold=True, hold_confirmed=True,
                                                   message='HOLD confirmado pela Cube. Medindo a posição final.')
                            update(**terminal_result)
                            continue
                    else:
                        v, w, distance, done = approach.step(pose, ts)
                    with ctl.lock:
                        ctl.check()
                        if home is not None:
                            result['home_status'] = home.step(pose, ts)
                    if direct:
                        # step() can confirm P1 on this very scan.
                        protect = direct_proximity_enabled(approach, measured)
                        result['proximity_stop_enabled'] = protect
                        if not protect:
                            result['message'] = 'P1 confirmado. Parada por proximidade desligada até o destino.'
                        elif v > 0 and immediate_contact(scan_points,raw,radius):
                            send_velocity(0.,0.)
                            raise ValueError('Parada de proximidade. Retorno imediato do MID360 à frente.')
                    if docking and approach.index != 0:
                        result['via_p2'] = []
                    stage = approach.stage
                    if routing and access is not None and access.staging:
                        stage = 'aguardando P2 livre' if access.waiting else 'aproximação até a espera de P2'
                    elif access is not None and approach.index == 0 and access.rejoin is not None:
                        stage = 'contorno até a retomada do eixo' if routing else 'alinhar na retomada do eixo'
                    elif routing and access is not None and len(access.path) > 1:
                        stage = 'desvio até P2'
                    if docking:
                        result['axis_target'] = approach.axis_target(pose).tolist() if approach.index else None
                        if approach.p1_error is not None:
                            result.update(p1_confirmed=True,p1_error_cm=100*approach.p1_error)
                    result.update(stage=stage, leg_index=approach.index, leg_distance=distance,
                                  speed_command_m_s=v, yaw_rate_command_rad_s=w)
                    if previous_stage != approach.stage:
                        best_angle = best_distance = best_lateral = math.inf
                        last_progress = last_good
                    final_leg = approach.index == len(approach.points)-1
                    angle = approach.steering_error if docking else None
                    if exiting and final_leg:
                        angle = yaw_error
                    if angle is not None and abs(angle) < best_angle-math.radians(1):
                        best_angle, last_progress = abs(angle), last_good
                    if distance < best_distance - (.004 if final_leg else .02):
                        best_distance, last_progress = distance, last_good
                    if docking and final_leg and 'cross_track_m' in result:
                        lateral = abs(result['cross_track_m'])
                        if lateral < best_lateral - .005:
                            best_lateral, last_progress = lateral, last_good
                    if routing and access is not None and access.waiting:
                        last_progress = last_good
                        best_angle = best_distance = math.inf
                    if not done and last_good - last_progress > 30:
                        update(**result)
                        raise ValueError('Sem aproximação mensurável ao destino por 30 s')
                    if not docking:
                        # Require a full stable window on the actual LiDAR/map measurement.
                        # Commands alone cannot certify arrival if the wheels have slipped.
                        measured_distance = math.dist(measured[:2], meta['goal'])
                        measured_yaw = (math.remainder(approach.heading-measured[3], math.tau)
                                        if approach.heading is not None else 0.)
                        confirmed = False
                        if final_leg and (exiting or measured_arrival.accepts(measured_distance, measured_yaw)):
                            confirmed = measured_arrival.observe(measured[:2], measured_distance, ts, measured_yaw)
                        else:
                            measured_arrival.reset()
                        if done and not confirmed:
                            if awaiting_lidar_since is None:
                                awaiting_lidar_since = last_good
                        else:
                            awaiting_lidar_since = None
                        if awaiting_lidar_since is not None and last_good-awaiting_lidar_since > 5.:
                            update(**result)
                            raise ValueError('Chegada estimada sem confirmação estável do LiDAR')
                        if done and confirmed and matches >= 3:
                            update(**result, checking_final_hold=True)
                            send_velocity(0., 0.)
                            if exiting:
                                ctl.hold_for_recovery(final_measurement=True)
                            else:
                                ctl.finish(require_hold=True)
                            hold_since = time.time()
                            hold_start_monotonic = time.monotonic()
                            continue
                    if last_good-last_report >= .7 or previous_stage != approach.stage:
                        update(**result)
                        last_report = last_good
            if not previous_stamp or time.time()-previous_stamp > .55:
                v = w = 0.
                matches = 0
                reason = 'Sem varredura recente'
                first_failure = first_failure or reason
            if hold_since is None and ctl is not None and ctl.phase == 'controle':
                send_velocity(v, w)
            if hold_since is None and time.monotonic() - (last_good or started) > (3 if last_good else 12):
                if docking and ctl is not None and ctl.phase in ('controle','hold_do_executor'):
                    completed = recover(first_failure or reason)
                    if completed: return completed
                    continue
                raise ValueError(reason)
            time.sleep(.055)
        raise ValueError('Tempo máximo da manobra atingido')
