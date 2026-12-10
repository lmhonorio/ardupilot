"""Laço de controle embarcado. O PC pode sair após a entrega do mapa."""
import contextlib
import math
import os
import threading
import time

import numpy as np
import rclpy
from message_filters import Subscriber, TimeSynchronizer
from nav_msgs.msg import Odometry
from mavros_msgs.msg import StatusText
from rclpy.context import Context
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2

from common.ros_cloud import cloud_xyz
from docking_apriltag.entrar import Controle, stamp
from filtro_movimento import FiltroMovimento
from localizacao_xy import Localizacao, ParadaXY, Percurso, SaidaDock, dock_cost, load_p2_calibration
from ordem_xy import ROOT
from servidor import Map


@contextlib.contextmanager
def domain(name, number):
    ctx = Context()
    rclpy.init(context=ctx, domain_id=number)
    node = rclpy.create_node(name, context=ctx)
    executor = SingleThreadedExecutor(context=ctx)
    executor.add_node(node)
    stop = threading.Event()
    def spin():
        try:
            while not stop.is_set() and ctx.ok():
                executor.spin_once(timeout_sec=.2)
        except ExternalShutdownException:
            pass
    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    try:
        yield node
    finally:
        stop.set()
        executor.wake()
        thread.join()
        executor.shutdown()
        node.destroy_node()
        ctx.try_shutdown()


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


def navigate(meta, reference, cancelled, update, passive=False, *, resume=None):
    registration = Localizacao(reference)
    motion = None if passive else FiltroMovimento(meta['goal'])
    geometry = Map(meta['yaw'], meta['sign'] == -1, meta['origin'])
    initial_pose = resume['raw'] if resume else meta['pose']
    exiting = meta.get('kind') == 'saida'
    docking = meta.get('kind') == 'docking'
    if exiting:
        approach = SaidaDock(meta['charging_xy'], meta['wall'])
        if math.dist(approach.points[-1], meta['goal']) > .001:
            raise ValueError('Destino de saída incompatível com o eixo da estação')
    else:
        calibration = load_p2_calibration(ROOT / 'giro_p2.json') if docking else None
        approach = Percurso(meta['goal'], meta['wall'] if meta.get('wall_center') is not None else None,
                            p2_calibration=calibration)
    flip = np.array([1, meta['sign'], meta['sign']], dtype=np.float32)
    latest = None
    def pair(scan, odom):
        nonlocal latest
        if scan.header.frame_id == 'camera_init':
            pose = geometry.lidar_pose(odom)
            if pose is not None:
                latest = stamp(odom), pose, scan

    with contextlib.ExitStack() as stack:
        lidar = stack.enter_context(domain('localizar_docking_xy', 21))
        cloud = Subscriber(lidar, PointCloud2, '/lio_pi/cloud_registered', qos_profile=qos_profile_sensor_data)
        odometry = Subscriber(lidar, Odometry, '/lio_pi/odometry', qos_profile=qos_profile_sensor_data)
        sync = TimeSynchronizer([cloud, odometry], 12)
        sync.registerCallback(pair)
        hold_since = awaiting_lidar_since = None
        hold_check = ParadaXY(docking=docking)
        measured_arrival = ParadaXY(docking=docking)
        ctl = mission = telemetry = None
        if not passive:
            node = stack.enter_context(domain('controlar_docking_xy', int(os.getenv('ROS_DOMAIN_ID', 20))))
            from home_xy import HomeDestino
            home = None if exiting else HomeDestino(node, meta)
            ctl = Controle(node)

            def send_velocity(v, w):
                ctl.velocity(v, w)
                motion.sent(time.time(), v, w)

            if docking:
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
        best_angle = best_distance = math.inf
        last_progress = started
        v = w = 0.
        matches = 0
        reason = 'Aguardando nuvem e odometria simultâneas'
        while time.monotonic() - started < 600:
            if cancelled():
                raise ValueError('Cancelado pelo operador')
            now = time.monotonic()
            if hold_since is not None:
                with ctl.lock:
                    state = ctl.state
                    if (not state.connected or state.mode != 'HOLD' or
                            not -.05 <= time.time()-stamp(state) < 2.5):
                        raise ValueError('Cube deixou de confirmar HOLD durante a medição final')
                if now-hold_start_monotonic > 6:
                    raise ValueError('Parada final instável em HOLD. Confira o erro X,Y e o rumo no mapa.')
            elif ctl is not None:
                if now-started < 4 and (ctl.state is None or not ctl.pub.get_subscription_count()):
                    time.sleep(.03)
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
                    elif ctl.state.mode != 'GUIDED':
                        raise ValueError('Operador deve selecionar GUIDED')
                    if ctl.phase == 'preparo' and mission is None:
                        ctl.request_guided()
                    if ctl.node.count_publishers('/mavros/setpoint_raw/local') > 1:
                        raise ValueError('Outro controlador está publicando velocidades')
            sample = latest
            if sample and sample[0] != previous_stamp:
                ts, raw, scan = sample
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
                    measured, residual = registration.match(cloud_xyz(scan) * flip, raw, meta['exclusion'])
                    if time.time()-ts > .55:
                        registration.correction = previous_correction
                        raise ValueError('Registro atrasado')
                    # HOLD and passive checks report the independent sensor measurement.
                    pose = measured
                    if motion is not None and hold_since is None:
                        try:
                            pose = motion.observe(ts, measured)
                        except ValueError:
                            registration.correction = previous_correction
                            raise
                except ValueError as exc:
                    hold_check.reset()
                    measured_arrival.reset()
                    approach.arrival.settling.reset()
                    if docking:
                        approach.p2_pivot.reset()
                        approach.arrival.final_pivot.reset()
                    reason = str(exc)
                    matches = 0
                    v = w = 0.
                else:
                    previous_raw = raw
                    matches += 1
                    last_good = time.monotonic()
                    result = dict(pose=pose, distance=math.dist(pose[:2], meta['goal']),
                                  approach_points=approach.points, residual=residual)
                    if motion is not None:
                        result.update(fast_lio_pose=raw, registered_pose=measured,
                                      model_weight=motion.model_weight if hold_since is None else 0.,
                                      model_innovation_m=motion.innovation_m)
                    yaw_error = 0.
                    if approach.heading is not None:
                        yaw_error = math.remainder(approach.heading-pose[3], 2*math.pi)
                        result.update(axis_heading_deg=math.degrees(approach.heading),
                                      heading_error_deg=math.degrees(yaw_error))
                    if docking and matches >= 3:
                        delta = approach.arrival.goal - pose[:2]
                        axis = approach.arrival.axis
                        projection = np.clip(delta @ axis, 0., math.dist(approach.points[0], approach.points[-1]))
                        result['segment_error_cm'] = 100. * float(np.linalg.norm(delta - projection*axis))
                        result.update(xy_error_cm=100. * result['distance'],
                                      dock_cost=dock_cost(result['distance'], result['heading_error_deg']))
                        if approach.p2_heading_error_deg is not None:
                            result['p2_heading_error_deg'] = approach.p2_heading_error_deg
                        if telemetry and (hold_since is None or ts > hold_since):
                            telemetry.measure(result)
                    if hold_since is not None:
                        # Ignore scans acquired before the Cube acknowledged HOLD.
                        if ts > hold_since and matches >= 3:
                            result.update(stage=approach.stage, leg_index=approach.index,
                                          leg_distance=result['distance'], speed_command_m_s=0.,
                                          yaw_rate_command_rad_s=0.)
                            update(**result)
                            if hold_check.observe(pose[:2], result['distance'], ts, yaw_error):
                                message = ('Saída em ré concluída 1 m além de P2' if exiting else
                                           'Parada confirmada no destino do MID360')
                                return dict(result, message=message)
                        continue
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
                    started_exit = exiting
                    previous_stage = approach.stage
                    try:
                        if docking:
                            # Map registration fixes absolute heading. Odometry measures the
                            # actual rotation without scan-to-map alignment jitter.
                            v, w, distance, done = approach.step(pose, ts, motion_yaw=raw[3])
                        else:
                            v, w, distance, done = approach.step(pose, ts)
                    except ValueError:
                        update(**result, stage=approach.stage, leg_index=approach.index,
                               leg_distance=math.dist(pose[:2], approach.points[approach.index]),
                               speed_command_m_s=0., yaw_rate_command_rad_s=0.)
                        raise
                    with ctl.lock:
                        ctl.check()
                        if home is not None:
                            result['home_status'] = home.step(pose, ts)
                    result.update(stage=approach.stage, leg_index=approach.index, leg_distance=distance,
                                  speed_command_m_s=v, yaw_rate_command_rad_s=w)
                    if previous_stage != approach.stage:
                        best_angle = best_distance = math.inf
                        last_progress = last_good
                    final_leg = approach.index == len(approach.points)-1
                    angle = approach.steering_error if docking else None
                    if exiting and final_leg:
                        angle = yaw_error
                    if angle is not None and abs(angle) < best_angle-math.radians(1):
                        best_angle, last_progress = abs(angle), last_good
                    if distance < best_distance - (.004 if final_leg else .02):
                        best_distance, last_progress = distance, last_good
                    if not done and last_good - last_progress > 30:
                        update(**result)
                        raise ValueError('Sem aproximação mensurável ao destino por 30 s')
                    # Require a full stable window on the actual LiDAR/map measurement.
                    # Commands alone cannot certify arrival if the wheels have slipped.
                    measured_distance = math.dist(measured[:2], meta['goal'])
                    measured_yaw = (math.remainder(approach.heading-measured[3], math.tau)
                                    if approach.heading is not None else 0.)
                    confirmed = False
                    if (final_leg and measured_distance <= measured_arrival.radius and
                            abs(measured_yaw) <= measured_arrival.yaw_tolerance):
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
            if hold_since is None and ctl is not None and ctl.phase == 'controle':
                send_velocity(v, w)
            if time.monotonic() - (last_good or started) > (3 if last_good else 12):
                raise ValueError(reason)
            time.sleep(.055)
        raise ValueError('Tempo máximo da manobra atingido')
