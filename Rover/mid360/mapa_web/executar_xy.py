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
from rclpy.context import Context
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2

from common.ros_cloud import cloud_xyz
from docking_apriltag.entrar import Controle, stamp
from localizacao_xy import Localizacao, Percurso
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


def navigate(meta, reference, cancelled, update, passive=False):
    registration = Localizacao(reference)
    geometry = Map(meta['yaw'], meta['sign'] == -1, meta['origin'])
    approach = Percurso(meta['goal'], meta.get('wall_center'))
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
        ctl = mission = None
        if not passive:
            node = stack.enter_context(domain('controlar_docking_xy', int(os.getenv('ROS_DOMAIN_ID', 20))))
            from home_xy import HomeDestino
            home = HomeDestino(node, meta)
            ctl = Controle(node)
            def finish(exc_type, exc, traceback):
                ctl.finish(require_hold=exc_type is None)
            stack.push(finish)
            if meta.get('mission_token'):
                from missao_tag import MissionFeed, matches_handoff
                mission = MissionFeed(node)
        started = time.monotonic()
        if not -.5 <= time.time() - meta['stamp'] <= 65:
            raise ValueError('A coleta enviada expirou')
        previous_stamp = last_good = last_report = 0.
        previous_raw = None
        best_distance = math.inf
        last_progress = started
        v = w = 0.
        matches = 0
        reason = 'Aguardando nuvem e odometria simultâneas'
        while time.monotonic() - started < 600:
            if cancelled():
                raise ValueError('Cancelado pelo operador')
            now = time.monotonic()
            if ctl is not None:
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
                    if (math.dist(raw[:3], meta['pose'][:3]) > .8 or
                            abs(math.remainder(raw[3]-meta['pose'][3], 2*math.pi)) > .65):
                        raise ValueError('Pose inicial incompatível com o mapa enviado')
                elif math.dist(previous_raw[:3], raw[:3]) > .35 or abs(
                        math.remainder(raw[3]-previous_raw[3], 2*math.pi)) > .35:
                    raise ValueError('Salto de posição ou rumo do FAST-LIO')
                previous_raw, previous_stamp = raw, ts
                try:
                    if not -.1 <= time.time()-ts < .55:
                        raise ValueError('Varredura atrasada')
                    pose, residual = registration.match(cloud_xyz(scan) * flip, raw, meta['exclusion'])
                    if time.time()-ts > .55:
                        raise ValueError('Registro atrasado')
                except ValueError as exc:
                    reason = str(exc)
                    matches = 0
                    v = w = 0.
                else:
                    matches += 1
                    last_good = time.monotonic()
                    result = dict(pose=pose, distance=math.dist(pose[:2], meta['goal']),
                                  approach_points=approach.points, residual=residual)
                    if passive and matches >= 3:
                        return result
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
                            ctl.velocity(0., 0.)
                        continue
                    previous_stage = approach.index
                    v, w, distance, done = approach.step(pose, ts)
                    with ctl.lock:
                        ctl.check()
                        result['home_status'] = home.step(pose, ts)
                    result.update(stage=approach.stage, leg_index=approach.index, leg_distance=distance)
                    if previous_stage != approach.index:
                        best_distance, last_progress = math.inf, last_good
                    if distance < best_distance - .02:
                        best_distance = distance
                        last_progress = last_good
                    if last_good - last_progress > 30:
                        raise ValueError('Sem aproximação mensurável ao destino por 30 s')
                    if done and matches >= 3:
                        return dict(result, message='Parada confirmada no destino do MID360')
                    if last_good-last_report >= .7:
                        update(**result)
                        last_report = last_good
            if not previous_stamp or time.time()-previous_stamp > .55:
                v = w = 0.
                matches = 0
                reason = 'Sem varredura recente'
            if ctl is not None and ctl.phase == 'controle':
                ctl.velocity(v, w)
            if time.monotonic() - (last_good or started) > (3 if last_good else 12):
                raise ValueError(reason)
            time.sleep(.055)
        raise ValueError('Tempo máximo da manobra atingido')
