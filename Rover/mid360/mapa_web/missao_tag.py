"""Docking embarcado por item de missão, com suporte ao ciclo de ensaio do QGC."""
import contextlib
import hashlib
import json
import math
import os
import threading
import time
import uuid
from collections import deque

import numpy as np

import ordem_xy as orders


def marker(plan, *, legacy_home=False):
    from ciclo_dock import cycle_plan
    if not plan or not plan.waypoints:
        return None
    cycle = cycle_plan(plan)
    expected = cycle.entry if cycle else len(plan.waypoints)-1
    if plan.current_seq != expected:
        return None
    wp = plan.waypoints[expected]
    if wp.command == 92 and wp.param1 == 1:
        key = None  # Guided enable has no station ID; identify it from the camera.
    elif (wp.command == 42702 and wp.param1 == 42 and wp.param2 == 0 and
          math.isfinite(wp.param3) and wp.param3 == int(wp.param3) and 0 <= wp.param3 < 1000000):
        key = orders.map_id(int(wp.param3))
    else:
        return None
    return key, plan_token(plan, legacy_home=legacy_home)


def plan_token(plan, *, legacy_home=False):
    items = [[w.command, w.frame, w.param1,w.param2,w.param3,w.param4,w.x_lat,w.y_long,w.z_alt]
             for w in plan.waypoints]
    # ArduRover exposes HOME at seq=0. Updating HOME during docking must not
    # make the same final mission item look like a new mission.
    if len(items) > 1 and not legacy_home:
        items[0] = items[0][:6]
    return hashlib.sha256(json.dumps(items).encode()).hexdigest()


def matches_handoff(plan, meta):
    item = marker(plan)
    return (item is not None and item[1] == meta['mission_token'] and
            (item[0] is None or item[0] == meta['map_id']))


def visible_station(frames, now):
    visible = [key for key, frame in frames.items() if 0 <= now-frame[2] < 2.]
    if len(visible) > 1:
        raise ValueError('Várias estações visíveis; enquadre uma única estação')
    return visible[0] if visible else None


class MissionFeed:
    def __init__(self, node):
        from mavros_msgs.msg import WaypointList
        from mavros_msgs.srv import WaypointPull
        self.plan = None
        self.received = self.asked = 0.
        self.future = None
        self.client = node.create_client(WaypointPull, '/mavros/mission/pull')
        self.request = WaypointPull.Request
        node.create_subscription(WaypointList, '/mavros/mission/waypoints', self.update, 5)

    def update(self, msg):
        self.plan, self.received = msg, time.monotonic()

    def refresh(self):
        now = time.monotonic()
        if now-self.asked >= 2 and self.client.service_is_ready():
            if self.future and not self.future.done():
                if now-self.asked < 8:
                    return self.plan if now-self.received < 5 else None
                self.client.remove_pending_request(self.future)
            self.future = self.client.call_async(self.request())
            self.asked = now
        return self.plan if now-self.received < 5 else None


def stationary_window(scans, image_stamp, delay, now):
    """Cover the possible camera exposure through the latest paired LiDAR pose."""
    if not scans or not -.1 <= now-scans[-1][0] < .55:
        raise ValueError('Aguardando pose e nuvem recentes do FAST-LIO')
    end = scans[-1][0]
    start = min(image_stamp-delay, end-1.)
    if end < image_stamp or scans[0][0] > start:
        raise ValueError('Aguardando histórico de pose que cubra a identificação da tag')
    first = max(i for i,s in enumerate(scans) if s[0] <= start)
    window = scans[first:]
    initial = window[0]
    for previous, sample in zip(window, window[1:]):
        if not 0 < sample[0]-previous[0] <= .5:
            raise ValueError('Lacuna na odometria durante a identificação da tag')
        norm = np.linalg.norm(initial[3])*np.linalg.norm(sample[3])
        if (math.dist(initial[2][:3],sample[2][:3]) > .025 or norm == 0 or
                abs(np.dot(initial[3],sample[3]))/norm < math.cos(math.radians(1.5)/2)):
            raise ValueError('O rover se moveu desde a identificação; aguardando nova leitura da tag')
    return window


def scan_poses(live, samples):
    result = []
    for ts,points,odom_msg in samples:
        pose = live.lidar_pose(odom_msg)
        if pose is not None:
            q = odom_msg.pose.pose.orientation
            result.append((ts,points,pose,(q.x,q.y,q.z,q.w)))
    return result


def locate_wall(saved, reference, previous, scans, image, camera, delay, tag_size):
    from parede_dock import parede_por_registro, calibrar_parede
    from destino_apriltag import medir

    try:
        return parede_por_registro(saved['wall'], reference, scans, None, saved['exclusion'])
    except ValueError as exc:
        registration_error = str(exc)
    nearest = min(scans, key=lambda s: abs(s[0]-image[0]+delay/2))
    guess, _, _, _ = medir(nearest, image[1], camera, np.asarray(camera['position_from_lidar_m']),
                            saved['sign'], saved['yaw'], preview_size=tag_size)
    if previous is not None:
        # A FAST-LIO session may already have been registered to this map.
        # The old transform is only a candidate, never the current vehicle pose.
        wall, points = previous
        try:
            return parede_por_registro(wall, points, scans, guess, saved['exclusion'])
        except ValueError as exc:
            registration_error = str(exc)
    try:
        return calibrar_parede(np.empty((0,3)), [s[1] for s in scans], scans[-1][2], guess, tag_size)
    except ValueError as exc:
        raise ValueError(f'{registration_error}. Identificação geométrica do fundo: {exc}') from exc


def observe(node, expected, still_active, config):
    from functools import partial
    from common.ros_cloud import cloud_xyz
    from geometry_msgs.msg import PolygonStamped
    from message_filters import Subscriber, TimeSynchronizer
    from sensor_msgs.msg import PointCloud2
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data as qos
    from executar_xy import domain
    from servidor import Map
    from docking_apriltag.entrar import stamp

    sizes = {tag['id']:tag['size_m'] for station in config['registry'] for tag in station['apriltags']}
    if expected is not None and expected not in sizes:
        raise ValueError(f'AprilTag {expected} ausente do perfil da câmera')
    camera = config['camera']
    delay = camera.get('latency_bound_s')
    delay = .5 if delay is None else delay
    frames = {}
    raw_scans = deque(maxlen=120)
    mutex = threading.Lock()
    def pixels(key, msg):
        if msg.header.frame_id != 'docking_camera_optical' or len(msg.polygon.points) != 4:
            return
        corners = np.array([[p.x,p.y] for p in msg.polygon.points])
        ts = stamp(msg)
        if np.isfinite(corners).all() and 0 < ts <= time.time()+.05:
            with mutex:
                if key not in frames or ts > frames[key][0]:
                    frames[key] = ts,corners,time.monotonic()

    def pair(scan, pose):
        if scan.header.frame_id == pose.header.frame_id == 'camera_init':
            points = cloud_xyz(scan)
            with mutex:
                raw_scans.append((stamp(scan),points,pose))

    with contextlib.ExitStack() as stack:
        lidar = stack.enter_context(domain('observar_parede_missao',21))
        cloud = Subscriber(lidar,PointCloud2,'/lio_pi/cloud_registered',qos_profile=qos)
        odom = Subscriber(lidar,Odometry,'/lio_pi/odometry',qos_profile=qos)
        sync = TimeSynchronizer([cloud,odom],12)
        sync.registerCallback(pair)
        deadline = time.monotonic()+12
        while still_active():
            with mutex:
                if raw_scans and raw_scans[-1][0]-raw_scans[0][0] >= 2.+delay:
                    break
            if time.monotonic() >= deadline:
                raise ValueError('Sem histórico recente de nuvem e odometria do FAST-LIO')
            time.sleep(.08)
        else:
            raise ValueError('Comando de missão deixou de estar ativo')
        for key in sizes:
            sub = node.create_subscription(PolygonStamped,f'/docking/apriltag_{key}/pixels',
                                           partial(pixels,key),qos)
            stack.callback(node.destroy_subscription,sub)
        key = image = saved = None
        reason = 'Aguardando uma estação identificada pela câmera'
        deadline = time.monotonic()+25
        while still_active() and time.monotonic()<deadline:
            time.sleep(.12)
            with mutex:
                images, samples = dict(frames), list(raw_scans)
            candidate = visible_station(images,time.monotonic())
            if candidate is not None and expected is not None and candidate != expected:
                raise ValueError(f'Tag visível {candidate} difere da estação solicitada {expected}')
            if image is not None and candidate is not None and candidate != key:
                raise ValueError('A estação identificada mudou durante a projeção')
            if image is None:
                if candidate is None:
                    continue
                image = images[candidate]
                if key != candidate:
                    key = candidate
                    path = orders.ROOT/'mapas'/f'{key}.xy'
                    if not path.exists():
                        raise ValueError(f'Mapa {key} ainda não cadastrado')
                    payload = path.read_bytes()
                    digest = hashlib.sha256(payload).hexdigest()
                    saved, reference = orders.decode(payload)
                    orders.check_wall(saved.get('wall'))
                    previous = orders.previous_dock_geometry(key, digest)
                    live = Map(saved['yaw'], saved['sign']==-1, saved['origin'])
                    flip = np.array([1,saved['sign'],saved['sign']],dtype=np.float32)
            try:
                window = stationary_window(scan_poses(live,samples),image[0],delay,time.time())
            except ValueError as exc:
                reason = str(exc)
                if candidate == key and images[key][0] > image[0]:
                    image = images[key]
                continue
            try:
                scans = [(ts,points*flip,p,q) for ts,points,p,q in window]
                wall = locate_wall(saved,reference,previous,scans,image,camera,delay,sizes[key])
            except ValueError as exc:
                reason = str(exc)
                continue
            with mutex:
                samples = list(raw_scans)
                images = dict(frames)
                observed = visible_station(images,time.monotonic())
            if observed is not None and observed != key:
                raise ValueError('Outra estação apareceu durante a projeção')
            try:
                last = stationary_window(scan_poses(live,samples),image[0],delay,time.time())[-1]
            except ValueError as exc:
                reason = str(exc)
                if observed == key and images[key][0] > image[0]:
                    image = images[key]
                continue
            if still_active():
                return dict(version=1,id=uuid.uuid4().hex,collection=live.collection,
                            frame='camera_init',stamp=last[0],pose=last[2],map_id=key,
                            sign=saved['sign'],origin=saved['origin'],yaw=saved['yaw'],
                            exclusion=saved['exclusion'],wall=wall,tag_id=key,reference_sha256=digest)
        raise ValueError(reason if still_active() else 'Comando de missão deixou de estar ativo')


def main(check_id=None, config_path='/config/docking_apriltag.yaml'):
    from docking_apriltag.config import load
    from executar_xy import domain
    config = load(config_path)
    with domain('observar_comando_dock', int(os.getenv('ROS_DOMAIN_ID',20))) as node:
        if check_id is not None:
            from executar_xy import navigate
            seen = observe(node,check_id,lambda: True,config)
            meta, reference = orders.prepared_reference(seen)
            report = navigate(meta,reference,lambda: False,lambda **kw: None,passive=True)
            print(json.dumps(dict(tag=check_id,goal=meta['goal'],**report)), flush=True)
            return
        from mavros_msgs.srv import SetMode
        from saida_dock import AutoEdge, Monitor
        with domain('reconhecer_saida_dock', 21) as lidar:
            _manage(node, MissionFeed(node), Monitor(lidar), AutoEdge(),
                    node.create_client(SetMode, '/mavros/set_mode'), config)


def _manage(node, feed, monitor, edge, mode_client, config):
    from docking_apriltag.entrar import stamp
    from mavros_msgs.msg import State
    from rclpy.qos import qos_profile_sensor_data
    from mavros_msgs.srv import SetMode
    from saida_dock import handoff
    from ciclo_dock import CycleControl, cycle_plan
    state = None
    state_lock = threading.Lock()
    def request(mode):
        if not mode_client.service_is_ready():
            raise ValueError('Serviço de modo do MAVROS indisponível')
        return mode_client.call_async(SetMode.Request(custom_mode=mode))
    def heartbeat(msg):
        nonlocal state
        fresh = msg.connected and -.05 <= time.time()-stamp(msg) < 2.
        with state_lock:
            edge.update(msg.mode, msg.armed, fresh, time.monotonic())
            state = msg
    node.create_subscription(State,'/mavros/state',heartbeat,qos_profile_sensor_data)
    def read_state():
        with state_lock:
            msg = state
            mode = (msg.mode if msg and msg.connected and msg.armed
                    and -.05 <= time.time()-stamp(msg) < 2 else None)
            return mode, edge.changes

    consumed = exit_job = retry_from = reported_wait = None
    recognized = ()
    while True:
        time.sleep(.20)
        if exit_job is not None:
            job, generation = exit_job
            observed_state = read_state()
            current = orders.status()
            if current.get('id') != job or current['state'] not in orders.ACTIVE:
                if (current.get('id') == job and current['state'] == 'interrompida'
                        and read_state() == ('GUIDED', generation)):
                    try:
                        request('HOLD')
                    except ValueError as exc:
                        node.get_logger().warning(str(exc))
                exit_job = None
            elif current.get('checking_final_hold') and observed_state == ('HOLD', generation+1):
                continue  # The worker is measuring the settled pose after its HOLD request.
            elif observed_state != ('GUIDED', generation):
                try:
                    orders.cancel(job)
                except ValueError:
                    pass  # worker already recorded the terminal state
                exit_job = None
            else:
                continue
        try:
            refs = monitor.refresh()
        except (ValueError, OSError) as exc:
            node.get_logger().warning(f'Reconhecimento da estação: {exc}', throttle_duration_sec=5.)
            refs = []
        present = tuple(ref.meta['map_id'] for ref in refs)
        if present != recognized:
            recognized = present
            if present:
                node.get_logger().info(f'FAST-LIO confirma o rover no ponto de recarga: {present}')
        initial = read_state()
        if initial[0] != 'AUTO':
            continue
        if edge.pending and edge.ready_since is not None:
            if refs:
                consumed = edge.epoch
                edge.pending = False
                try:
                    generation = edge.changes
                    result = handoff(refs, node, request, read_state, generation)
                    exit_job = result['id'], generation+1
                    node.get_logger().info(f"Saída em ré entregue: estação {result['map_id']}")
                except (RuntimeError, ValueError, OSError) as exc:
                    node.get_logger().warning(str(exc))
                continue
            if time.monotonic()-edge.ready_since < 1.5:
                continue
            edge.pending = False
            current = orders.status()
            retry_from = ((initial, current.get('id'))
                          if current['state'] not in orders.ACTIVE else None)
        if consumed == edge.epoch:
            continue
        plan = feed.refresh()
        if not plan:
            continue
        item = marker(plan)
        claim = orders.ROOT/'mission-claim'
        if not item:
            # Sequence zero is HOME, including in the HOME + GuidedEnable plan.
            if 0 < plan.current_seq < len(plan.waypoints)-1:
                with orders.locked():
                    if orders.status()['state'] not in orders.ACTIVE:
                        claim.unlink(missing_ok=True)
            continue
        key, token = item
        cycle = cycle_plan(plan)
        retry_claim = None
        if claim.exists():
            previous = claim.read_text()
            if previous == token or previous == marker(plan, legacy_home=True)[1]:
                current = orders.status()
                if (not current.get('id') or current['state'] in orders.ACTIVE
                        or retry_from != (initial, current['id'])):
                    wait = (initial, token, current.get('id'))
                    if reported_wait != wait and current['state'] not in orders.ACTIVE:
                        node.get_logger().info('Item de docking já atendido. Para repetir fora da '
                                               'estação, selecione HOLD e depois AUTO.')
                        reported_wait = wait
                    continue
                retry_claim = (previous, current['id'])
        def active():
            return read_state() == initial and marker(feed.refresh()) == item
        controller = None
        try:
            if cycle:
                controller = CycleControl(node, feed, monitor, request, read_state, token, cycle)
                controller.check_resume(initial)
            seen = observe(node,key,active,config)
            if active():
                job = orders.activate_saved(dict(seen,mission_token=token), retry_claim=retry_claim)
                retry_from = None
                node.get_logger().info(f"Docking da missão entregue: mapa {seen['map_id']}")
                if controller:
                    controller.run(job['id'], seen['map_id'], initial[1])
        except (RuntimeError, ValueError, OSError) as exc:
            node.get_logger().warning(str(exc))
            if controller:
                consumed = edge.epoch
            time.sleep(3)
        finally:
            if controller:
                controller.close()


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--verificar',type=int,metavar='ID',help='Testar percepção e localização sem atuar')
    args = parser.parse_args()
    main(args.verificar)
