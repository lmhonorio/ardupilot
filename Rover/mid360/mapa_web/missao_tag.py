"""Docking embarcado por item de missão, com suporte ao ciclo de ensaio do QGC."""
from collections import deque
from contextlib import ExitStack
import hashlib
import json
import math
import os
import threading
import time
import uuid

import numpy as np

import ordem_xy as orders


def marker(plan, *, legacy_home=False):
    from ciclo_dock import cycle_plan
    if not plan or not plan.waypoints:
        return None
    from estacao import native_plan
    if native_plan(plan):
        return None
    cycle = cycle_plan(plan)
    expected = cycle.entry if cycle else len(plan.waypoints)-1
    while not cycle and expected > 0 and plan.waypoints[expected].command == 2501:
        expected -= 1
    if plan.current_seq != expected or expected == 0:
        return None
    wp = plan.waypoints[expected]
    if wp.command == 92 and wp.param1 == 1:
        key = None  # The onboard map provides the station.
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
            (meta.get('localization') == 'fast_lio_map' or item[0] is None or item[0] == meta['map_id']))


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


def nearest_order(monitor, still_active, *, required_tag=None, select_tag=None, on_timeout=None):
    from common.ros_cloud import cloud_xyz
    import cobertura
    from mapa_salvo import SavedReference
    from servidor import Map

    key, path = orders.active_map()
    payload = path.read_bytes()
    saved, cloud = orders.decode(payload)
    if saved.get('map_id') != key or saved.get('kind') != 'mapa':
        raise ValueError('Cadastro de mapa inconsistente')
    digest = hashlib.sha256(payload).hexdigest()
    stations = orders.map_stations(saved)
    if select_tag is not None:
        stations = {k: s for k, s in stations.items() if s['tag_id'] == select_tag}
    if not stations:
        raise ValueError('Cadastre um destino de recarga no mapa ativo.')
    live = Map(saved['yaw'], saved['sign'] == -1, saved['origin'])
    reference = SavedReference(cloud, dict(docking=saved, pose=saved['pose'], exclusion=saved['exclusion']), live)
    flip = np.array([1,saved['sign'],saved['sign']], dtype=np.float32)
    deadline = time.monotonic()+20
    reason = 'Aguardando nuvem e odometria recentes do FAST-LIO'
    camera = None
    lost = False
    last_camera = -math.inf
    visual_reason = ''
    history = deque(maxlen=100)
    with ExitStack() as resources:
        while still_active():
            if time.monotonic() >= deadline:
                if on_timeout is None:
                    break
                on_timeout(reason)
                # Preserve the same map, station selection and active session.
                # Discard stale image priors and accumulated scans after a loss.
                reference = SavedReference(cloud, dict(docking=saved, pose=saved['pose'],
                                           exclusion=saved['exclusion']), live)
                history.clear()
                lost = True
                visual_reason = ''
                deadline = time.monotonic()+20
                continue
            sample = monitor.latest
            if sample is None:
                time.sleep(.04)
                continue
            ts, scan, odom = sample
            age = time.time()-ts
            if not -.1 <= age < .55:
                reason = f'Nuvem e odometria fora de sincronia com a Raspberry (idade {age:.2f} s)'
                time.sleep(.04)
                continue
            if ts == reference.stamp:
                time.sleep(.04)
                continue
            raw = live.lidar_pose(odom)
            if raw is None:
                time.sleep(.04)
                continue
            history.append((ts, raw))
            if (lost and not reference.count and not reference.visual_prior
                    and time.monotonic()-last_camera > .20):
                from localizacao_apriltag import CameraLocalizer
                if camera is None:
                    camera = CameraLocalizer(None, '/config/docking_apriltag.yaml', None)
                    resources.callback(camera.close)
                optical = camera.locate(key, digest, live.collection, track=reference.track)
                last_camera = time.monotonic()
                visual_reason = optical['message']
                if optical['pose'] is not None:
                    if reference.suggest_camera_pose(ts, raw, history, optical['pose']):
                        visual_reason = f"AprilTag {optical['tag_id']} observado; confirmando pelo LiDAR"
                    else:
                        visual_reason = 'Aguardando 1 s de repouso para usar o AprilTag'
            fix = reference.locate((ts, cloud_xyz(scan)*flip, raw), live.collection, [])
            if fix['pose'] is None:
                reason = fix['message']
                lost = True
                if visual_reason:
                    reason += ' · ' + visual_reason
                continue
            station = min(stations.values(), key=lambda s: (math.dist(fix['pose'][:2], s['goal']), s['tag_id']))
            if required_tag is not None and station['tag_id'] != required_tag:
                raise ValueError(f"A estação mais próxima é {station['tag_id']}, esperada {required_tag}")
            origin, inverse = reference.inverse_frame()
            local = reference.station_layer()[str(station['tag_id'])]
            meta = dict(version=1, floor_runs=cobertura.reframe(saved.get("floor_runs", []),origin,inverse),
                        id=uuid.uuid4().hex, kind='docking', collection=live.collection,
                        frame='camera_init', stamp=ts, pose=raw, map_id=key, tag_id=station['tag_id'],
                        registration_source=fix['source'], map_pose=fix['pose'], registration_residual_m=fix['residual'],
                        localization='fast_lio_map', sign=saved['sign'], origin=saved['origin'],
                        yaw=saved['yaw'], exclusion=saved['exclusion'], reference_sha256=digest,
                        wall=local['wall'], wall_center=(local['wall'] or {}).get('center'),
                        goal=local['goal'], approach_points=local['approach_points'],
                        home_gps=(local.get('charging_point') or {}).get('gps'))
            if -.1 <= time.time()-ts < .55 and still_active():
                return meta, (cloud-origin) @ inverse
    raise ValueError(reason if still_active() else 'Comando de missão deixou de estar ativo')


def submit_nearest(meta, points, retry_claim=None):
    packet = orders.encode(meta, points)
    return orders.receive(packet, hashlib.sha256(packet).hexdigest(), retry_claim=retry_claim)


def main(check_id=None, *, dispatch=False, collection=None, preview_p2=False):
    from executar_xy import domain
    with domain('observar_comando_dock', int(os.getenv('ROS_DOMAIN_ID',20))) as node:
        if check_id is not None or dispatch:
            from saida_dock import Monitor
            from mavros_msgs.msg import State
            from docking_apriltag.entrar import stamp
            from rclpy.qos import qos_profile_sensor_data
            latest = None
            interrupted = threading.Event()
            def ready(msg):
                return msg is not None and msg.connected and msg.armed and msg.mode == 'GUIDED' and -.1 <= time.time()-stamp(msg) < 2.
            def state(msg):
                nonlocal latest
                if ready(latest) and not ready(msg):
                    interrupted.set()
                latest = msg
            def authorized():
                return not dispatch or (ready(latest) and not interrupted.is_set())
            if dispatch:
                node.create_subscription(State, '/mavros/state', state, qos_profile_sensor_data)
                deadline = time.monotonic()+4
                while latest is None and time.monotonic() < deadline:
                    time.sleep(.05)
                if not authorized():
                    raise ValueError('O destino direto exige GUIDED e armamento confirmados pela Cube.')
            with domain('localizar_estacao_mais_proxima', 21) as lidar:
                meta, points = nearest_order(Monitor(lidar), authorized, required_tag=check_id)
            if dispatch:
                if collection:
                    meta['collection'] = collection
                if not authorized():
                    raise ValueError('O estado da Cube mudou durante a localização.')
                print(json.dumps(submit_nearest(meta, points)), flush=True)
            elif preview_p2:
                from executar_xy import navigate
                report = navigate(meta, points, lambda: False, lambda **kw: None, passive=True)
                print(json.dumps(dict(map_id=meta['map_id'], tag_id=meta['tag_id'],
                                      frame='camera_init', pose=report['pose'], p2=meta['approach_points'][0],
                                      p2_staging=report.get('p2_staging', False), p2_rejoin=report.get('p2_rejoin'),
                                      via_p2=report.get('via_p2', []))), flush=True)
            else:
                print(json.dumps(dict(map_id=meta['map_id'], tag_id=meta['tag_id'], goal=meta['goal'],
                                      source=meta['registration_source'], pose=meta['pose'], map_pose=meta['map_pose'],
                                      residual_m=meta['registration_residual_m'], distance=math.dist(meta['pose'][:2],meta['goal']))), flush=True)
            return
        from mavros_msgs.srv import SetMode
        from saida_dock import AutoEdge, Monitor
        with domain('reconhecer_saida_dock', 21) as lidar:
            _manage(node, MissionFeed(node), Monitor(lidar), AutoEdge(),
                    node.create_client(SetMode, '/mavros/set_mode'))


def _manage(node, feed, monitor, edge, mode_client):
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

    from estacao import StationManager, native_plan
    station = StationManager(node)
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
        present = tuple((ref.meta['map_id'], ref.meta.get('tag_id',ref.meta['map_id'])) for ref in refs)
        if present != recognized:
            recognized = present
            if present:
                node.get_logger().info(f'FAST-LIO confirma o rover no ponto de recarga: {present}')
        if station.poll(monitor, refs):
            edge.pending = False
            continue
        initial = read_state()
        if initial[0] != 'AUTO':
            continue
        plan = feed.refresh()
        if not plan or native_plan(plan):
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
            seen, points = nearest_order(monitor, active)
            if active():
                job = submit_nearest(dict(seen,mission_token=token), points, retry_claim=retry_claim)
                retry_from = None
                node.get_logger().info(f"Docking da missão entregue: mapa {seen['map_id']}, "
                                       f"estação {seen['tag_id']}, localização {seen['registration_source']}")
                if controller:
                    controller.run(job['id'], seen['tag_id'], initial[1])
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
    options = parser.add_mutually_exclusive_group()
    options.add_argument('--verificar',type=int,metavar='ID',help='Testar percepção e localização sem atuar')
    options.add_argument('--planejar-p2',type=int,metavar='ID',help='Verificar a rota até P2 sem atuar')
    options.add_argument('--mais-proxima', action='store_true')
    args = parser.parse_args()
    try:
        main(args.verificar if args.planejar_p2 is None else args.planejar_p2,
             dispatch=args.mais_proxima, preview_p2=args.planejar_p2 is not None)
    except ValueError as exc:
        parser.exit(1, f'{exc}\n')
