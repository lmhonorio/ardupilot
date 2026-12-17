"""Ensaio físico supervisionado das rotinas de entrada e saída da Raspberry."""
import argparse
import fcntl
import json
import math
import os
import re
import threading
import time

from docking_apriltag.entrar import stamp
from dominio_ros import domain
from mavros_msgs.msg import State
from mavros_msgs.srv import SetMode
from rclpy.qos import qos_profile_sensor_data
from localizacao_xy import DOCK_ARRIVAL_M
from missao_tag import nearest_order, submit_nearest
import ordem_xy as orders
from saida_dock import Monitor, handoff


def physical_finish(status, phase, station):
    """Allow only a measured, stationary precision miss inside the test corridor."""
    if (status.get('state') != 'interrompida' or not status.get('terminal_precision_miss')
            or not status.get('hold_confirmed') or not status.get('final_pose_stable')
            or status.get('tag_id') != station):
        return False
    dist = status.get('distance', math.inf)
    yaw = abs(status.get('heading_error_deg', math.inf))
    if phase == 'entrada':
        # Same envelope as the independent dock recognition before reversing.
        return status.get('kind') == 'docking' and dist <= .20 and yaw <= 20
    if status.get('kind') != 'saida' or status.get('leg_index') != 2:
        return False
    p2, end = status['approach_points'][-2:]
    length = math.dist(end, p2)
    if length < .01:
        return False
    ux, uy = [(a-b)/length for a,b in zip(end,p2)]
    dx, dy = [a-b for a,b in zip(status['registered_pose'][:2],end)]
    return (abs(dx*ux+dy*uy) <= .50 and abs(dy*ux-dx*uy) <= .12 and yaw <= 20)


def run(node, monitor, path, run_id, station, inside):
    steps = []
    data = dict(ensaio=run_id, planejados=20, estacao=station, tolerancia_entrada_m=DOCK_ARRIVAL_M, etapas=steps, estado='em execução')
    def save():
        data['revisao'] = data.get('revisao', 0) + 1
        orders.atomic(path, json.dumps(data, ensure_ascii=False, allow_nan=False).encode())

    lock = threading.Lock()
    latest = None
    generation = 0
    engaged = False
    aborted = False
    def heartbeat(msg):
        nonlocal latest, generation, aborted
        with lock:
            if latest is None or (latest.armed,latest.mode,latest.connected) != (msg.armed,msg.mode,msg.connected):
                generation += 1
            if engaged and (not msg.connected or not msg.armed or msg.mode not in ('GUIDED','HOLD')):
                aborted = True
            latest = msg

    node.create_subscription(State, '/mavros/state', heartbeat, qos_profile_sensor_data)
    client = node.create_client(SetMode, '/mavros/set_mode')
    def state():
        with lock:
            ok = latest and latest.connected and latest.armed and -.05 <= time.time()-stamp(latest) < 2.
            return (latest.mode if ok and not aborted else None), generation

    def request(mode):
        if not client.service_is_ready():
            raise ValueError('Serviço de modo indisponível')
        return client.call_async(SetMode.Request(custom_mode=mode))

    def require_hold(expected):
        if state() != expected or expected[0] != 'HOLD':
            raise ValueError('Rover deixou de confirmar o HOLD da etapa')

    def exit_order(hold):
        end = time.monotonic()+10
        while time.monotonic()<end:
            require_hold(hold)
            refs = monitor.refresh()
            if len(refs)==1 and refs[0].meta.get('tag_id', refs[0].meta['map_id']) == station:
                return handoff(refs,node,request,state,hold[1],start_mode='HOLD')
            time.sleep(.08)
        raise ValueError('FAST-LIO não confirmou a estação para a saída')

    def entry_order(hold):
        meta, points = nearest_order(monitor, lambda:state()==hold, required_tag=station)
        require_hold(hold)
        if node.count_publishers('/mavros/setpoint_raw/local'):
            raise ValueError('Outro controlador publica velocidades')
        if orders.status()['state'] in orders.ACTIVE:
            raise ValueError('Outra ordem ativa')
        guided = ('GUIDED', hold[1]+1)
        reply = request('GUIDED')
        try:
            end = time.monotonic()+5
            while time.monotonic()<end and state() in (hold,guided):
                if reply.done():
                    if not reply.result().mode_sent:
                        raise ValueError('Cube recusou GUIDED')
                    if state()==guided:
                        return submit_nearest(meta,points)
                time.sleep(.04)
            raise ValueError('Transição para GUIDED não confirmada')
        except Exception:
            if state()==guided:
                request('HOLD')
            raise

    active_job = None
    step = None
    save()
    try:
        end=time.monotonic()+5
        while state()[0] is None and time.monotonic()<end:
            time.sleep(.05)
        hold=state()
        require_hold(hold)
        engaged=True
        phases = [(0,'preparação')] if inside else []
        phases += [(i,phase) for i in range(1,21) for phase in ('entrada','saída')]
        for cycle,phase in phases:
            require_hold(hold)
            if orders.status()['state'] in orders.ACTIVE:
                raise ValueError('Existe outra ordem ativa')
            step=dict(ciclo=cycle, fase=phase, estado='preparando')
            steps.append(step)
            save()
            job = entry_order(hold) if phase=='entrada' else exit_order(hold)
            active_job = job['id']
            step.update(ordem=active_job, estado='executando')
            save()
            end=time.monotonic()+300
            while time.monotonic()<end:
                current=orders.status()
                if current.get('id')!=active_job or state()[0] not in ('GUIDED','HOLD'):
                    raise ValueError('Ordem substituída ou comando do operador')
                if current['state'] not in orders.ACTIVE:
                    break
                time.sleep(.12)
            else:
                raise TimeoutError('Tempo limite de cinco minutos na etapa')
            active_job=None
            step.update(estado=current['state'], mensagem=current.get('message'), erro_xy_m=current.get('distance'))
            save()
            expected='concluída' if phase=='entrada' else 'saída concluída'
            step['manobra_completa'] = current['state']==expected or physical_finish(current, phase, station)
            if not step['manobra_completa']:
                raise ValueError(current.get('message') or current['state'])
            hold=state()
            require_hold(hold)
            if current['state']!=expected:
                step.update(estado='fora da tolerância', estado_executor=current['state'])
            save()
            if phase=='entrada':
                # Leave time for the two fresh frames, including retries, before reversing.
                prefix=path.parent
                image_id=job['id']+('-interrompida' if current['state']=='interrompida' else '')
                end=time.monotonic()+21
                while time.monotonic()<end:
                    require_hold(hold)
                    if all((prefix/(image_id+suffix)).exists() for suffix in ('.jpg','-samsung.jpg')):
                        break
                    time.sleep(.1)
            time.sleep(.4)
        data['estado']='concluído'
    except (Exception, KeyboardInterrupt) as exc:
        data.update(estado='interrompido', motivo=str(exc) or 'cancelado')
        if step and step['estado'] in ('preparando','executando'):
            step.update(estado='interrompida',mensagem=data['motivo'])
        if active_job:
            try:
                orders.cancel(active_job)
            except ValueError:
                pass
        raise
    finally:
        save()


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--ensaio',required=True)
    p.add_argument('--estacao',type=int,required=True)
    p.add_argument('--partida',choices=('dentro','fora'),required=True)
    a=p.parse_args()
    if not re.fullmatch(r'[A-Za-z0-9_-]{1,64}',a.ensaio):
        p.error('Nome de ensaio inválido')
    folder=orders.ROOT/'evidencias_docking'
    folder.mkdir(parents=True,exist_ok=True)
    path=folder/f'ensaio-{a.ensaio}.json'
    with (orders.ROOT/'ensaio.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if path.exists():
            p.error('Este nome já identifica outro ensaio')
        with domain('ensaio_confiabilidade_dock',int(os.getenv('ROS_DOMAIN_ID',20))) as node, domain('ensaio_lio',21) as lidar:
            run(node,Monitor(lidar),path,a.ensaio,a.estacao,a.partida=='dentro')
