"""Entrada com rover armado, controle em GUIDED e distância pelo MID360."""
import argparse
from collections import deque
import math
import os
from pathlib import Path
import sys
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PolygonStamped
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import SetMode
from nav_msgs.msg import Odometry
from rclpy.context import Context
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
import yaml

from common.ros_cloud import cloud_xyz
from .config import load
from .destino import ajuste_final, conferir_modo, dentro_da_tolerancia, objetivo, plano_da_tag, conferir_folga, wrap
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'mid360/mapa_web'))
from navegacao import route, steer
from servidor import Map


def stamp(msg):
    t = msg.header.stamp
    return t.sec+t.nanosec*1e-9


class Controle:
    def __init__(self,node):
        self.node = node
        self.state = None
        self.phase = 'preparo'
        self.measuring_final_stop = False
        self.modo_anterior = None
        self.desarmado_em_guided = False
        self.cancelled = None
        self.lock = threading.RLock()
        self.tag = None
        self.scans = deque(maxlen=10)
        self.history = deque(maxlen=100)
        self.map = None
        self.pub = node.create_publisher(PositionTarget,'/mavros/setpoint_raw/local',1)
        self.mode = node.create_client(SetMode,'/mavros/set_mode')
        node.create_subscription(State,'/mavros/state',self.state_cb,qos_profile_sensor_data)

    def state_cb(self,msg):
        with self.lock:
            self.state = msg
            try:
                self.check()
                if self.phase == 'transicao' and msg.mode == 'GUIDED':
                    self.phase = 'controle'
            except ValueError as exc:
                if self.cancelled is None:
                    self.desarmado_em_guided = (self.phase != 'preparo' and msg.connected
                                                 and msg.mode == 'GUIDED' and not msg.armed)
                    self.cancelled = str(exc)
                elif msg.mode != 'GUIDED' or msg.armed or not msg.connected:
                    self.desarmado_em_guided = False

    def check(self):
        if self.cancelled:
            raise ValueError(self.cancelled)
        msg = self.state
        if msg is None or not msg.connected or not -.05<=time.time()-stamp(msg)<2.5:
            raise ValueError('Sem estado recente da Cube')
        if self.phase in ('pedindo_hold', 'hold_do_executor'):
            # With zero output and an explicit final HOLD, we can still *measure*
            # the stationary LiDAR pose while the Cube reports MAV_STATE_CRITICAL.
            passive_critical = self.measuring_final_stop and msg.system_status == 5
            if (not msg.armed or (msg.system_status >= 5 and not passive_critical) or
                    msg.mode not in (('GUIDED', 'HOLD') if self.phase == 'pedindo_hold' else ('HOLD',))):
                raise ValueError('Recuperação cancelada pelo modo, desarmamento ou falha da Cube')
            return
        conferir_modo(msg.mode,msg.armed,self.phase,self.modo_anterior)

    def set_mode(self,name):
        if not self.mode.service_is_ready():
            raise ValueError('Serviço de modo do MAVROS indisponível')
        return self.mode.call_async(SetMode.Request(custom_mode=name))

    def hold_for_recovery(self, *, final_measurement=False):
        with self.lock:
            self.velocity(0., 0.)  # also verifies ownership of GUIDED
            self.measuring_final_stop = final_measurement
            self.phase = 'pedindo_hold'
            reply = None
        end = time.monotonic()+4
        next_request = 0.
        while time.monotonic() < end:
            with self.lock:
                self.check()
                if self.state.mode == 'HOLD':
                    self.phase = 'hold_do_executor'
                    return
                # A dropped service reply must not mask an actual HOLD heartbeat.
                # Retry the terminal request while we still own armed GUIDED.
                now = time.monotonic()
                if reply is None or (final_measurement and now >= next_request):
                    reply = self.set_mode('HOLD')
                    next_request = now + 1.
                elif reply.done() and not final_measurement and not reply.result().mode_sent:
                    raise ValueError('Cube recusou HOLD de recuperação')
            time.sleep(.04)
        raise ValueError('HOLD do executor não confirmado')

    def request_guided(self, expected_mode=None):
        with self.lock:
            self.check()
            if self.measuring_final_stop and self.state.system_status >= 5:
                raise ValueError('Cube em estado crítico durante confirmação da parada')
            self.measuring_final_stop = False
            if expected_mode is not None and self.state.mode != expected_mode:
                raise ValueError('Operador mudou o modo antes da transição para GUIDED')
            if self.node.count_publishers('/mavros/setpoint_raw/local')>1 or not self.pub.get_subscription_count():
                raise ValueError('Saída de comando ocupada ou sem MAVROS')
            if self.state.mode == 'GUIDED':
                self.phase = 'controle'
                return
            self.modo_anterior = self.state.mode
            self.phase = 'transicao'
            reply = self.set_mode('GUIDED')
        end = time.monotonic()+4
        while time.monotonic()<end:
            with self.lock:
                self.check()
                if reply.done() and not reply.result().mode_sent:
                    raise ValueError('Cube recusou GUIDED')
                if self.state.mode=='GUIDED':
                    self.phase='controle'
                    return
            time.sleep(.03)
        raise ValueError('GUIDED não confirmado')

    def velocity(self,v,w):
        with self.lock:
            self.check()
            if self.phase!='controle' or self.state.mode!='GUIDED':
                raise ValueError('Sem autoridade GUIDED')
            msg = PositionTarget()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.coordinate_frame = PositionTarget.FRAME_BODY_NED
            msg.type_mask = 1|2|4|64|128|256|1024
            msg.velocity.x=float(v)
            msg.yaw_rate=float(w)
            self.pub.publish(msg)

    def finish(self, require_hold=False):
        with self.lock:
            # A mode selected by the operator always wins, including in cleanup.
            if self.phase not in ('controle','transicao','pedindo_hold') or self.state.mode!='GUIDED':
                if require_hold and not (self.state.connected and self.state.mode == 'HOLD' and
                                         -.05 <= time.time()-stamp(self.state) < 2.5):
                    raise RuntimeError('Chegada sem confirmação de HOLD pela Cube')
                return
            if self.cancelled:
                if (not self.desarmado_em_guided or self.state.armed or not self.state.connected
                        or not -.05 <= time.time()-stamp(self.state) < 2.5):
                    if require_hold:
                        raise RuntimeError('Comando interrompido antes de confirmar HOLD')
                    return
            else:
                self.check()
                self.phase='controle'
                self.velocity(0.,0.)
            reply=self.set_mode('HOLD')
        end=time.monotonic()+4
        while time.monotonic()<end:
            with self.lock:
                if self.state.mode!='GUIDED' and time.time()-stamp(self.state)<2.5:
                    if require_hold and (not self.state.connected or self.state.mode != 'HOLD' or
                                         time.time()-stamp(self.state) < -.05):
                        raise RuntimeError(f'Chegada sem HOLD confirmado; modo {self.state.mode}')
                    print('Modo final da Cube:',self.state.mode,flush=True)
                    return
            if reply.done() and not reply.result().mode_sent:break
            time.sleep(.04)
        raise RuntimeError('Parada enviada; saída de GUIDED não confirmada pelo heartbeat')

    def odom(self,msg):
        self.map.odometry(msg)
        with self.map.lock:
            if self.map.pose_stamp!=stamp(msg) or self.map.pose is None:
                return
            with self.lock:
                self.history.append((self.map.pose_stamp,tuple(self.map.pose)))

    def visual(self,msg):
        if msg.header.frame_id!='docking_camera_optical' or len(msg.polygon.points)!=4:return
        corners=np.asarray([(p.x,p.y) for p in msg.polygon.points])
        if not np.isfinite(corners).all():return
        with self.lock:
            self.tag=stamp(msg),corners

    def scan(self,msg):
        if msg.header.frame_id!='livox_frame':return
        points=cloud_xyz(msg)
        with self.lock:
            self.scans.append((stamp(msg),points))

    def sensors(self):
        with self.map.lock:
            pose=self.map.pose
            if (self.map.full or pose is None or
                    not all(-.05<=time.time()-t<.65 for t in (self.map.pose_stamp,self.map.cloud_stamp))):
                raise ValueError('Mapa ou odometria FAST-LIO indisponível/desatualizado')
            return np.asarray(pose)

    def measurement(self):
        with self.lock:
            if self.tag is None or not self.scans or not self.history:return None
            t,corners=self.tag
            delay=self.camera['latency_bound_s']
            if not -.05<=time.time()-t or time.time()-t+delay>.5:return None
            ts,points=min(self.scans,key=lambda pair:abs(pair[0]-(t-delay/2)))
            if max(abs(ts-t),abs(ts-t+delay))>.12:return None
            to,pose=min(self.history,key=lambda pair:abs(pair[0]-ts))
            if abs(to-ts)>.12:return None
        center,normal=plano_da_tag(points,corners,self.camera,self.lidar)
        goal,heading,gap,lateral,yaw=objetivo(center,normal,np.asarray(pose))
        return min(ts,t-delay),goal,heading,gap,lateral,yaw

    def stationary(self):
        with self.lock:
            track=[p for t,p in self.history if 0<=time.time()-t<.8]
            if not self.history or time.time()-self.history[0][0]<.75 or len(track)<4:return False
        return all(math.dist(p[:2],track[-1][:2])<.01 and abs(wrap(p[3]-track[-1][3]))<.025 for p in track)

    def run(self,tag_id,config,lidar_node,check_only=False):
        self.check()
        cfg=load(config)
        station=next((s for s in cfg['registry'] if any(t['id']==tag_id for t in s['apriltags'])),None)
        if station is None:raise ValueError(f'ID {tag_id} não cadastrado')
        g=cfg.get('docking') or {}
        radius=float(g.get('protection_radius_m',.60))
        conferir_folga(station['dimensoes_internas'][1],radius)
        load(config,control=True)
        self.camera=cfg['camera']
        self.lidar=np.asarray(g.get('lidar_in_base_m'),float)
        floor=g.get('floor_z_m')
        height=g.get('protected_height_m')
        if (self.lidar.shape!=(3,) or not np.isfinite(self.lidar).all() or
                floor is None or height is None or not math.isfinite(floor) or not 0<height<=5):
            raise ValueError('Medir lidar_in_base_m, floor_z_m e protected_height_m na montagem física')
        params=yaml.safe_load(Path('/test/config.yaml').read_text())['/**']['ros__parameters']['mapping']
        self.map=Map(lidar_origin=params['extrinsic_T'])
        self.node.create_subscription(PolygonStamped,f'/docking/apriltag_{tag_id}/pixels',self.visual,qos_profile_sensor_data)
        lidar_node.create_subscription(PointCloud2,'/mid360/points',self.scan,qos_profile_sensor_data)
        lidar_node.create_subscription(Odometry,'/lio_pi/odometry',self.odom,qos_profile_sensor_data)
        lidar_node.create_subscription(PointCloud2,'/lio_pi/cloud_registered',self.map.add,qos_profile_sensor_data)
        end=time.monotonic()+12
        last_reason='AprilTag não localizado'
        observations=deque(maxlen=3)
        while time.monotonic()<end:
            self.check()
            try:
                pose=self.sensors()
                sample=self.measurement()
                if sample and (not observations or observations[-1][0]!=sample[0]):
                    observations.append(sample)
                if len(observations)==3 and sample and all(math.dist(s[1],sample[1])<.05 and
                        abs(wrap(s[2]-sample[2]))<.06 for s in observations):
                    break
            except ValueError as exc:last_reason=str(exc)
            time.sleep(.05)
        else:raise ValueError('Sem confirmação antes de GUIDED: '+last_reason)
        _,anchor,heading,*_=sample
        inward=np.array([math.cos(heading),math.sin(heading)])
        stage=anchor-inward*(station['dimensoes_internas'][0]+radius)
        along=float((anchor-pose[:2])@inward)
        cross=abs(float((anchor-pose[:2])@np.array([-inward[1],inward[0]])))
        final=(0<=along<=np.linalg.norm(anchor-stage)+.10 and cross<.08 and abs(wrap(heading-pose[3]))<.12)
        def plan(pose,goal,straight):
            return route(self.map.snapshot(),pose,goal,radius,floor,height,straight=straight)
        plan(pose,anchor if final else stage,final)
        if check_only:
            self.check()
            print('Armamento, sensores, AprilTag e rota confirmados. Verificação concluída sem movimento.')
            return
        self.request_guided()
        print('GUIDED confirmado. Aproximação ao AprilTag',tag_id,flush=True)
        end=time.monotonic()+180
        settled=None
        while time.monotonic()<end:
            self.check()
            pose=self.sensors()
            sample=self.measurement()
            if sample and (math.dist(sample[1],anchor)>.12 or abs(wrap(sample[2]-heading))>.15):
                raise ValueError('Plano do MID360 discordante da referência inicial do FAST-LIO')
            if not final:
                path=plan(pose,stage,False)
                v,w,arrived=steer(pose,path,stage)
                if arrived:
                    delta=stage-pose[:2]
                    if np.linalg.norm(delta)>.05:
                        err=wrap(math.atan2(delta[1],delta[0])-pose[3])
                        v=.03 if abs(err)<.15 else 0.
                        w=float(np.clip(err,-.25,.25))
                    else:
                        err=wrap(heading-pose[3])
                        v=0.;w=float(np.clip(err,-.25,.25))
                        if abs(err)<.06 and sample:final=True
            else:
                if sample is None:raise ValueError('AprilTag perdido na entrada')
                ts,goal,_,gap,lateral,yaw=sample
                plan(pose,goal,True)
                if dentro_da_tolerancia(gap,lateral,yaw):
                    v=w=0.
                    if not self.stationary():settled=None
                    elif settled is None:settled=ts
                    elif ts-settled>=.7:
                        self.velocity(0.,0.)
                        print(f'Docking confirmado: MID360 a {gap:.3f} m do plano, lateral {lateral:.3f} m.',flush=True)
                        return
                else:
                    settled=None
                    v,w=ajuste_final(gap,lateral,yaw)
            current=self.sensors()
            if math.dist(current[:2],pose[:2])>.04 or abs(wrap(current[3]-pose[3]))>.06:
                self.velocity(0.,0.)
                continue
            if final and (sample is None or time.time()-sample[0]>.5):
                self.velocity(0.,0.)
                continue
            self.velocity(v,w)
            time.sleep(.08)
        raise ValueError('Tempo de docking excedido')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('id',type=int)
    parser.add_argument('--verificar',action='store_true',help='Somente verificar os pré-requisitos')
    args=parser.parse_args()
    executors=[];threads=[];nodes=[];contexts=[]
    ctl=None
    try:
        for name,domain in [('docking_tag',int(os.environ.get('ROS_DOMAIN_ID',20))),('docking_tag_lidar',21)]:
            ctx=Context()
            rclpy.init(context=ctx,domain_id=domain)
            contexts.append(ctx)
            n=rclpy.create_node(name,context=ctx)
            nodes.append(n)
            if len(nodes)==1:ctl=Controle(n)
            executor=SingleThreadedExecutor(context=ctx)
            executor.add_node(n);executors.append(executor)
            def spin(e=executor):
                try:e.spin()
                except ExternalShutdownException:pass
            thread=threading.Thread(target=spin,daemon=True);thread.start();threads.append(thread)
        deadline=time.monotonic()+5
        while ctl.state is None and time.monotonic()<deadline:time.sleep(.02)
        ctl.run(args.id,'/config/docking_apriltag.yaml',nodes[1],args.verificar)
        return 0
    except (ValueError,RuntimeError,KeyboardInterrupt) as exc:
        print('Docking encerrado:',exc,flush=True)
        return 1
    finally:
        try:
            if ctl:ctl.finish()
        finally:
            for executor in executors:executor.shutdown(timeout_sec=2)
            for thread in threads:thread.join(2)
            for n in nodes:n.destroy_node()
            for ctx in contexts:ctx.try_shutdown()


if __name__=='__main__':raise SystemExit(main())
