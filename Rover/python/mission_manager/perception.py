"""LiDAR with calibrated AprilTag/MJPEG observations or legacy ROS/QR input."""
import math
from pathlib import Path
import sys
import threading
import time
import numpy as np
from common import ros2_runtime as ros
from common.ros_cloud import cloud_xyz
from common.docking_camera import DockingCamera
from common.qr_detector import QRDetector
from docking.relative_pose import solve
from docking.qr_refinement import QRRefiner
from mission_manager.geometry import fuse
# Retain compatibility with the existing standalone LiDAR scripts.
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'docking_lidar'))
from sensores import Sensores
from geometria import pontos_3d

class Perception:
    def __init__(self, link, namespace, cloud, odom, no_qr=False, raw_cloud=None, geometry_process=False, vision_config=None):
        self.link=link
        self.tag_config=None
        if vision_config:
            from docking_apriltag.config import load
            self.tag_config=load(vision_config,control=True)
            if ros.get_param('/use_sim_time',False):
                raise ValueError('Camera MJPEG fisica exige use_sim_time=false; nao misture relogios')
        self.sensor=Sensores(cloud,odom,wall_timeout=3.)
        self.raw_sensor=Sensores(raw_cloud or namespace+'/livox/lidar',odom,wall_timeout=3.)
        self.station=None;self.lock=threading.Lock();self.done=threading.Event()
        self.lidar=None;self.qr=None;self.points=None
        self.error='Aguardando geometria';self.wall=0.;self.threads=[]
        self.diagnostic={};self.last_dump=0.;self.last_timing=0.
        self.camera=None;self.joints=None;self.debug_image=None
        self.executor=None
        if geometry_process:
            import multiprocessing
            from concurrent.futures import ProcessPoolExecutor
            # Spawn, never fork an existing ROS executor/DDS participant.
            self.executor=ProcessPoolExecutor(max_workers=1,mp_context=multiprocessing.get_context('spawn'))
        if self.tag_config:
            from docking_apriltag.detector import Detector
            self.detector=Detector(self.tag_config)
            from docking_apriltag.debug_image import DebugImage
            self.debug_image=DebugImage(ros.node(),self.tag_config)
            self.detector.debug_callback=self.debug_image.submit
            self.visual_requested_until=0.
        elif not no_qr:
            import cv2
            cv2.setNumThreads(1)
            from std_msgs.msg import Float64
            self.camera=DockingCamera(namespace)
            self.joints=ros.JointFeedback(namespace+'/joint_states')
            self.pan=ros.Publisher(namespace+'/camera/pan_cmd',Float64,queue_size=1)
            self.tilt=ros.Publisher(namespace+'/camera/tilt_cmd',Float64,queue_size=1)
            self.detector=QRDetector()
        visual=self._visual_apriltag if self.tag_config else self._visual
        for method in ([self._lidar,visual] if self.camera or self.tag_config else [self._lidar]):
            t=threading.Thread(target=method,daemon=True);t.start();self.threads.append(t)

    def select(self, station):
        with self.lock:
            if self.station and station['nome']==self.station['nome']:return
            self.station=station;self.lidar=self.qr=None;self.wall=0.

    def _lidar(self):
        last_stamp=None
        while not self.done.wait(.08):
            with self.lock:station=self.station
            if station is None:continue
            try:
                msg=self.raw_sensor.fresh_cloud()
                stamp=ros.seconds(msg.header.stamp)
                if stamp==last_stamp:continue
                last_stamp=stamp
                began=time.monotonic()
                input_age=ros.age(msg.header.stamp) if hasattr(self.link,'owner') else None
                fit_args={'max_points':1200}
                if getattr(self,'executor',None) is not None:fit_args['executor']=self.executor
                # Prefer the current scan: no SLAM accumulation latency. The
                # registered local window is a quality-gated fallback when a
                # single scan lacks enough independent container surfaces.
                try:
                    result=self.raw_sensor.pose(self.link,station,msg,**fit_args)
                    result['cloud_source']=self.raw_sensor.topic
                    points=result.pop('_sweep_points',None)
                except ValueError:
                    local=self.sensor.fresh_cloud()
                    result=self.sensor.pose(self.link,station,local,**fit_args)
                    result['cloud_source']=self.sensor.topic
                    # A fallback fit never replaces the CURRENT protective scan.
                    result.pop('_sweep_points',None);points=None
                fitted=time.monotonic()
                if points is None:points=pontos_3d(cloud_xyz(msg),corrected=True)
                ended=time.monotonic()
                if hasattr(self.link,'owner') and ended-self.last_timing>=5.:
                    self.last_timing=ended
                    self.link.owner.event(kind='lidar_timing',input_age_s=input_age,
                        fit_wall_s=fitted-began,sweep_wall_s=ended-fitted,
                        output_age_s=ros.seconds(ros.now())-result['stamp'])
                with self.lock:
                    if station is self.station:
                        if self.lidar is not None and result['stamp']<=self.lidar['stamp']:
                            raise ValueError('Ajuste LiDAR fora de ordem; aguardando uma observacao nova')
                        self.lidar=result;self.points=points;self.wall=time.monotonic();self.error=''
            except Exception as exc:
                with self.lock:self.error=str(exc)
                if time.monotonic()-self.last_dump>15:
                    self.last_dump=time.monotonic()
                    try:
                        msg=self.sensor.fresh_cloud();xyz=cloud_xyz(msg)
                        pos=self.link.latest['GLOBAL_POSITION_INT']
                        diagnostic=dict(reason=str(exc),stamp=ros.seconds(msg.header.stamp),points=len(xyz),
                                        gps=[pos.lat/1e7,pos.lon/1e7,pos.hdg/100],station=station['nome'])
                        with self.lock:self.diagnostic=diagnostic
                        if hasattr(self.link,'owner'):
                            np.savez_compressed(self.link.owner.root/'failed_cloud.npz',xyz=xyz,
                                gps=diagnostic['gps'],stamp=diagnostic['stamp'])
                            self.link.owner.event(kind='lidar_diagnostic',**diagnostic)
                    except Exception:pass

    def _visual(self):
        code=None;refiner=None;last_stamp=None
        while not self.done.wait(.08):
            with self.lock:station=self.station;lp=self.lidar
            if station is None:continue
            try:
                if code!=station['qr']:code=station['qr'];refiner=QRRefiner(code)
                if lp is not None:
                    self.pan.publish(max(-1.2,min(1.2,math.atan2(-lp['right'],max(.1,lp['forward']+.5)))))
                    self.tilt.publish(max(-.55,min(-.1,-math.atan2(.22,max(.2,lp['forward']+.43)))))
                else:self.pan.publish(0.);self.tilt.publish(-.3)
                frame,info,stamp=self.camera.snapshot()
                image_time=ros.seconds(stamp)
                if image_time==last_stamp:continue
                last_stamp=image_time
                pan=self.joints.position('pt_support_s23_pan_joint',stamp)
                tilt=self.joints.position('pt_support_s23_tilt_joint',stamp)
                if abs(pan)>1.35 or not -.65<=tilt<=.05:raise ValueError('Camera fora de calibracao')
                text,corners,_=self.detector.detectAndDecode(frame)
                if text!=code or corners is None:raise ValueError('QR opcional nao identificado')
                corners,_=refiner.refine(frame,corners)
                qr=solve(corners,info.k,info.d,tilt_rad=tilt,pan_rad=pan,
                         wall_offset=station['distancia_alvo_parede_m'],
                         heading_prior=lp['normal_yaw'] if lp else None)
                hud=self.link.latest.get('VFR_HUD');att=self.link.latest.get('ATTITUDE');now=time.monotonic()
                qr.update(stamp=ros.seconds(stamp),identity_ok=True,
                    stationary=bool(hud and att and now-self.link.last_seen.get('ATTITUDE',0)<.5
                                    and now-self.link.last_seen.get('VFR_HUD',0)<.5
                                    and hud.groundspeed<.035 and abs(att.yawspeed)<.025))
                if ros.age(stamp)>.5:raise ValueError('QR expirou')
                with self.lock:
                    if station is self.station:self.qr=qr
            except Exception:
                with self.lock:self.qr=None

    def _visual_apriltag(self):
        from docking_apriltag.camera import MjpegCamera
        last_sequence=None;still_since=None
        while not self.done.wait(.08):
            now=time.monotonic()
            hud=self.link.latest.get('VFR_HUD');att=self.link.latest.get('ATTITUDE')
            stationary=bool(hud and att and now-self.link.last_seen.get('ATTITUDE',0)<.5
                and now-self.link.last_seen.get('VFR_HUD',0)<.5
                and abs(hud.groundspeed)<.035 and abs(att.yawspeed)<.025)
            still_since=(still_since if still_since is not None else now) if stationary else None
            with self.lock:
                station=self.station
                lp=self.lidar
                wanted=now < self.visual_requested_until
            if not wanted and not self.debug_image.pub.get_subscription_count():
                if self.camera is not None:
                    self.camera.close()
                    self.camera=None
                    last_sequence=None
                    with self.lock:self.qr=None
                continue
            try:
                if self.camera is None:
                    self.camera=MjpegCamera(self.tag_config['camera'])
                if station is None:
                    frame,_,_=self.camera.snapshot()
                    self.debug_image.submit(frame,self.detector.detect(frame))
                    continue
                frame,received,sequence=self.camera.snapshot()
                if sequence==last_sequence:continue
                last_sequence=sequence
                pose=self.detector.observe(frame,station,lp)
                age=time.monotonic()-received
                if age>self.tag_config['camera']['max_frame_age_s']:
                    raise ValueError('AprilTag expirou durante processamento')
                # HTTP MJPEG has no verified exposure timestamp. Metric blending
                # is allowed only after the entire latency window was stationary.
                trusted=bool(still_since is not None and
                    received-still_since>=self.tag_config['camera']['latency_bound_s']+.3)
                pose.update(stamp=ros.seconds(ros.now())-age,stationary=trusted,
                    received_wall=received,timestamp_source='http_receive',
                    station_name=station['nome'])
                with self.lock:
                    if station is self.station:
                        self.qr=pose
                        self.diagnostic['visual']={'source':'apriltag','ids':pose['tag_ids'],
                            'stationary_fusion':trusted,'error':''}
            except Exception as exc:
                with self.lock:
                    self.qr=None
                    self.diagnostic['visual']={'source':'apriltag','error':str(exc)}

    def snapshot(self):
        with self.lock:
            if self.tag_config:self.visual_requested_until=time.monotonic()+2.
            lp,qr,wall,reason,points=self.lidar,self.qr,self.wall,self.error,self.points
        if lp is None or reason or time.monotonic()-wall>3.:raise ValueError('LiDAR: '+reason)
        if self.tag_config:
            if qr is None or time.monotonic()-qr.get('received_wall',0)>self.tag_config['camera']['max_frame_age_s']:
                raise ValueError('AprilTag cadastrado ausente/desatualizado; aguarde identificacao da estacao')
        return fuse(lp,qr,ros.seconds(ros.now())), points

    def sweep(self):
        msg=self.raw_sensor.fresh_cloud()
        if not -.05<=ros.age(msg.header.stamp)<=.6:
            raise ValueError('Varredura de protecao desatualizada')
        points=pontos_3d(cloud_xyz(msg),corrected=True)
        if len(points)<35:raise ValueError('Varredura de protecao vazia/insuficiente')
        return points

    def close(self):
        self.done.set()
        for t in self.threads:t.join(timeout=3)
        self.sensor.close()
        self.raw_sensor.close()
        if self.executor:self.executor.shutdown(wait=False,cancel_futures=True)
        if self.debug_image:self.debug_image.close()
        if self.camera:self.camera.close()
        if self.joints:self.joints.close()
