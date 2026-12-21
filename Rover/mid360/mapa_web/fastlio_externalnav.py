"""Transmite a pose relativa do FAST-LIO à Cube como VISION_POSITION_ESTIMATE."""
from collections import deque
import math
import os
from pathlib import Path
import time

import numpy as np
from scipy.spatial.transform import Rotation

from ordem_xy import atomic
from monitor_docking import RecoveryMonitor


def pose_value(pose):
    point, q = pose.position, pose.orientation
    xyz = np.array([point.x, point.y, point.z])
    quat = np.array([q.x, q.y, q.z, q.w])
    if not np.isfinite(xyz).all() or not .98 <= np.linalg.norm(quat) <= 1.02:
        raise ValueError('Pose ou quaternion inválido')
    return xyz, Rotation.from_quat(quat)


def timestamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class Alignment:
    """Transformação rígida entre o mundo FAST-LIO e o mundo local ENU da Cube."""
    def __init__(self, imu_from_base_flu):
        self.lever = np.asarray(imu_from_base_flu, dtype=float)
        if self.lever.shape != (3,) or not np.isfinite(self.lever).all():
            raise ValueError('Forneça três coordenadas finitas para a montagem')
        self.inverted = Rotation.from_euler('x', math.pi)  # MID360 invertido, X para frente
        self.reset()

    def reset(self):
        self.transform = self.rest = self.previous = None

    def advance(self, stamp, sensor, cube, armed, *, recovery=None):
        point, rotation = sensor
        attitude = rotation * self.inverted
        base = point - attitude.apply(self.lever)
        if self.previous:
            t, p, q = self.previous
            dt = stamp-t
            if dt == 0:
                return
            if recovery and dt > .55:
                self.rest = None
            if (not 0 < dt <= 1.2 or np.linalg.norm(base-p) > .10 + 3.*dt or
                    (attitude*q.inv()).magnitude() > .12 + 2.5*dt):
                self.reset()
        self.previous = stamp, base, attitude
        if self.transform is None:
            if (armed and not recovery) or cube is None:
                self.rest = None
                return
            cube_pos, cube_rot = cube
            if self.rest:
                start, p, q, cp, cq, owner = self.rest
                if (owner != recovery or np.linalg.norm(base-p) > .025 or (attitude*q.inv()).magnitude() > .025
                        or np.linalg.norm(cube_pos-cp) > .18 or (cube_rot*cq.inv()).magnitude() > .04):
                    self.rest = None
            if self.rest is None:
                self.rest = stamp, base, attitude, cube_pos, cube_rot, recovery
                self.count = 1
                return
            self.count += 1
            if stamp-self.rest[0] < (2. if recovery else 1.) or (recovery and self.count < 6):
                return
            self.transform = cube_rot * attitude.inv()
            self.offset = cube_pos - self.transform.apply(base)
        return self.offset + self.transform.apply(base), self.transform * attitude


def mav_pose(enu, orientation, covariance):
    # ROS world ENU/body FLU → MAVLink world NED/body FRD.
    ned_from_enu = Rotation.from_quat([2**-.5, 2**-.5, 0., 0.])
    flu_from_frd = Rotation.from_quat([1., 0., 0., 0.])
    rpy = (ned_from_enu * orientation * flu_from_frd).as_euler('xyz')
    matrix = np.asarray(covariance).reshape(6, 6)
    if not np.isfinite(matrix).all() or np.any(np.diag(matrix) < 0):
        raise ValueError('Covariância inválida')
    # Use conservative isotropic bounds within each block in the new axes.
    variance = np.zeros(21)
    for block, idx, floor in [(matrix[:3,:3], [0,6,11], .10**2),
                              (matrix[3:,3:], [15,18,20], math.radians(5)**2)]:
        variance[idx] = max(floor, np.max(np.abs(block).sum(axis=1)))
    return [enu[1], enu[0], -enu[2], *rpy], variance.tolist()


class Velocity:
    """Derivada da trajetória da base em ENU por regressão em uma janela curta."""
    def __init__(self):
        self.samples = deque()

    def observe(self, stamp, pos):
        if self.samples and not 0 < stamp-self.samples[-1][0] <= .45:
            self.samples.clear()
        self.samples.append((stamp, pos))
        while self.samples and stamp-self.samples[0][0] > .65:
            self.samples.popleft()
        if len(self.samples) < 3 or stamp-self.samples[0][0] < .25:
            return
        times = np.array([t-stamp for t,_ in self.samples])
        times -= times.mean()
        vel = times @ np.array([p for _,p in self.samples]) / (times @ times)
        return (self.samples[0][0]+stamp)*.5, [vel[1], vel[0], -vel[2]]


def main():
    os.environ['MAVLINK20'] = '1'
    from geometry_msgs.msg import PoseStamped
    from mavros.mavlink import convert_to_rosmsg
    from mavros_msgs.msg import Mavlink, State
    from nav_msgs.msg import Odometry
    from pymavlink.dialects.v20 import ardupilotmega as mav
    from rclpy.qos import qos_profile_sensor_data
    from dominio_ros import domain

    sysid = int(os.getenv('ROVER_SYSID', '1'))
    codec = mav.MAVLink(None, sysid, mav.MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY)
    import yaml
    center = np.array([float(x) for x in os.getenv('LIO_LIDAR_FROM_BASE_FLU_M','0.05 0 0').split()])
    if center.shape != (3,):
        raise ValueError('Montagem do MID360 requer X Y Z em metros')
    with open(os.getenv('LIO_CONFIG', '/lio-config.yaml')) as stream:
        config = yaml.safe_load(stream)
    mapping = next(iter(config.values()))['ros__parameters']['mapping']
    imu_to_lidar = np.asarray(mapping['extrinsic_T']) * [1., -1., -1.]
    alignment = Alignment(center - imu_to_lidar)
    monitor = RecoveryMonitor(sysid)
    velocity = Velocity()
    counter_file = Path(os.getenv('LIO_RESET_FILE','/data/externalnav-reset'))
    epoch = int(counter_file.read_text()) if counter_file.exists() else 0
    latest = reference = state = None
    last_processed = None
    active = False
    with domain('externalnav_lidar', int(os.getenv('LIO_DOMAIN_ID','21'))) as lidar, \
            domain('externalnav_cube', int(os.getenv('ROS_DOMAIN_ID','20'))) as cube:
        pub = cube.create_publisher(Mavlink, f'/uas{sysid}/mavlink_sink', qos_profile_sensor_data)
        def odometry(msg):
            nonlocal latest
            if (msg.header.frame_id, msg.child_frame_id) == ('camera_init','body'):
                latest = msg

        def anchor(msg):
            nonlocal reference
            if msg.header.frame_id == 'map':
                reference = msg

        def heartbeat(msg):
            nonlocal state
            state = time.monotonic(), msg

        lidar.create_subscription(Odometry, '/lio_pi/odometry', odometry, qos_profile_sensor_data)
        cube.create_subscription(PoseStamped, '/mavros/local_position/pose', anchor, qos_profile_sensor_data)
        cube.create_subscription(State, '/mavros/state', heartbeat, qos_profile_sensor_data)
        cube.create_subscription(Mavlink, f'/uas{sysid}/mavlink_source', monitor.receive, qos_profile_sensor_data)
        while cube.context.ok():
            time.sleep(.018)
            msg, ref, link = latest, reference, state
            if not link or time.monotonic()-link[0] > 3. or not link[1].connected:
                alignment.reset()
                if active:
                    print('ExternalNav suspensa: Cube desconectada', flush=True)
                active = False
                continue
            # A brief scan delay suppresses transmission without changing the origin.
            # advance() validates any resumed sequence before publishing again.
            if msg is None or not -.10 <= time.time()-timestamp(msg) <= .45:
                continue
            ts = timestamp(msg)
            if ts == last_processed:
                continue
            last_processed = ts
            try:
                anchor_pose = (pose_value(ref.pose) if ref and abs(timestamp(ref)-ts) <= .25 else None)
                recovery = None
                if (alignment.transform is None and link[1].armed and time.monotonic()-link[0] < 2.
                        and -.1 <= time.time()-timestamp(link[1]) < 2.):
                    recovery = monitor.permission(link[1], ts)
                result = alignment.advance(ts, pose_value(msg.pose.pose), anchor_pose, link[1].armed,
                                           recovery=recovery)
                if result is None:
                    if active:
                        print('ExternalNav aguarda desarme ou recuperação DOCK freada e confirmada', flush=True)
                    active = False
                    continue
                pose, cov = mav_pose(*result, msg.pose.covariance)
            except ValueError as exc:
                if active:
                    print(f'ExternalNav suspensa: {exc}', flush=True)
                alignment.reset()
                active = False
                continue
            if not active:
                velocity.samples.clear()
                if recovery:
                    print(f'ExternalNav realinhada em repouso no DOCK {recovery[0]}', flush=True)
                epoch = (epoch + 1) % 256
                atomic(counter_file, str(epoch).encode())
                print(f'ExternalNav alinhada, enviando VISION_POSITION_ESTIMATE (sessão {epoch})', flush=True)
                active = True
            packet = codec.vision_position_estimate_encode(round(ts*1e6), *pose, cov, epoch)
            packets = [packet]
            derived = velocity.observe(ts,result[0])
            if derived:
                center, ned = derived
                packets.append(codec.vision_speed_estimate_encode(round(center*1e6), *ned,
                               [.04,0.,0.,0.,.04,0.,0.,0.,.04], epoch))
            for packet in packets:
                packet.pack(codec)
                codec.seq = (codec.seq+1) % 256
                pub.publish(convert_to_rosmsg(packet, cube.get_clock().now().to_msg()))


if __name__ == '__main__':
    main()
