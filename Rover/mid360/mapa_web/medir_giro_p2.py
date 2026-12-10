"""Ensaio supervisionado da partida do giro em P2, com avanço zero."""
import argparse
from collections import deque
import json
import math
import signal
import time

from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from rclpy.qos import qos_profile_sensor_data

from docking_apriltag.entrar import Controle, stamp
from executar_xy import domain
from servidor import Map
import ordem_xy

# Limite de giro do alinhamento em P2, em rad/s.
from localizacao_xy import P2_TURN_LIMIT
MAX_DEG_S = math.degrees(P2_TURN_LIMIT)
MARGIN = 1.15


def delta(a, b):
    return math.degrees(math.remainder(a-b, 2*math.pi))


class Ensaio:
    def __init__(self, node, lidar):
        self.node = node
        self.ctl = Controle(node)
        self.poses = deque(maxlen=120)
        self.rates = deque(maxlen=120)
        self.origin = None
        self.geom = Map()  # MID360 invertido, mesma convenção de rumo do docking.
        lidar.create_subscription(Odometry, '/lio_pi/odometry', self.odom, qos_profile_sensor_data)
        node.create_subscription(Imu, '/mavros/imu/data', self.imu, qos_profile_sensor_data)

    def odom(self, msg):
        pose = self.geom.lidar_pose(msg)
        if pose is not None:
            self.poses.append((stamp(msg), pose))

    def imu(self, msg):
        rate = math.degrees(msg.angular_velocity.z)
        if math.isfinite(rate) and msg.header.frame_id == 'base_link':
            self.rates.append((stamp(msg), rate))

    def check(self):
        self.ctl.check()
        if self.ctl.state.mode != 'GUIDED' or self.node.count_publishers('/mavros/setpoint_raw/local') != 1:
            raise ValueError('GUIDED ou exclusividade de comando perdida')
        if not self.ctl.pub.get_subscription_count() or ordem_xy.status()['state'] in ordem_xy.ACTIVE:
            raise ValueError('Saída indisponível ou docking ativo')
        now = time.time()
        if not self.poses or not self.rates or not all(-.05 <= now-q[-1][0] < .55 for q in (self.poses,self.rates)):
            raise ValueError('Odometria ou giroscópio desatualizado')
        pose = self.poses[-1][1]
        if self.origin is not None and (math.dist(pose[:2],self.origin[:2]) > .10 or
                                        abs(delta(pose[3],self.origin[3])) > 15.):
            raise ValueError('Limite de deslocamento do ensaio atingido')
        if abs(self.rates[-1][1]) > 18.:
            raise ValueError('Velocidade de giro excedeu o limite do ensaio')

    def settle(self):
        start = time.monotonic()
        while time.monotonic()-start < 5.:
            self.check()
            self.ctl.velocity(0., 0.)
            poses = [(t,p) for t,p in list(self.poses) if t >= time.time()-1.2]
            rates = [(t,r) for t,r in list(self.rates) if t >= time.time()-1.2]
            if time.monotonic()-start >= 1.3 and len(poses)>=3 and len(rates)>=3:
                if (poses[-1][0]-poses[0][0]>=.6 and rates[-1][0]-rates[0][0]>=.6 and
                        max(abs(r) for _,r in rates)<.65 and
                        max(abs(delta(p[3],poses[0][1][3])) for _,p in poses)<.55 and
                        max(math.dist(p[:2],poses[0][1][:2]) for _,p in poses)<.015):
                    return poses[-1][1]
            time.sleep(.05)
        raise ValueError('Rover não estabilizou após zerar a saída')

    def pulse(self, side, speed, purpose, duration):
        start_pose = self.settle()
        print(f'{purpose}: pulso {side*speed:+.2f} °/s', flush=True)
        start = time.time()
        start_mono = time.monotonic()
        while time.monotonic()-start_mono < duration:
            self.check()
            yaw = side*delta(self.poses[-1][1][3],start_pose[3])
            if yaw < -1.5:
                raise ValueError('Giro no sentido oposto')
            if yaw >= 1.4 or side*self.rates[-1][1] >= 4.:
                break
            self.ctl.velocity(0., side*math.radians(speed))
            time.sleep(.05)
        self.ctl.velocity(0., 0.)
        stop = time.time()
        end_pose = self.settle()
        rates = [(t,side*r) for t,r in list(self.rates) if start <= t <= stop+.8]
        if len(rates)<2 or any(not 0<b[0]-a[0]<=.55 for a,b in zip(rates,rates[1:])):
            raise ValueError('Giroscópio sem cobertura do pulso')
        area = sum((b[0]-a[0])*(a[1]+b[1])*.5 for a,b in zip(rates,rates[1:]))
        angle = side*delta(end_pose[3],start_pose[3])
        ok = angle>=.8 and area>=.65 and max(r for _,r in rates)>=1.
        print(json.dumps(dict(sentido='esquerda' if side==1 else 'direita', etapa=purpose,
                             comando_deg_s=round(speed,3), duracao_s=round(stop-start,2),
                             giro_lidar_deg=round(angle,3), giro_imu_deg=round(area,3),
                             pico_imu_deg_s=round(max(r for _,r in rates),3), respondeu=ok)), flush=True)
        return ok

    def run(self, sides, speeds, duration):
        deadline=time.monotonic()+7.
        while time.monotonic()<deadline and not (self.rates and self.poses and self.ctl.state):
            time.sleep(.05)
        self.check()
        self.ctl.request_guided(expected_mode='GUIDED')
        try:
            self.origin=self.settle()
            results={}
            for speed in speeds:
                for side in sides:
                    if side in results or not self.pulse(side,speed,'busca',duration):
                        continue
                    if not self.pulse(side,speed,'repeticao',duration):
                        continue
                    candidate=speed*MARGIN
                    verified=(candidate<=MAX_DEG_S and self.pulse(side,candidate,'margem',duration)
                              and self.pulse(side,candidate,'repetir_margem',duration))
                    results[side]=(speed,candidate if verified else None)
                if len(results)==len(sides):
                    break
            print(json.dumps(dict(resultado=results, teto_deg_s=MAX_DEG_S,
                                  margem_percentual=round(100*(MARGIN-1)))),flush=True)
        finally:
            self.ctl.finish(require_hold=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--executar', required=True,action='store_true',
                        help='Aplicar pulsos físicos com operador presente e área livre')
    parser.add_argument('--refinar', choices=['esquerda', 'direita'],
                        help='Testar um sentido a partir de 9 graus/s, até 4 s por pulso')
    args = parser.parse_args()
    def cancel(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,cancel)
    signal.signal(signal.SIGHUP,cancel)
    with domain('ensaio_giro_p2',20) as node, domain('ensaio_giro_p2_lidar',21) as lidar:
        if args.refinar:
            side = 1 if args.refinar == 'esquerda' else -1
            Ensaio(node,lidar).run((side,), (9.,11.,MAX_DEG_S), 4.)
        else:
            Ensaio(node,lidar).run((1,-1), (3.,6.,9.,11.,MAX_DEG_S), 2.5)


if __name__=='__main__':
    main()
