"""Executado via SSH dentro do container MAVROS. Lê telemetria para a interface."""
import json
import os
import select
import time
import rclpy
from mavros_msgs.msg import State
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64
from rclpy.qos import qos_profile_sensor_data

rclpy.init()
node = rclpy.create_node('mapa_web_guided')
last_state = 0.
armed = False
mode = ''
fix = None
heading = None


def position(msg):
    global fix
    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1.e-9
    fix = (stamp, msg.status.status, msg.latitude, msg.longitude, time.monotonic())


def compass(msg):
    global heading
    heading = (time.monotonic(), msg.data)


def geo():
    now = time.time()
    if not mode or time.monotonic() - last_state > 2:
        return dict(reason='Aguardando conexão com a Cube')
    if (not fix or not -.2 <= now - fix[0] <= 2 or fix[1] < 0 or
            not -85 < fix[2] < 85 or not -180 <= fix[3] <= 180):
        return dict(reason='Aguardando posição global com fix GPS na Cube')
    if not heading or abs(heading[0] - fix[4]) > .35 or not 0 <= heading[1] < 360:
        return dict(reason='Aguardando rumo geográfico válido da Cube')
    return dict(reason='', stamp=fix[0], lat=fix[2], lon=fix[3], heading=heading[1])


def state(msg):
    global last_state, armed, mode
    last_state = time.monotonic()
    mode = msg.mode if msg.connected else ''
    armed = msg.armed

node.create_subscription(State,'/mavros/state',state,qos_profile_sensor_data)

node.create_subscription(NavSatFix, '/mavros/global_position/global', position, qos_profile_sensor_data)
node.create_subscription(Float64, '/mavros/global_position/compass_hdg', compass, qos_profile_sensor_data)

buffer = b''
previous = None
last_geo = 0.
try:
    while rclpy.ok():
        rclpy.spin_once(node,timeout_sec=.035)
        if not mode or time.monotonic()-last_state >= 2:
            reason = 'Sem estado recente da Cube'
        elif mode != 'GUIDED':
            reason = f'Cube em {mode}; selecione GUIDED para o destino direto'
        elif not armed:
            reason = 'Cube desarmada'
        elif not node.count_subscribers('/mavros/setpoint_raw/local'):
            reason = 'MAVROS sem assinante de comandos locais'
        else:
            reason = ''
        ready = not reason
        if time.monotonic() - last_geo >= .45:
            print('GEO', json.dumps(dict(geo(), mode=mode)), flush=True)
            last_geo = time.monotonic()
        if previous != reason:
            print('GUIDED', reason, flush=True)
            previous = reason
        if select.select([0],[],[],0)[0]:
            chunk=os.read(0,4096)
            if not chunk:break
            buffer+=chunk
            lines=buffer.split(b'\n');buffer=lines.pop()
            if len(buffer)>4096:break
            if lines:
                for line in lines:
                    packet=json.loads(line)
                    if len(packet)==2 and packet[0]=='ping':
                        print('CLOCK',packet[1],time.time(),flush=True)
finally:
    node.destroy_node()
    if rclpy.ok():rclpy.shutdown()
