"""Executado via SSH dentro do container MAVROS. Lê telemetria para a interface."""
import json
import math
import os
import select
import time
import rclpy
from geometry_msgs.msg import TwistStamped
from mavros_msgs.msg import PositionTarget, State
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Bool, Float64
from rclpy.qos import qos_profile_sensor_data

rclpy.init()
node = rclpy.create_node('mapa_web_guided')
last_state = 0.
armed = False
mode = ''
fix = None
heading = None
last_body = 0.
mapping = False
filter_selection = node.create_publisher(Bool, '/mapscan/motion_filter_enabled', 1)


def motion(msg, velocity, rate, source):
    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
    if (-.1 <= time.time()-stamp < .55 and
            all(math.isfinite(value) for value in (velocity, rate))):
        print('MOTION', json.dumps([stamp, velocity, rate, source]), flush=True)


def command(msg):
    if (mapping and mode == 'GUIDED' and armed and time.monotonic()-last_state < 2
            and msg.coordinate_frame == PositionTarget.FRAME_BODY_NED
            and msg.type_mask == (1|2|4|64|128|256|1024)
            and msg.velocity.y == 0. and msg.velocity.z == 0.):
        motion(msg, msg.velocity.x, msg.yaw_rate, 'comando GUIDED')


def body(msg):
    global last_body
    now = time.monotonic()
    if (mapping and mode and armed and mode not in ('HOLD', 'GUIDED') and now-last_state < 2
            and now-last_body >= .08 and msg.header.frame_id == 'base_link'):
        last_body = now
        motion(msg, msg.twist.linear.x, msg.twist.angular.z, 'velocidade medida pela Cube')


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
node.create_subscription(TwistStamped, '/mavros/local_position/velocity_body', body, qos_profile_sensor_data)

node.create_subscription(NavSatFix, '/mavros/global_position/global', position, qos_profile_sensor_data)
node.create_subscription(Float64, '/mavros/global_position/compass_hdg', compass, qos_profile_sensor_data)

buffer = b''
previous = None
last_geo = 0.
last_rest = 0.
tap = None
plugin_online = False
try:
    while rclpy.ok():
        rclpy.spin_once(node,timeout_sec=.035)
        if time.monotonic()-last_geo >= .45:
            topic = '/mavros/setpoint_raw/local'
            plugin_online = any(ep.node_namespace == '/mavros' and ep.node_name == 'setpoint_raw'
                                for ep in node.get_subscriptions_info_by_topic(topic))
            if mapping and plugin_online and tap is None and armed and mode == 'GUIDED':
                tap = node.create_subscription(PositionTarget, topic, command, qos_profile_sensor_data)
            elif tap is not None and (not mapping or not plugin_online or not armed or mode != 'GUIDED'):
                node.destroy_subscription(tap)
                tap = None
        if (mapping and mode and (not armed or mode == 'HOLD') and time.monotonic()-last_state < 2
                and time.monotonic()-last_rest >= .15):
            print('MOTION', json.dumps([time.time(), 0., 0., 'repouso indicado pela Cube']), flush=True)
            last_rest = time.monotonic()
        if not mode or time.monotonic()-last_state >= 2:
            reason = 'Sem estado recente da Cube'
        elif mode != 'GUIDED':
            reason = f'Cube em {mode}; selecione GUIDED para o destino direto'
        elif not armed:
            reason = 'Cube desarmada'
        elif not plugin_online:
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
                    if len(packet) in (2,3) and packet[0]=='ping':
                        mapping = len(packet) == 3 and packet[2] is True
                        filter_selection.publish(Bool(data=mapping))
                        print('CLOCK',packet[1],time.time(),flush=True)
finally:
    node.destroy_node()
    if rclpy.ok():rclpy.shutdown()
