"""Telemetria de proteção e odometria para o QGroundControl, sem atuar no rover."""
from collections import deque
import json
import os
import re
import time

import ordem_xy as orders
from acesso_p2 import avoidance_enabled, protection_radius


class LioPanel:
    """Rate of distinct FAST-LIO poses and age at the Pi, independent of Wi-Fi delay."""
    def __init__(self):
        self.history = deque(maxlen=128)
        self.latest = None

    def observe(self, msg):
        if (msg.header.frame_id, msg.child_frame_id) != ('camera_init', 'body'):
            return
        ts = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now = time.monotonic()
        if self.latest:
            previous, received, _ = self.latest
            if ts == previous:
                return
            if ts < previous or now-received > 1.5:
                self.history.clear()
        self.history.append(now)
        while now-self.history[0] > 3.:
            self.history.popleft()
        span = now-self.history[0]
        tenths = round(10*(len(self.history)-1)/span) if span >= 1. else 0
        self.latest = ts, now, tenths

    def value(self):
        sample = self.latest
        if not sample or time.monotonic()-sample[1] > 1.5:
            return -1
        ts, _, tenths = sample
        age_ms = round((time.time()-ts)*1000)
        if not -100 <= age_ms <= 65535:
            return -2
        return (tenths << 16) | max(0, age_ms)


def guard_value(root, now):
    with (root / 'status.json').open('rb') as stream:
        current = json.load(stream)
        stamp = os.fstat(stream.fileno()).st_mtime
    enabled, exclusion, past_p1 = avoidance_enabled(), 0., False
    if current.get('kind') == 'docking' and current['state'] == 'executando':
        if not -.5 <= now - stamp <= 2.:
            return None
        job = current['id']
        if not re.fullmatch('[a-f0-9]{32}', job):
            return None
        # Only read the header. Never load the point cloud or use a prior entry.
        with (root / (job + '.xy')).open('rb') as stream:
            meta = json.loads(stream.readline(orders.MAX_HEADER + 1))
        if meta['id'] != job:
            return None
        exclusion = meta['exclusion']
        enabled = current.get('obstacle_avoidance', enabled)
        past_p1 = not enabled and current.get('proximity_stop_enabled') is False
    cm = round(100 * protection_radius(exclusion, docking=True))
    if not 0 < cm <= 65535:
        return None
    # DK_GUARD: radius in cm, bit 16 routing, bit 17 frontal stop suspended.
    return cm | (int(enabled) << 16) | (int(past_p1) << 17)


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from mavros.mavlink import convert_to_rosmsg
    from mavros_msgs.msg import Mavlink
    from nav_msgs.msg import Odometry
    from dominio_ros import domain
    from pymavlink import mavutil
    rclpy.init()
    node = rclpy.create_node('painel_docking')
    sysid = int(os.getenv('ROVER_SYSID', '1'))
    codec = mavutil.mavlink.MAVLink(None, sysid, mavutil.mavlink.MAV_COMP_ID_PATHPLANNER)
    pub = node.create_publisher(Mavlink, f'/uas{sysid}/mavlink_sink', qos_profile_sensor_data)

    panel = LioPanel()

    def send(name, value):
        ms = int(time.monotonic() * 1000) & 0xffffffff
        msg = codec.named_value_int_encode(ms, name, value)
        msg.pack(codec)
        codec.seq = (codec.seq + 1) % 256
        pub.publish(convert_to_rosmsg(msg))

    def publish():
        send(b'LIO_DIAG', panel.value())
        try:
            value = guard_value(orders.ROOT, time.time())
        except (OSError, ValueError, TypeError, KeyError, OverflowError) as exc:
            node.get_logger().warning(str(exc), throttle_duration_sec=10.)
            return
        if value is not None:
            send(b'DK_GUARD', value)

    node.create_timer(.5, publish)
    with domain('painel_odom_lio', int(os.getenv('LIO_DOMAIN_ID', '21'))) as lidar:
        lidar.create_subscription(Odometry, '/lio_pi/odometry', panel.observe, qos_profile_sensor_data)
        rclpy.spin(node)


if __name__ == '__main__':
    main()
