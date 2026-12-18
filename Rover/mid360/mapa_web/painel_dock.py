"""Publica somente o estado da proteção de entrada no QGroundControl."""
import json
import os
import re
import time

import ordem_xy as orders
from acesso_p2 import avoidance_enabled, protection_radius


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
    from pymavlink import mavutil
    rclpy.init()
    node = rclpy.create_node('painel_docking')
    sysid = int(os.getenv('ROVER_SYSID', '1'))
    codec = mavutil.mavlink.MAVLink(None, sysid, mavutil.mavlink.MAV_COMP_ID_PATHPLANNER)
    pub = node.create_publisher(Mavlink, f'/uas{sysid}/mavlink_sink', qos_profile_sensor_data)

    def publish():
        try:
            value = guard_value(orders.ROOT, time.time())
        except (OSError, ValueError, TypeError, KeyError, OverflowError) as exc:
            node.get_logger().warning(str(exc), throttle_duration_sec=10.)
            return
        if value is None:
            return
        ms = int(time.monotonic() * 1000) & 0xffffffff
        msg = codec.named_value_int_encode(ms, b'DK_GUARD', value)
        msg.pack(codec)
        codec.seq = (codec.seq + 1) % 256
        pub.publish(convert_to_rosmsg(msg))

    node.create_timer(.5, publish)
    rclpy.spin(node)


if __name__ == '__main__':
    main()
