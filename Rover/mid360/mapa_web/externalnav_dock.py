"""Solicita a fonte exclusiva de docking e aguarda confirmação da própria Cube."""
import os
import struct
import time

from mavros.mavlink import convert_to_rosmsg
from pymavlink import mavutil
from mavros_msgs.msg import Mavlink
from mavros_msgs.srv import CommandLong
from rclpy.qos import qos_profile_sensor_data


class DockSource:
    def __init__(self, node):
        self.client = node.create_client(CommandLong, '/mavros/cmd/command')
        self.clock_reference = None
        self.attempt = -float('inf')
        self.switch = 2
        self.future = None
        self.sysid = int(os.getenv('ROVER_SYSID', '1'))
        self.codec = mavutil.mavlink.MAVLink(None, self.sysid, mavutil.mavlink.MAV_COMP_ID_PATHPLANNER)
        self.out = node.create_publisher(Mavlink, f'/uas{self.sysid}/mavlink_sink', qos_profile_sensor_data)
        node.create_subscription(Mavlink, f'/uas{self.sysid}/mavlink_source',
                                 self.report, qos_profile_sensor_data)

    def report(self, msg):
        if (msg.sysid != self.sysid or msg.compid != 1 or msg.msgid != 251
                or msg.framing_status != Mavlink.FRAMING_OK):
            return
        payload = b''.join(word.to_bytes(8, 'little') for word in msg.payload64)
        boot_ms, value, name = struct.unpack('<If10s', payload[:msg.len].ljust(18, b'\0')[:18])
        if name.rstrip(b'\0') == b'LIO_DOCK':
            self.clock_reference = (time.monotonic(), boot_ms) if value == 1. else None

    def publish_fix(self, stamp):
        # stamp belongs to the registered scan, not the timer sending velocities.
        ref = self.clock_reference
        now = time.monotonic()
        age = time.time()-stamp
        if ref is None or now-ref[0] > 1.4 or not 0 <= age < .55:
            return
        sample_ms = (ref[1] + int(1000*(now-ref[0]-age))) & 0xffffffff
        msg = self.codec.named_value_int_encode(sample_ms, b'DOCK_FIX', 1)
        msg.pack(self.codec)
        self.codec.seq = (self.codec.seq + 1) % 256
        self.out.publish(convert_to_rosmsg(msg))

    def ready(self):
        now = time.monotonic()
        if now-self.attempt >= .8 and self.client.service_is_ready():
            if self.future is None or self.future.done() or now-self.attempt >= 2.:
                self.switch = 3-self.switch
                self.attempt = now
                self.future = self.client.call_async(CommandLong.Request(
                    command=218, param1=307., param2=float(self.switch)))
        ref = self.clock_reference
        return ref is not None and now-ref[0] <= 1.4
