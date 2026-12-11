"""Componente de câmera MAVLink no roteador MAVROS da Raspberry."""
from concurrent.futures import ThreadPoolExecutor
import argparse
import json
import math
import os
from pathlib import Path
import threading
import time
from urllib.parse import urljoin
from urllib.request import Request, build_opener, ProxyHandler

# mavros.mavlink selects the ROS frame format at import time.
os.environ['MAVLINK20'] = '1'
import rclpy
import yaml
from mavros.mavlink import convert_to_bytes, convert_to_rosmsg
from mavros_msgs.msg import Mavlink
from pymavlink.dialects.v20 import ardupilotmega as mav
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

START = mav.MAV_CMD_VIDEO_START_CAPTURE
STOP = mav.MAV_CMD_VIDEO_STOP_CAPTURE
INFO = mav.MAVLINK_MSG_ID_CAMERA_INFORMATION
STATUS = mav.MAVLINK_MSG_ID_CAMERA_CAPTURE_STATUS
SETTINGS = mav.MAVLINK_MSG_ID_CAMERA_SETTINGS
LEGACY_REQUESTS = {
    mav.MAV_CMD_REQUEST_CAMERA_INFORMATION: INFO,
    mav.MAV_CMD_REQUEST_CAMERA_CAPTURE_STATUS: STATUS,
    mav.MAV_CMD_REQUEST_CAMERA_SETTINGS: SETTINGS,
}


class Samsung:
    def __init__(self, camera):
        self.base = urljoin(camera['url'], '/mjpeg/')
        self.timeout = camera['read_timeout_s']
        self.http = build_opener(ProxyHandler({}))

    def enabled(self):
        with self.http.open(self.base + 'status', timeout=self.timeout) as reply:
            value = json.loads(reply.read(2048))['enabled']
        if type(value) is not bool:
            raise ValueError('Resposta /mjpeg/status inválida')
        return value

    def switch(self, enable):
        # A repeated command is idempotent, including after a lost MAVLink ACK.
        try:
            if self.enabled() == enable:
                return
        except (OSError, ValueError, KeyError):
            pass
        action = 'on' if enable else 'off'
        with self.http.open(Request(self.base + action, data=b''), timeout=self.timeout):
            pass
        if self.enabled() != enable:
            raise ValueError('Samsung não confirmou /mjpeg/' + action)


class Camera(Node):
    def __init__(self, camera, sysid):
        super().__init__('samsung_captura_mavlink')
        self.phone = Samsung(camera)
        self.sysid = sysid
        self.codec = mav.MAVLink(None, sysid, mav.MAV_COMP_ID_CAMERA)
        self.width, self.height = camera['width'], camera['height']
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='samsung-http')
        self.tx_lock = threading.Lock()
        self.boot = time.monotonic()
        self.started = None
        self.period = 0
        self.next_status = 0
        prefix = f'/uas{sysid}/mavlink_'
        self.out = self.create_publisher(Mavlink, prefix + 'sink', qos_profile_sensor_data)
        self.create_subscription(Mavlink, prefix + 'source', self.receive, qos_profile_sensor_data)
        self.create_timer(1., self.heartbeat)
        self.create_timer(.2, self.periodic_status)
        self.get_logger().info(f'Aguardando VIDEO_START_CAPTURE ou VIDEO_STOP_CAPTURE em {prefix}source')

    def send(self, msg):
        with self.tx_lock:
            msg.pack(self.codec)
            self.codec.seq = (self.codec.seq + 1) % 256
            self.out.publish(convert_to_rosmsg(msg, self.get_clock().now().to_msg()))

    def heartbeat(self):
        self.send(self.codec.heartbeat_encode(mav.MAV_TYPE_CAMERA, mav.MAV_AUTOPILOT_INVALID,
                                             0, 0, mav.MAV_STATE_ACTIVE))

    def report(self, msgid):
        now = time.monotonic()
        ms = int((now - self.boot) * 1000) & 0xffffffff
        if msgid == INFO:
            self.send(self.codec.camera_information_encode(
                ms, b'Samsung'.ljust(32, b'\0'), b'MJPEG'.ljust(32, b'\0'), 1,
                0, 0, 0, self.width, self.height, 0, mav.CAMERA_CAP_FLAGS_CAPTURE_VIDEO, 0, b''))
        elif msgid == SETTINGS:
            self.send(self.codec.camera_settings_encode(ms, mav.CAMERA_MODE_VIDEO))
        elif msgid == STATUS:
            started = self.started
            elapsed = 0 if started is None else int(max(0., now - started) * 1000) & 0xffffffff
            self.send(self.codec.camera_capture_status_encode(ms, 0, int(started is not None),
                                                            0, elapsed, float('nan')))

    def periodic_status(self):
        if self.period and time.monotonic() >= self.next_status:
            self.report(STATUS)
            self.next_status = time.monotonic() + self.period

    def receive(self, frame):
        if (frame.framing_status != Mavlink.FRAMING_OK or
                frame.msgid not in (mav.MAVLINK_MSG_ID_COMMAND_LONG, mav.MAVLINK_MSG_ID_COMMAND_INT)):
            return
        try:
            cmd = self.codec.decode(convert_to_bytes(frame))
        except (ValueError, mav.MAVError):
            return
        if cmd.target_system not in (0, self.sysid) or cmd.target_component not in (0, mav.MAV_COMP_ID_CAMERA):
            return
        # ArduPilot's MAVLinkCamV2 emits 0/0 when the mission executes a video item.
        from_cube = frame.sysid == self.sysid and frame.compid == mav.MAV_COMP_ID_AUTOPILOT1
        if (not cmd.target_system and not from_cube) or (frame.sysid == self.sysid and not from_cube):
            return
        result = mav.MAV_RESULT_ACCEPTED
        report = None
        if cmd.command in (START, STOP):
            # HTTP can take seconds. Keep draining MAVROS telemetry while commands
            # wait for the phone, preserving the order in which START and STOP arrive.
            self.worker.submit(self.capture, cmd, frame.sysid, frame.compid)
            return
        elif cmd.command == mav.MAV_CMD_REQUEST_MESSAGE or cmd.command in LEGACY_REQUESTS:
            report = LEGACY_REQUESTS.get(cmd.command, cmd.param1)
            if report not in (INFO, SETTINGS, STATUS):
                if cmd.target_component != mav.MAV_COMP_ID_CAMERA:
                    return
                result = mav.MAV_RESULT_UNSUPPORTED
                report = None
        else:
            return
        self.send(self.codec.command_ack_encode(cmd.command, result, 0, 0, frame.sysid, frame.compid))
        if report is not None:
            self.report(report)

    def capture(self, cmd, sysid, compid):
        result = mav.MAV_RESULT_ACCEPTED
        if cmd.param1 not in (0, 1):
            result = mav.MAV_RESULT_DENIED
        else:
            enable = cmd.command == START
            try:
                self.phone.switch(enable)
            except (OSError, ValueError, KeyError) as exc:
                self.get_logger().error(f'Comando {cmd.command} falhou no Samsung: {exc}')
                result = mav.MAV_RESULT_FAILED
            else:
                if enable and self.started is None:
                    self.started = time.monotonic()
                if not enable:
                    self.started = None
                rate = cmd.param2 if enable and math.isfinite(cmd.param2) else 0
                self.period = 1 / min(rate, 5.) if rate > 0 else 0
                self.next_status = time.monotonic() + self.period
                self.get_logger().info(f'Comando {cmd.command} de {sysid}.{compid}: MJPEG {"ligado" if enable else "desligado"}')
        self.send(self.codec.command_ack_encode(cmd.command, result, 0, 0, sysid, compid))
        if result == mav.MAV_RESULT_ACCEPTED:
            self.report(STATUS)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default='/config/docking_apriltag.yaml')
    parser.add_argument('--sysid', type=int, default=1, choices=range(1, 256), metavar='1..255')
    args = parser.parse_args()
    camera = yaml.safe_load(Path(args.config).read_text())['camera']
    rclpy.init()
    node = Camera(camera, args.sysid)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.worker.shutdown(wait=True, cancel_futures=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
