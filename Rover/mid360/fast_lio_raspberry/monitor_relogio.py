"""Protege a partida do MID360 e do FAST-LIO contra mudanças de hora da Pi."""
import os
import signal
import subprocess
import sys
import time


def clock_offset():
    return time.time() - time.monotonic()


class InputGate:
    """Exige cinco varreduras sucessivas a 10 Hz com IMU contemporânea."""
    def __init__(self):
        self.last = self.last_imu = None
        self.count = 0

    def observe(self, stamp, imu, points, now):
        if (not points or imu is None or not -.1 <= now-stamp < .55
                or not -.1 <= now-imu < .25 or abs(imu-stamp) > .3):
            self.count = 0
        elif (self.count and .05 <= stamp-self.last <= .25
              and imu > self.last_imu):
            self.count += 1
        else:
            self.count = 1
        self.last, self.last_imu = stamp, imu
        return self.count >= 5


def wait_for_sensor():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, PointCloud2

    gate = InputGate()
    imu = None

    def stamp(msg):
        t = msg.header.stamp
        return t.sec + t.nanosec * 1e-9

    def on_imu(msg):
        nonlocal imu
        imu = stamp(msg)

    def on_scan(msg):
        gate.observe(stamp(msg), imu, msg.width * msg.height, time.time())

    rclpy.init(args=[])
    node = rclpy.create_node('partida_fast_lio')
    try:
        node.create_subscription(Imu, '/mid360/imu', on_imu, qos_profile_sensor_data)
        node.create_subscription(PointCloud2, '/mid360/points', on_scan, qos_profile_sensor_data)
        report = 0.
        while rclpy.ok():
            if time.monotonic() >= report:
                print('Aguardando nuvens do MID360 e IMU recentes e sincronizadas.', flush=True)
                report = time.monotonic() + 15
            rclpy.spin_once(node, timeout_sec=.25)
            if gate.count >= 5:
                print('MID360 pronto. Cinco varreduras com IMU confirmadas.', flush=True)
                return True
        return False
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def supervise(command):
    previous = clock_offset()
    process = subprocess.Popen(command)
    def stop(signum, _frame):
        process.send_signal(signum)
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    while True:
        try:
            return process.wait(timeout=.25)
        except subprocess.TimeoutExpired:
            current = clock_offset()
            if abs(current - previous) > 1.:
                print(f'Relógio da Pi saltou {current-previous:+.2f} s. '
                      f'Reiniciando {os.path.basename(command[0])} pelo Docker.', file=sys.stderr, flush=True)
                process.terminate()
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
                return 1
            previous = current


if __name__ == '__main__':
    command = sys.argv[1:]
    if command and command[0] == '--aguardar-mid360':
        if not wait_for_sensor():
            sys.exit(1)
        command = command[1:]
    sys.exit(supervise(command))
