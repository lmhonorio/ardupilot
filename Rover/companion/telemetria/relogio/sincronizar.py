#!/usr/bin/env python3
"""Ajuste único no boot da Pi usando o SYSTEM_TIME da Cube via MAVROS."""
import argparse
from collections import deque
import json
from pathlib import Path
import subprocess
import sys
import time


SECOND = 1_000_000_000


def reference_ok(utc_ns):
    return 1577836800 * SECOND <= utc_ns < 4102444800 * SECOND


def add_sample(samples, utc, tick):
    # At 4 Hz, keep spaced observations so the three readings cover at least 1 s.
    if not samples or tick - samples[-1][1] >= SECOND // 2:
        samples.append((utc, tick))


def stable(samples):
    if len(samples) != 3:
        return False
    for (utc, tick), (next_utc, next_tick) in zip(samples, list(samples)[1:]):
        elapsed = next_tick - tick
        if not 0 < elapsed <= 5 * SECOND or next_utc <= utc or abs(next_utc - utc - elapsed) > SECOND // 4:
            return False
    return samples[-1][1] - samples[0][1] >= SECOND


def read_cube(check_only):
    import rclpy
    from mavros_msgs.msg import State
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import TimeReference

    samples = deque(maxlen=3)
    last_disarmed = None

    def state(msg):
        nonlocal last_disarmed
        age = time.time_ns() - ns(msg.header.stamp)
        last_disarmed = (time.monotonic() if msg.connected and not msg.armed
                         and -SECOND // 10 <= age <= 2 * SECOND else None)

    def ns(stamp):
        return stamp.sec * SECOND + stamp.nanosec

    def clock(msg):
        age = time.time_ns() - ns(msg.header.stamp)
        utc = ns(msg.time_ref)
        if msg.source != 'fcu' or not reference_ok(utc) or not -SECOND // 10 <= age <= SECOND:
            samples.clear()
            return
        add_sample(samples, utc, time.monotonic_ns() - age)

    rclpy.init()
    node = rclpy.create_node('hora_cube_inicializacao')
    try:
        node.create_subscription(State, '/mavros/state', state, qos_profile_sensor_data)
        node.create_subscription(TimeReference, '/mavros/time_reference', clock, qos_profile_sensor_data)
        deadline = time.monotonic() + 25
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.25)
            ready = last_disarmed is not None and time.monotonic() - last_disarmed < 2
            if (stable(samples) and time.monotonic_ns() - samples[-1][1] < SECOND
                    and (check_only or ready)):
                print(json.dumps(samples[-1]), flush=True)
                return
        raise RuntimeError('Aguardando UTC válida da Cube e, para ajuste, heartbeat desarmado')
    finally:
        node.destroy_node()
        rclpy.shutdown()


def sync_host(check_only):
    # Docker and the host share CLOCK_MONOTONIC on this deployment. Only the
    # host service has CAP_SYS_TIME. The ROS node in the container only reads.
    cmd = ['docker', 'exec', '-i', 'rover-telemetria-mavros-1',
           '/opt/rover/Rover/companion/entrypoint.sh', 'python', '-', '--ler-cube']
    if check_only:
        cmd.append('--verificar')
    with Path(__file__).open('rb') as source:
        packet = subprocess.check_output(cmd, stdin=source, timeout=35)
    utc, tick = json.loads(packet)
    elapsed = time.monotonic_ns() - tick
    if not reference_ok(utc) or not 0 <= elapsed <= 2 * SECOND:
        raise ValueError('Referência expirada ao chegar ao host')
    target = utc + elapsed
    delta = (target - time.time_ns()) / SECOND
    print(f'Diferença Cube menos Raspberry: {delta:+.3f} s', flush=True)
    if check_only:
        return
    if abs(delta) >= .05:
        time.clock_settime_ns(time.CLOCK_REALTIME, utc + time.monotonic_ns() - tick)
    error = (time.time_ns() - (utc + time.monotonic_ns() - tick)) / SECOND
    if abs(error) > .1:
        raise RuntimeError(f'Hora fora da tolerância após ajuste: {error:+.3f} s')
    print(f'Hora UTC da Cube confirmada neste boot. Erro residual: {error:+.3f} s', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ler-cube', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--verificar', action='store_true', help='Somente medir a diferença')
    args = parser.parse_args()
    try:
        (read_cube if args.ler_cube else sync_host)(args.verificar)
    except (RuntimeError, ValueError, OSError, subprocess.SubprocessError) as exc:
        sys.exit(str(exc))
