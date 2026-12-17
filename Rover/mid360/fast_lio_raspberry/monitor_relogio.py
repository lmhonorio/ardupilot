"""Encerra a sessão FAST-LIO se os timestamps derem um salto no relógio da Pi."""
import signal
import subprocess
import sys
import time


def clock_offset():
    return time.time() - time.monotonic()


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
                      'Reiniciando a sessão FAST-LIO pelo Docker.', file=sys.stderr, flush=True)
                process.terminate()
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
                return 1
            previous = current


if __name__ == '__main__':
    sys.exit(supervise(sys.argv[1:]))
