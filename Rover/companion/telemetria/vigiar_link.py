"""Supervisiona a serial USB e o HEARTBEAT da APM sem disputar a porta serial."""
import os
from pathlib import Path
import signal
import socket
import stat
import subprocess
from threading import Event
import time

from pymavlink import mavutil


def identidade(porta):
    try:
        info = porta.stat()
    except FileNotFoundError:
        return None
    if stat.S_ISCHR(info.st_mode):
        return info.st_ino, info.st_rdev
    return None


def acompanhar(porta, dispositivo, encerrar):
    # Uma saída exclusiva evita disputar a porta do MAVROS ou do gerenciador.
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as leitura:
        leitura.bind(('127.0.0.1', 0))
        leitura.settimeout(0.5)
        monitor = 'udp:127.0.0.1:%d' % leitura.getsockname()[1]
        parser = mavutil.mavlink.MAVLink(None)
        parser.robust_parsing = True
        processo = subprocess.Popen([
            'mavproxy.py', '--master', str(porta), '--baudrate', '115200',
            '--source-system', '243', '--streamrate', '4', '--daemon',
            '--out', 'udp:127.0.0.1:14555', '--out', 'udp:127.0.0.1:14600',
            '--out', monitor, '--logfile', '/tmp/link.tlog',
        ])
        prazo = time.monotonic() + 30
        conectado = False
        try:
            while not encerrar.is_set():
                if processo.poll() is not None:
                    return f'MAVProxy encerrou (código {processo.returncode})'
                if identidade(porta) != dispositivo:
                    return 'USB removido ou reenumerado'
                if time.monotonic() >= prazo:
                    return 'HEARTBEAT da APM ausente'
                try:
                    dados = leitura.recv(65535)
                except socket.timeout:
                    continue
                for msg in parser.parse_buffer(dados) or ():
                    if (msg.get_type() == 'HEARTBEAT'
                            and msg.get_srcComponent() == mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1
                            and msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID):
                        prazo = time.monotonic() + 10
                        if not conectado:
                            print(f'HEARTBEAT confirmado da APM sysid={msg.get_srcSystem()}')
                            conectado = True
        finally:
            if processo.poll() is None:
                processo.terminate()
                try:
                    processo.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    processo.kill()
                    processo.wait()


def main():
    porta = Path('/host-dev') / Path(os.environ['ARDUPILOT_DEVICE']).relative_to('/dev')
    encerrar = Event()
    for sinal in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sinal, lambda *_: encerrar.set())
    while not encerrar.is_set():
        print(f'Aguardando USB {porta}')
        dispositivo = identidade(porta)
        while dispositivo is None and not encerrar.wait(1):
            dispositivo = identidade(porta)
        if encerrar.is_set():
            break
        print(f'Abrindo {porta.resolve()}')
        motivo = acompanhar(porta, dispositivo, encerrar)
        if motivo:
            print(f'{motivo}. Tentando reconectar.')
            encerrar.wait(2)


if __name__ == '__main__':
    main()
