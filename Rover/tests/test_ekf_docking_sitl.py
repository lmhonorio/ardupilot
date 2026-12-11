"""Ensaio isolado do failsafe. Uso: python3 test_ekf_docking_sitl.py build/sitl/bin/ardurover."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile
import time

os.environ['MAVLINK20'] = '1'
from pymavlink import mavutil


def run(executable):
    sysid = 203
    with tempfile.TemporaryDirectory(prefix='sitl-ekf-dock-') as folder:
        work = Path(folder)
        config = Path(__file__).resolve().parents[1]/'companion/cube/fastlio-source.param'
        (work/'sim.parm').write_text(config.read_text() +
            '\nFS_EKF_ACTION 3\nARMING_CHECK 0\nLOG_DISARMED 1\n')
        # Let the OS assign the GCS port. This connection is used only by our child.
        link = mavutil.mavlink_connection('udpin:127.0.0.1:0', source_system=sysid, source_component=195)
        port = link.port.getsockname()[1]
        args = [str(executable.resolve()), '-I93', '--sysid', str(sysid), '--model','rover',
                '--speedup','1', '--defaults','sim.parm', '--serial0',f'udpclient:127.0.0.1:{port}']
        with (work/'console.log').open('w') as log:
            proc = subprocess.Popen(args,cwd=work,stdout=log,stderr=log)
        mode = status = boot = None
        armed = False
        messages = []
        fresh = True
        speed = .035
        def pump(seconds, until=None):
            nonlocal mode, status, boot, armed
            end = time.monotonic()+seconds
            next_tx = 0
            while time.monotonic() < end:
                if proc.poll() is not None:
                    raise RuntimeError((work/'console.log').read_text()[-1000:])
                now = time.monotonic()
                if now >= next_tx:
                    link.mav.heartbeat_send(18,8,0,0,0)
                    us = round(time.time()*1e6)
                    cov = [0.]*21
                    for i in (0,6,11,15,18,20):
                        cov[i] = .01
                    link.mav.vision_position_estimate_send(us,0.,0.,0.,0.,0.,0.,cov,1)
                    link.mav.vision_speed_estimate_send(us,0.,0.,0.,[.04]*9,1)
                    if mode == 15:
                        link.mav.set_position_target_local_ned_send(0,sysid,1,8,1479,
                            0,0,0,speed,0,0,0,0,0,0,0)
                        if boot is not None:
                            ms = boot if fresh else (boot-2000) & 0xffffffff
                            link.mav.named_value_int_send(ms,b'DOCK_FIX',1)
                    next_tx = now+.08
                msg = link.recv_match(blocking=True,timeout=.025)
                if msg is None or msg.get_srcComponent()!=1:
                    continue
                typ = msg.get_type()
                if hasattr(msg,'time_boot_ms') and typ in ('ATTITUDE','GLOBAL_POSITION_INT','LOCAL_POSITION_NED'):
                    boot = msg.time_boot_ms
                if typ == 'STATUSTEXT':
                    messages.append(msg.text)
                if typ == 'HEARTBEAT':
                    mode, armed, status = msg.custom_mode, bool(msg.base_mode&128), msg.system_status
                if until and until():
                    return
            if until:
                raise AssertionError((mode, armed, status, boot, messages[-14:]))
        def set_param(name,value):
            link.mav.param_set_send(sysid,1,name.encode(),value,mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        def command(cmd,*params):
            link.mav.command_long_send(sysid,1,cmd,0,*(list(params)+[0.]*(7-len(params))))
        def arm_guided():
            link.mav.set_mode_send(sysid,1,15)
            pump(4,lambda:mode==15)
            command(400,1)
            pump(4,lambda:armed)
        try:
            if not link.wait_heartbeat(timeout=10):
                raise TimeoutError('Sem HEARTBEAT do SITL')
            for msgid in (30,33):
                command(511,msgid,100000)
            pump(16)
            command(42007,2)
            pump(2)
            for scenario in ('registro expirado','MANUAL','fonte GPS','velocidade alta','HOLD convencional'):
                fresh = True
                speed = .035
                set_param('FS_EKF_ACTION',1 if scenario=='HOLD convencional' else 3)
                set_param('FS_EKF_THRESH',.8)
                command(42007,1 if scenario=='fonte GPS' else 2)
                pump(2)
                arm_guided()
                if scenario=='velocidade alta':
                    speed=.25
                pump(2)
                messages.clear()
                set_param('FS_EKF_THRESH',.00001)
                if scenario in ('registro expirado','MANUAL'):
                    pump(7,lambda:'Dock: EKF failsafe, following FAST-LIO' in messages and status==5)
                    pump(1.2)
                    assert mode==15 and armed
                    if scenario=='MANUAL':
                        link.mav.set_mode_send(sysid,1,0)
                        pump(4,lambda:mode==0)
                        pump(1.)
                        assert mode==0
                    else:
                        fresh=False
                        pump(3.,lambda:mode==4)
                else:
                    pump(7,lambda:mode==4)
                    assert 'Dock: EKF failsafe, following FAST-LIO' not in messages
                command(400,0)
                pump(4,lambda:not armed)
                print(f'OK: {scenario}',flush=True)
        finally:
            proc.terminate()
            proc.wait(timeout=6)
            link.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('executable',type=Path)
    run(parser.parse_args().executable)
