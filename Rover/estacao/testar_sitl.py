"""Ensaio do protocolo de estação em SITL descartável. Sem porta física ou destino configurável."""
from pathlib import Path
import subprocess
import tempfile
import time
import sys
import json
import os
import signal
from contextlib import contextmanager

# Keep the ROS converter and the packet encoder on the same dialect, even
# before the first SITL heartbeat triggers pymavlink's auto-negotiation.
os.environ['MAVLINK20'] = '1'
from pymavlink import mavutil

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'Rover/mid360/mapa_web'))
from estacao import encode_velocity

SYS = 181
M = mavutil.mavlink


@contextmanager
def mavros_for_test(directory):
    if '--mavros' not in sys.argv:
        yield None
        return
    os.environ.update(ROS_DOMAIN_ID='73', ROS_LOCALHOST_ONLY='1', ROVER_SYSID=str(SYS),
                      ROS_LOG_DIR=str(directory/'roslog'))
    import rclpy
    from estacao import StationLink
    rclpy.init(args=[])
    node = rclpy.create_node('teste_estacao_sitl')
    station = StationLink(node)
    launch = subprocess.Popen(['ros2','launch','mavros','apm.launch','namespace:=/',
                               'tgt_system:='+str(SYS),'fcu_url:=tcp://127.0.0.1:19633'],
                              start_new_session=True, stdout=subprocess.DEVNULL)
    acknowledged = set()
    def reply(msg, action, value=0):
        deadline = time.monotonic()+1
        expected = (msg.time_boot_ms, msg.name, msg.value)
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
            if station.request() == expected:
                station.send(msg.time_boot_ms, action, value)
                acknowledged.add(expected)
                return
            if expected in acknowledged and station.request() is not None:
                # The separate GCS stream can repeat an item after the FCU
                # already advanced on the companion link. Never replay it.
                return
        raise TimeoutError(('MAVROS',msg.name,station.request()))
    try:
        yield reply
    finally:
        if launch.poll() is None:
            os.killpg(launch.pid, signal.SIGINT)
            try:
                launch.wait(8)
            except subprocess.TimeoutExpired:
                os.killpg(launch.pid, signal.SIGKILL)
                launch.wait()
        node.destroy_node()
        rclpy.shutdown()


def run(m, ros_response):
    def receive(types, predicate=lambda msg: True, timeout=8):
        until = time.monotonic()+timeout
        while time.monotonic() < until:
            m.mav.heartbeat_send(6, 8, 0, 0, 4)
            msg = m.recv_match(type=types+['STATUSTEXT'], blocking=True, timeout=.35)
            if msg and msg.get_type() == 'STATUSTEXT':
                print(msg.text, flush=True)
            elif msg and msg.get_srcSystem() == SYS and msg.get_srcComponent()==1 and predicate(msg):
                return msg
        raise TimeoutError(types)

    def param(name, value):
        m.mav.param_set_send(SYS, 1, name.encode(), value, M.MAV_PARAM_TYPE_REAL32)
        receive(['PARAM_VALUE'], lambda p: p.param_id == name and abs(p.param_value-value) < .001)

    def mode(number):
        if number in (8, 17, 18):
            m.mav.command_long_send(SYS, 1, M.MAV_CMD_DO_SET_MODE, 0,
                                    M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, number, 0, 0, 0, 0, 0)
            ack = receive(['COMMAND_ACK'], lambda a: a.command == M.MAV_CMD_DO_SET_MODE)
            assert ack.result == M.MAV_RESULT_ACCEPTED, ack
        else:
            m.mav.set_mode_send(SYS, M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, number)
        receive(['HEARTBEAT'], lambda h: h.custom_mode == number)

    def response(token, name, value=0, *, comp=195):
        m.mav.srcSystem, m.mav.srcComponent = SYS, comp
        m.mav.named_value_int_send(token, name.encode(), value)
        m.mav.srcSystem, m.mav.srcComponent = 244, 190

    def request(name=None):
        return receive(['NAMED_VALUE_INT'], lambda p: p.name==name if name else p.name.startswith('ST_'))

    def upload(items, error=0):
        m.mav.mission_count_send(SYS, 1, len(items)+1)
        while True:
            x = receive(['MISSION_REQUEST','MISSION_REQUEST_INT','MISSION_ACK'])
            if x.get_type() == 'MISSION_ACK':
                assert x.type == error, x
                if error:
                    return
                break
            if x.seq:
                row = items[x.seq-1]
                m.mav.mission_item_int_send(SYS, 1, x.seq, row['frame'], row['command'], 0, 1,
                                            *row['params'][:4], 0, 0, 0)
            else:
                m.mav.mission_item_int_send(SYS, 1, 0, 0, 16, 0, 1, 0, 0, 0, 0, -353632620, 1491652370, 0)
        for i, row in enumerate(items, 1):
            m.mav.mission_request_int_send(SYS, 1, i)
            p = receive(['MISSION_ITEM_INT'], lambda x: x.seq==i)
            assert p.command == row['command'] and p.param1 == row['params'][0] and p.param4 == row['params'][3], p
            assert abs(p.param3-row['params'][2]) < .001, p

    receive(['HEARTBEAT'],timeout=18)
    mode(4)
    for number in (17,18):
        m.mav.command_long_send(SYS, 1, M.MAV_CMD_DO_SET_MODE, 0,
                                M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, number, 0, 0, 0, 0, 0)
        ack = receive(['COMMAND_ACK'], lambda a: a.command == M.MAV_CMD_DO_SET_MODE)
        assert ack.result != M.MAV_RESULT_ACCEPTED, ack
    print('OK UNDOCK e CHARGE indisponíveis no perfil desativado.')
    param('ST_ENABLE', 1)
    param('ST_CHG_SEC', 2)
    param('MIS_RESTART', 1)
    param('FS_GCS_ENABLE', 0)
    for _ in range(10):
        receive(['HEARTBEAT'])
    m.mav.command_long_send(SYS,1,400,0,1,0,0,0,0,0,0)
    receive(['HEARTBEAT'],lambda h:h.base_mode & 128)
    mode(8)
    r = request('ST_DOCK')
    response(r.time_boot_ms, 'ST_FAIL', comp=191)
    response(r.time_boot_ms+1, 'ST_FAIL')
    assert request('ST_DOCK').time_boot_ms==r.time_boot_ms
    response(r.time_boot_ms, 'ST_STOP', encode_velocity(1))
    assert request('ST_HELD').time_boot_ms == r.time_boot_ms
    response(r.time_boot_ms, 'ST_GO', encode_velocity(2))
    assert request('ST_DOCK').time_boot_ms == r.time_boot_ms
    print('OK frenagem e retomada na mesma sessão.')
    response(r.time_boot_ms, 'ST_MOVE', encode_velocity(3,.04,0))
    receive(['HEARTBEAT'], lambda h: h.custom_mode==4, 4)
    print('OK veículo freia ao perder comandos. Pacotes de outro componente e sessão ignorados.')
    mode(17)
    r=request('ST_EXIT')
    response(r.time_boot_ms,'ST_MOVE',encode_velocity(1,-.04,0))
    mode(0)
    response(r.time_boot_ms,'ST_DONE')
    receive(['HEARTBEAT'],lambda h:h.custom_mode==0)
    print('OK intervenção MANUAL encerra a sessão.')
    mode(18)
    start=time.monotonic()
    while True:
        msg=receive(['NAMED_VALUE_INT','HEARTBEAT'])
        if msg.get_type() == 'HEARTBEAT' and msg.custom_mode == 4:
            break
        if msg.get_type() == 'NAMED_VALUE_INT' and msg.name == 'ST_TIME':
            assert msg.value==2
            response(msg.time_boot_ms,'ST_AT')
        assert time.monotonic()-start<6
    assert time.monotonic()-start>=1.85
    print('OK CHARGE direto por tempo termina em HOLD.')
    probe = json.loads(Path(__file__).with_name('ciclo_tempo.plan').read_text())['mission']['items']
    probe[1]['params'][2] = 7201
    upload(probe)
    probe[1]['params'][:3] = [45,0,53.27]
    upload(probe)
    print('OK releitura exata de 7201 s e 53,27 V.')
    probe[1]['params'][:3] = [45,0,0]
    upload(probe,error=M.MAV_MISSION_INVALID_PARAM3)
    print('OK tensão zero rejeitada no upload.')
    param('ST_CHG_SEC',0)
    param('ST_CHG_V',53.27)
    mode(18)
    start=time.monotonic()
    while time.monotonic()-start < 6.2:
        r=request('ST_VOLTS')
        assert r.value == 53270
        response(r.time_boot_ms,'ST_MOVE',encode_velocity(1,.10,0))
        response(r.time_boot_ms,'ST_AT')
    # Removing the station confirmation must end the wait in HOLD.
    receive(['HEARTBEAT'],lambda h:h.custom_mode == 4, 5)
    print('OK tensão insuficiente impede saída. Perda de confirmação leva a HOLD.')
    mode(17)
    r=request('ST_EXIT')
    response(r.time_boot_ms,'ST_MOVE',encode_velocity(1,.05,0))
    receive(['HEARTBEAT'],lambda h:h.custom_mode == 4, 4)
    print('OK UNDOCK rejeitou avanço.')
    def reply(msg, action, value=0):
        if ros_response:
            ros_response(msg, action, value)
        else:
            response(msg.time_boot_ms, action, value)

    for plan in ('tempo','tensao','repeticao'):
        items=json.loads(Path(__file__).with_name('ciclo_'+plan+'.plan').read_text())['mission']['items']
        upload(items)
        mode(10)
        seen=[]
        start=time.monotonic()
        charge=None
        gaps = 0
        while time.monotonic()-start<23:
            x=receive(['NAMED_VALUE_INT','HEARTBEAT'])
            if x.get_type() == 'HEARTBEAT':
                if x.custom_mode==4:
                    break
                assert x.custom_mode==10
                continue
            if not x.name.startswith('ST_'):
                continue
            if not seen or seen[-1] != x.name:
                seen.append(x.name)
            if x.name in ('ST_DOCK','ST_EXIT'):
                if charge is not None:
                    assert time.monotonic()-charge >= (4.9 if plan=='tensao' else 1.9)
                    charge = None
                reply(x, 'ST_STOP', encode_velocity(1))
            elif x.name=='ST_HELD':
                reply(x, 'ST_DONE')
            else:
                charge = charge or time.monotonic()
                # One missing fix (~200 ms) after the first accepted ST_AT.
                if gaps == 0 and time.monotonic() - charge >= .5:
                    reply(x, 'ST_WAIT')
                    gaps += 1
                else:
                    reply(x,'ST_AT')
        else:
            raise TimeoutError(seen)
        expected = ['ST_DOCK','ST_HELD','ST_VOLTS' if plan=='tensao' else 'ST_TIME','ST_EXIT','ST_HELD']
        assert seen == expected * (2 if plan=='repeticao' else 1), seen
        assert gaps == 1
        print('OK missão',plan,'via MAVROS' if ros_response else 'via MAVLink',seen,'→ HOLD',flush=True)


if __name__=='__main__':
    exe = ROOT/'build/sitl/bin/ardurover'
    with tempfile.TemporaryDirectory() as d:
        defaults = Path(d)/'station.parm'
        defaults.write_text((ROOT/'Tools/autotest/default_params/rover.parm').read_text()+
                            '\nAHRS_EKF_TYPE 10\nARMING_CHECK 0\n')
        child = subprocess.Popen([str(exe), '-M','rover','--instance','37','--serial0','tcp:19632',
                                  '--serial1','tcp:19633','--defaults',str(defaults),'--sysid',str(SYS)], cwd=d, stdout=subprocess.DEVNULL,stderr=subprocess.STDOUT)
        try:
            for _ in range(80):
                assert child.poll() is None
                try:
                    link=mavutil.mavlink_connection('tcp:127.0.0.1:19632',source_system=244)
                    break
                except OSError:
                    time.sleep(.1)
            else:
                raise RuntimeError('Sem SITL local')
            with mavros_for_test(Path(d)) as reply:
                run(link, reply)
        finally:
            child.terminate()
            try:
                child.wait(4)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
