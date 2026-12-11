"""Ciclo de ensaio do QGC. A Cube conserva o contador nativo de DO_JUMP."""
import math
import time
from dataclasses import dataclass

import ordem_xy as orders
from saida_dock import handoff


@dataclass(frozen=True)
class Cycle:
    entry: int
    seconds: float

    @property
    def delay(self):
        return self.entry + 1

    @property
    def jump(self):
        return self.entry + 2

    @property
    def end(self):
        return self.entry + 3


def cycle_plan(plan):
    if not plan or len(plan.waypoints) < 5:
        return None
    entry, delay, jump, end = plan.waypoints[-4:]
    idx = len(plan.waypoints)-4
    if ([w.command for w in (entry, delay, jump, end)] != [92, 93, 177, 93]
            or entry.param1 != 1 or any((entry.x_lat, entry.y_long))
            or not math.isfinite(delay.param1) or delay.param1 < 0
            or jump.param1 != idx or not 0 <= jump.param2 <= 32767
            or int(jump.param2) != jump.param2 or end.param1 <= 0):
        return None
    return Cycle(idx, delay.param1)


class CycleControl:
    def __init__(self, node, feed, monitor, request, state, token, cycle):
        from mavros_msgs.srv import CommandInt
        from rcl_interfaces.srv import GetParameters
        self.node, self.feed, self.monitor = node, feed, monitor
        self.request, self.state = request, state
        self.token, self.cycle = token, cycle
        self.select_client = node.create_client(CommandInt, '/mavros/cmd/command_int')
        self.params = node.create_client(GetParameters, '/mavros/param/get_parameters')

    def close(self):
        self.node.destroy_client(self.select_client)
        self.node.destroy_client(self.params)

    def check(self, states, indices):
        from missao_tag import plan_token
        if self.state() not in states:
            raise ValueError('Estado da Cube mudou durante o ciclo de docking')
        plan = self.feed.refresh()
        if not plan or plan_token(plan) != self.token or plan.current_seq not in indices:
            raise ValueError('Missão alterada ou sem confirmação recente durante o ciclo')
        return plan.current_seq

    def check_resume(self, state):
        from rcl_interfaces.msg import ParameterType
        from rcl_interfaces.srv import GetParameters
        deadline = time.monotonic()+6
        while not self.params.service_is_ready():
            self.check([state], [self.cycle.entry])
            if time.monotonic() >= deadline:
                raise ValueError('Serviço de parâmetros da Cube indisponível')
            time.sleep(.1)
        future = self.params.call_async(GetParameters.Request(names=['MIS_RESTART']))
        while not future.done():
            self.check([state], [self.cycle.entry])
            if time.monotonic() >= deadline:
                raise ValueError('Sem leitura de MIS_RESTART')
            time.sleep(.08)
        values = future.result().values
        if (len(values) != 1 or values[0].type != ParameterType.PARAMETER_INTEGER
                or values[0].integer_value != 0):
            raise ValueError('Para o ciclo de docking, configure MIS_RESTART=0 na Cube')

    def await_job(self, job, states, index, success):
        entry = success == 'concluída'
        deadline = time.monotonic()+620
        while True:
            status = orders.status()
            if status.get('id') != job:
                raise ValueError('Outra ordem substituiu a manobra do ciclo')
            allowed = states
            if entry and status.get('resume_count', 0):
                # Each executor-owned HOLD → GUIDED adds two mode transitions.
                guided = states[1][1] + 2*status['resume_count']
                allowed = [('HOLD', guided-1), ('GUIDED', guided), ('HOLD', guided+1)]
            self.check(allowed, [index])
            if status['state'] == success and self.state() == allowed[-1]:
                return allowed[-1]
            if status['state'] not in (*orders.ACTIVE, success):
                raise ValueError(status.get('message', 'Manobra interrompida'))
            if not entry and time.monotonic() >= deadline:
                raise ValueError('Tempo da manobra excedido')
            time.sleep(.15)

    def select(self, index, before, after, hold):
        from mavros_msgs.srv import CommandInt
        self.check([hold], [before])
        if not self.select_client.service_is_ready():
            raise ValueError('Comando de seleção de item indisponível')
        # Send exactly once. Replaying this command at DO_JUMP would consume another repeat.
        future = self.select_client.call_async(CommandInt.Request(command=224, frame=2,
                                                      param1=float(index), param2=0.))
        deadline = time.monotonic()+10
        while time.monotonic() < deadline:
            seq = self.check([hold], [before, index, *after])
            if future.done():
                if not future.result().success:
                    raise ValueError('Cube recusou a seleção do item da missão')
                if seq in after:
                    return seq
            time.sleep(.1)
        raise ValueError('Cube não confirmou o próximo índice da missão')

    def release_claim(self):
        with orders.locked():
            claim = orders.ROOT/'mission-claim'
            if claim.read_text() != self.token:
                raise ValueError('Registro da missão mudou')
            claim.unlink()

    def run(self, job, station, generation):
        c = self.cycle
        hold = ('HOLD', generation+2)
        active_job = job
        try:
            hold = self.await_job(job, [('AUTO',generation), ('GUIDED',generation+1), hold],
                                  c.entry, 'concluída')
            arrived = time.monotonic()
            self.node.get_logger().info(f'Docking concluído; espera de {c.seconds:g} s em HOLD')
            self.select(c.delay, c.entry, [c.delay], hold)
            deadline = arrived+c.seconds
            while True:
                self.check([hold], [c.delay])
                if orders.status().get('id') != job:
                    raise ValueError('Ordem de docking mudou durante a espera')
                refs = self.monitor.refresh()
                if time.monotonic() >= deadline:
                    if len(refs) == 1 and refs[0].meta.get('tag_id', refs[0].meta['map_id']) == station:
                        break
                    if time.monotonic() >= deadline+8:
                        raise ValueError('FAST-LIO não reconfirmou a estação para a saída')
                time.sleep(.15)
            result = handoff(refs, self.node, self.request, self.state, hold[1], start_mode='HOLD')
            active_job = result['id']
            final_hold = ('HOLD', hold[1]+2)
            self.await_job(active_job, [('GUIDED', hold[1]+1), final_hold], c.delay, 'saída concluída')
            # Staying in HOLD, let AP_Mission resolve the jump to entry or to the final item.
            next_seq = self.select(c.jump, c.delay, [c.entry, c.end], final_hold)
            if next_seq == c.end:
                self.release_claim()
                self.node.get_logger().info('Repetições concluídas; rover em HOLD 1 m além de P2')
                return
            self.check([final_hold], [c.entry])
            result = self.request('AUTO')
            deadline = time.monotonic()+5
            resumed = ('AUTO', final_hold[1]+1)
            while time.monotonic() < deadline:
                self.check([final_hold, resumed], [c.entry])
                if result.done():
                    if not result.result().mode_sent:
                        raise ValueError('Cube recusou retomar AUTO')
                    if self.state() == resumed:
                        self.release_claim()
                        self.node.get_logger().info('Jump To confirmado; iniciando nova entrada')
                        return
                time.sleep(.08)
            raise ValueError('Sem confirmação de AUTO para a próxima entrada')
        except Exception:
            current = orders.status()
            if current.get('id') == active_job and current['state'] in orders.ACTIVE:
                try:
                    orders.cancel(active_job)
                except ValueError:
                    pass
            raise
