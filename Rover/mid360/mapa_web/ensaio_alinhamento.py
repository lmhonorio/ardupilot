"""Ensaio numérico do seguidor a partir do corredor, sem ROS, rádio ou motores.

As sementes repetem os mesmos erros de pose e variações de resposta dos
motores. O modelo simplificado não substitui a medição com o rover físico.
"""

import collections
import math
import random

import numpy as np

import localizacao_xy


def trial(seed):
    r = random.Random(seed)
    route = localizacao_xy.Percurso([0.0, 0.0], dict(center=[0.3, 0.0, 0.4], across=[0.0, -1.0, 0.0]), require_p1=True)
    dt = 0.1
    x, y, yaw = -2.45, r.uniform(-0.13, 0.13), math.radians(r.uniform(-9.0, 9.0))
    delay = collections.deque([(0.0, 0.0)] * r.randint(1, 3))
    k = r.uniform(0.28, 0.55)
    gain = r.uniform(0.75, 1.25)
    bias = r.uniform(-0.007, 0.007)
    drift = r.uniform(-0.007, 0.007)
    dead = r.uniform(0.004, 0.033)
    speed = turn = 0.0
    end = None
    for i in range(650):
        obs = [
            x + r.gauss(0, 0.002),
            y + r.gauss(0, 0.002) + (bias if x > -0.24 else 0.0),
            0.0,
            yaw + r.gauss(0, 0.003),
        ]
        if end is None:
            try:
                v, w, d, done = route.step(obs, i * dt, motion_yaw=yaw)
            except ValueError:
                return None
            if done:
                end = i
        else:
            v = w = 0.0
            if i - end >= 25:
                break
        delay.append((v, w))
        v, w = delay.popleft()
        speed += k * ((v if v > 0.025 else 0.0) - speed)
        turn += k * (
            (gain * w if abs(w) > (dead if speed > 0.01 else 0.18) else 0.0) + (drift if speed > 0.01 else 0.0) - turn
        )
        yaw += dt * turn
        x += dt * speed * math.cos(yaw)
        y += dt * speed * math.sin(yaw)
    return (
        [abs(math.degrees(yaw)), 100 * math.hypot(x, y), 100 * abs(y), 100 * x, 100 * route.p1_error]
        if end is not None and route.p1_error is not None
        else None
    )


if __name__ == "__main__":
    out = [trial(i) for i in range(240)]
    a = np.array([row for row in out if row is not None])
    print(f"Entradas concluídas com passagem por P1: {len(a)}/{len(out)}")
    if not len(a):
        raise SystemExit(1)
    print("Mediana, P95 e máximo por coluna")
    print("Rumo (graus), XY (cm), lateral (cm), avanço além do plano (cm com sinal), P1 (cm)")
    print(np.percentile(a, [50, 95, 100], axis=0).round(3))
    limit_cm = 100 * localizacao_xy.DOCK_ARRIVAL_M
    print("Além do plano:", sum(a[:, 3] > 0), f"XY > {limit_cm:g} cm:", sum(a[:, 1] > limit_cm), "Rumo > 3 graus:", sum(a[:, 0] > 3))
    if len(a) != len(out) or np.any(a[:, 3] > 0) or np.any(a[:, 1] > limit_cm) or np.any(a[:, 0] > 3):
        raise SystemExit(1)
