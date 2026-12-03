"""Entrega atômica de uma ordem XY e execução independente da sessão SSH."""
import contextlib
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import re
import sys
import tempfile
import time

import numpy as np

ROOT = Path(os.environ.get('DOCKING_XY_DIR', '/data'))
ACTIVE = ('recebida', 'executando')
MAX_BYTES = 12_000_000 + 4096


def encode(meta, points):
    return (json.dumps(meta, allow_nan=False).encode() + b'\n' +
            np.asarray(points, dtype='<f4').tobytes())


def decode(payload):
    header, sep, body = payload.partition(b'\n')
    if not sep or len(header) > 4096 or len(payload) > MAX_BYTES or len(body) % 12:
        raise ValueError('Pacote de mapa inválido')
    m = json.loads(header)
    if (m['version'] != 1 or m['frame'] != 'camera_init' or
            not re.fullmatch('[0-9a-f]{32}', m['id']) or
            not re.fullmatch('[0-9a-f]{32}', m['collection']) or m['sign'] not in (-1, 1)):
        raise ValueError('Identificação ou referencial inválido')
    for key, n in [('goal', 2), ('pose', 4), ('origin', 3)]:
        if len(m[key]) != n or not all(type(v) in (int,float) and math.isfinite(v) for v in m[key]):
            raise ValueError('Coordenadas inválidas')
    if (not all(math.isfinite(m[k]) for k in ('yaw', 'exclusion', 'stamp')) or
            m['exclusion'] < 0 or math.dist(m['goal'], m['pose'][:2]) > 30):
        raise ValueError('Destino ou montagem inválidos')
    points = np.frombuffer(body, dtype='<f4').reshape(-1, 3)
    if not 45 <= len(points) <= 1_000_000 or not np.isfinite(points).all():
        raise ValueError('Nuvem insuficiente ou inválida')
    return m, points


def atomic(path, data):
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as f:
        tmp = Path(f.name)
        try:
            f.write(data)
            f.flush()
            os.fsync(f.fileno())
            os.chmod(tmp, 0o644)
            os.replace(tmp, path)
        finally:
            tmp.unlink(missing_ok=True)


@contextlib.contextmanager
def locked():
    with (ROOT/'lock').open('a') as f:
        fcntl.flock(f, fcntl.LOCK_EX)
        yield


def status():
    path = ROOT/'status.json'
    return json.loads(path.read_bytes()) if path.exists() else {'state': 'livre'}


def record(state, **kw):
    atomic(ROOT/'status.json', json.dumps(dict(state=state, **kw), allow_nan=False).encode())



def map_id(value):
    if not re.fullmatch(r'0|[1-9][0-9]{0,5}', str(value)):
        raise ValueError('Informe o ID numérico do mapa, igual ao ID impresso do AprilTag')
    return int(value)


def check_wall(wall):
    if not isinstance(wall, dict):
        raise ValueError('Calibre a parede do dock e salve o mapa com o ID da tag')
    for key in ('center', 'across', 'up'):
        vector = np.asarray(wall.get(key), dtype=float)
        if vector.shape != (3,) or not np.isfinite(vector).all():
            raise ValueError('Parede de referência inválida')
    across, up = np.array(wall['across']), np.array(wall['up'])
    if (abs(np.linalg.norm(across)-1) > .02 or up[2] < .95 or
            abs(np.dot(across, up)) > .05 or
            not all(.1 < wall.get(k, 0) < 5 for k in ('width_m', 'height_m'))):
        raise ValueError('Orientação ou dimensões da parede inválidas')


def store_map(payload, digest, *, replace_wall=False):
    if hashlib.sha256(payload).hexdigest() != digest:
        raise ValueError('SHA-256 divergente ao cadastrar o mapa')
    meta, _ = decode(payload)
    key = map_id(meta.get('map_id'))
    if meta.get('kind') != 'mapa' or meta.get('stable_seconds') != 10:
        raise ValueError('O cadastro requer um mapa com filtragem temporal')
    if meta.get('wall') is not None:
        check_wall(meta['wall'])
    folder = ROOT/'mapas'
    folder.mkdir(exist_ok=True)
    target = folder/f'{key}.xy'
    with locked():
        if target.exists():
            previous = target.read_bytes()
            old, _ = decode(previous)
            if not replace_wall and old.get('charging_point') and not meta.get('charging_point'):
                # An XY movement order has its own cloud and goal. Keep the station registry.
                return dict(map_id=key, sha256=hashlib.sha256(previous).hexdigest(),
                            dock=bool(old.get('wall')), preserved=True)
            if old.get('wall') and not meta.get('wall'):
                if not replace_wall:
                    raise ValueError('O ID já possui parede cadastrada. Use Salvar mapa por ID para substituí-la.')
                archive = folder/'anteriores'
                archive.mkdir(exist_ok=True)
                revision = hashlib.sha256(previous).hexdigest()
                atomic(archive/f'{key}-{revision}.xy', previous)
        atomic(target, payload)
    return dict(map_id=key, sha256=digest, dock=bool(meta.get('wall')))


def docking_points(goal, center):
    outward = np.asarray(goal, dtype=float) - np.asarray(center[:2], dtype=float)
    length = np.linalg.norm(outward)
    if not math.isfinite(length) or length < .02:
        raise ValueError('Destino coincidente com a tag; eixo de entrada indefinido')
    direction = outward / length
    return [(goal + offset * direction).tolist() for offset in (5., 3., 0.)]


def prepared_reference(request):
    key = map_id(request.get('map_id'))
    if request.get('tag_id') != key:
        raise ValueError('O AprilTag observado difere do ID solicitado')
    path = ROOT/'mapas'/f'{key}.xy'
    if not path.exists():
        raise ValueError(f'Mapa {key} ausente na Raspberry. Calibre a parede e salve com esse ID.')
    payload = path.read_bytes()  # atomic replacement leaves readers on one complete revision
    saved, points = decode(payload)
    if saved.get('map_id') != key or saved.get('kind') != 'mapa':
        raise ValueError('Cadastro de mapa inconsistente')
    wall, observed = saved.get('wall'), request.get('wall')
    if wall is None:
        raise ValueError(f'O mapa {key} na Raspberry está salvo sem a parede do dock. '
                         f'Calibre a parede e use “Salvar mapa por ID” com o número {key}.')
    if observed is None:
        raise ValueError(f'A parede da tag {key} ainda não foi medida nesta coleta.')
    for item in (wall, observed):
        check_wall(item)
    if (saved['sign'] != request['sign'] or abs(saved['yaw']-request['yaw']) > .01 or
            np.linalg.norm(np.array(saved['origin'])-request['origin']) > .01 or
            any(abs(wall[k]-observed[k]) > max(.12, wall[k]*.15) for k in ('width_m','height_m'))):
        raise ValueError('Parede ou montagem incompatível com o mapa cadastrado')
    # Rigid change of FAST-LIO session, with the directed back wall as landmark.
    def heading(item):
        x, y, _ = item['across']
        return math.atan2(y, x)
    angle = heading(observed)-heading(wall)
    c, s = math.cos(angle), math.sin(angle)
    rotation = np.array([[c,s,0],[-s,c,0],[0,0,1]])
    transformed = (points-wall['center']) @ rotation + observed['center']
    center = np.array(observed['center'][:2])
    delta = center-np.array(request['pose'][:2])
    length = np.linalg.norm(delta)
    if not .50 <= length <= 30:
        raise ValueError('Distância à parede fora do intervalo de aproximação')
    if 'charging_point' in saved:
        charge = saved['charging_point']
        xy = charge.get('xy') if isinstance(charge, dict) else None
        if (not isinstance(xy, list) or len(xy) != 2 or
                not all(type(v) in (int, float) and math.isfinite(v) for v in xy)):
            raise ValueError('Ponto de recarga X,Y inválido no mapa cadastrado')
        goal = ((np.asarray(xy)-wall['center'][:2]) @ rotation[:2,:2] + center).tolist()
    else:
        # Legacy station maps contain only the wall and the 50 cm standoff.
        across = np.asarray(observed['across'][:2])
        normal = np.array([-across[1], across[0]]) / np.linalg.norm(across)
        if normal @ delta < 0:
            normal = -normal
        goal = (center-.50*normal).tolist()
    meta = dict(request, kind='docking', goal=goal, wall_center=observed['center'],
                approach_points=docking_points(goal, center),
                home_gps=(saved.get('charging_point') or {}).get('gps'),
                reference_sha256=hashlib.sha256(payload).hexdigest())
    return meta, transformed


def activate_saved(request):
    meta, transformed = prepared_reference(request)
    data = encode(meta, transformed)
    return receive(data, hashlib.sha256(data).hexdigest())


def receive(payload, digest):
    if hashlib.sha256(payload).hexdigest() != digest:
        raise ValueError('SHA-256 divergente; transferência incompleta')
    m, _ = decode(payload)
    if m.get("kind") == "mapa":
        raise ValueError("Cadastro de mapa não é ordem de movimento")
    with locked():
        path = ROOT/(m['id'] + '.xy')
        current = status()
        if path.exists():
            if current.get('id') == m['id'] and current.get('sha256') == digest:
                return current
            raise ValueError('Ordem já utilizada')
        if current['state'] in ACTIVE:
            raise ValueError('Já existe uma manobra na Raspberry')
        if not -.5 <= time.time() - m['stamp'] <= 60:
            raise ValueError('Mapa expirado antes da entrega; selecione novamente')
        token = m.get('mission_token')
        if token:
            if not re.fullmatch('[0-9a-f]{64}', token):
                raise ValueError('Identificação da missão inválida')
            claim = ROOT/'mission-claim'
            if claim.exists() and claim.read_text() == token:
                raise ValueError('Docking já acionado nesta execução da missão')
            atomic(claim, token.encode())
        atomic(path, payload)
        record('recebida', id=m['id'], goal=m['goal'], approach_points=m.get('approach_points'), collection=m['collection'], sha256=digest, map_id=m.get('map_id'))
        return status()


def cancel(job):
    with locked():
        current = status()
        if current.get('id') != job or current['state'] not in ACTIVE:
            raise ValueError('Esta ordem não está ativa')
        (ROOT/(job+'.cancel')).touch()


def worker():
    from executar_xy import navigate
    ROOT.mkdir(parents=True, exist_ok=True)
    with locked():
        old = status()
        if old.pop('state') in ACTIVE:
            record('interrompida', **dict(old, message='Executor reiniciado'))
        elif not (ROOT/'status.json').exists():
            record('livre')
    while True:
        with locked():
            old = status()
            if old.pop('state') != 'recebida':
                old = None
            else:
                record('executando', **old)
        if old is None:
            time.sleep(.2)
            continue
        job = old['id']
        try:
            payload = (ROOT/(job+'.xy')).read_bytes()
            if hashlib.sha256(payload).hexdigest() != old['sha256']:
                raise ValueError('Integridade do mapa não confirmada')
            m, points = decode(payload)
            def update(**kw):
                old.update(kw)
                record('executando', **old)
            result = navigate(m, points, (ROOT/(job+'.cancel')).exists, update)
            record('concluída', **dict(old, **result))
        except Exception as exc:
            record('interrompida', **dict(old, message=str(exc)))
            print(f'{job}: {exc}', file=sys.stderr, flush=True)


if __name__ == '__main__':
    if sys.argv[1:] == ['servir']:
        worker()
    elif sys.argv[1] == 'parede':
        key = map_id(sys.argv[2])
        path = ROOT/'mapas'/f'{key}.xy'
        saved = decode(path.read_bytes())[0] if path.exists() else {}
        print(json.dumps(dict(wall=saved.get('wall'),name=saved.get('map'))))
    elif sys.argv[1] == 'cadastrar':
        print(json.dumps(store_map(sys.stdin.buffer.read(MAX_BYTES+1), sys.argv[2],
                                   replace_wall=sys.argv[3:] == ['--substituir'])))
    elif sys.argv[1] == 'usar-mapa':
        print(json.dumps(activate_saved(json.loads(sys.stdin.buffer.read(4097)))))
    elif sys.argv[1] == 'receber':
        print(json.dumps(receive(sys.stdin.buffer.read(MAX_BYTES+1), sys.argv[2])))
    elif sys.argv[1] == 'cancelar':
        cancel(sys.argv[2])
    elif sys.argv[1:] == ['verificar']:
        from executar_xy import navigate
        print(navigate(*decode(sys.stdin.buffer.read(MAX_BYTES+1)), lambda: False,
                       lambda **kw: None, passive=True))
