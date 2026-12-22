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
import cobertura

ROOT = Path(os.environ.get('DOCKING_XY_DIR', '/data'))
DOCK_OFFSETS_M = (3., 1.)
TAG_STANDOFF_M = .40  # distância horizontal da origem do MID360 à parede da tag
ACTIVE = ('recebida', 'executando')
MAX_HEADER = 128 * 1024
MAX_BYTES = 12_000_000 + cobertura.MAX_CELLS*12 + MAX_HEADER + 1


def encode(meta, points):
    meta = dict(meta)
    has_floor = 'floor_runs' in meta
    rows = meta.pop('floor_runs', [])
    layer = np.asarray(rows, dtype='<i4').reshape(-1,3)
    if 'floor_row_count' in meta or len(layer)>cobertura.MAX_CELLS:
        raise ValueError('Metadados de piso inválidos')
    if has_floor:
        meta['floor_row_count'] = len(layer)
    return (json.dumps(meta, allow_nan=False).encode() + b'\n' +
            np.asarray(points, dtype='<f4').tobytes() + layer.tobytes())


def decode(payload):
    header, sep, body = payload.partition(b'\n')
    if not sep or len(header) > MAX_HEADER or len(payload) > MAX_BYTES or len(body) % 12:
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
    if 'floor_row_count' in m:
        m['floor_runs'] = []
    n = m.pop('floor_row_count', 0)
    if type(n) is not int or not 0 <= n <= cobertura.MAX_CELLS or 12*n > len(body):
        raise ValueError('Tamanho inválido da grade de piso')
    if n:
        layer = np.frombuffer(body[-12*n:], dtype='<i4').reshape(-1,3)
        if np.any(np.abs(layer.astype(np.int64))>=10_000_000) or np.any(layer[:,2]<layer[:,1]) or int(np.sum(layer[:,2]-layer[:,1]+1))>cobertura.MAX_CELLS:
            raise ValueError('Grade de piso inválida')
        m['floor_runs'] = layer.tolist()
        body = body[:-12*n]
    points = np.frombuffer(body, dtype='<f4').reshape(-1, 3)
    if not 45 <= len(points) <= 1_000_000 or not np.isfinite(points).all():
        raise ValueError('Nuvem insuficiente ou inválida')
    return m, points


def atomic(path, data, *, preserve_mtime_ns=None):
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as f:
        tmp = Path(f.name)
        try:
            f.write(data)
            f.flush()
            os.fsync(f.fileno())
            os.chmod(tmp, 0o644)
            if preserve_mtime_ns is not None:
                os.utime(tmp, ns=(preserve_mtime_ns, preserve_mtime_ns))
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
        raise ValueError('Informe o ID numérico entre 0 e 999999')
    return int(value)


def station_adjustment(wall):
    """Metros no referencial da parede. A direita é a do rover entrando."""
    right = wall.get('dock_right_m', 0.)
    depth = wall.get('dock_standoff_m', TAG_STANDOFF_M)
    if (not all(type(x) in (int, float) and math.isfinite(x) for x in (right, depth))
            or depth <= 0 or abs(right) >= wall.get('width_m', 1.)/2):
        raise ValueError('Ajuste de destino inválido para a estação')
    return right, depth


def calibrated_wall(measured, registered):
    """Transfere o ajuste da estação, sem deslocar o marco do LiDAR/AprilTag."""
    return dict(measured, **{k: registered[k] for k in ('dock_right_m', 'dock_standoff_m')
                             if k in registered})


def check_wall(wall):
    if not isinstance(wall, dict):
        raise ValueError('Calibre a parede do dock e salve o mapa com o ID da tag')
    for key in ('center', 'across', 'up'):
        vector = np.asarray(wall.get(key), dtype=float)
        if vector.shape != (3,) or not np.isfinite(vector).all():
            raise ValueError('Parede de referência inválida')
    station_adjustment(wall)
    across, up = np.array(wall['across']), np.array(wall['up'])
    if (abs(np.linalg.norm(across)-1) > .02 or up[2] < .95 or
            abs(np.dot(across, up)) > .05 or
            not all(.1 < wall.get(k, 0) < 5 for k in ('width_m', 'height_m'))):
        raise ValueError('Orientação ou dimensões da parede inválidas')


def store_map(payload, digest, *, replace_wall=False, select=False):
    if hashlib.sha256(payload).hexdigest() != digest:
        raise ValueError('SHA-256 divergente ao cadastrar o mapa')
    meta, _ = decode(payload)
    key = map_id(meta.get('map_id'))
    if meta.get('kind') != 'mapa' or meta.get('stable_seconds') != 10:
        raise ValueError('O cadastro requer um mapa com filtragem temporal')
    stations = map_stations(meta)
    if meta.get('wall') is not None:
        check_wall(meta['wall'])
    folder = ROOT/'mapas'
    folder.mkdir(exist_ok=True)
    target = folder/f'{key}.xy'
    with locked():
        if select and status()['state'] in ACTIVE:
            raise ValueError('Aguarde a conclusão da manobra para trocar o mapa')
        if select:
            if not stations:
                raise ValueError('Sem parede calibrada para docking')
            # The exit monitor otherwise prefers a maneuver in the old map frame.
            atomic(ROOT/f'referencia-dock-{key}', b'mapa')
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
        if meta.get('stations') is not None and target.exists() and not select:
            missing = set(map_stations(old)) - set(stations)
            if missing:
                raise ValueError('Carregue o mapa salvo e use como ao vivo para preservar as estações ' + ', '.join(sorted(missing)))
        atomic(target, payload)
        if select or replace_wall:
            atomic(ROOT/'mapa-ativo', str(key).encode())
    return dict(map_id=key, sha256=digest, dock=bool(meta.get('wall')))


def docking_points(goal, wall):
    """P2, P1 e destino na perpendicular horizontal orientada para a abertura."""
    if wall is None:
        return [list(goal)]
    center = np.asarray(wall['center'][:2], dtype=float)
    a, b = wall['across'][:2]
    length = math.hypot(a, b)
    if not math.isfinite(length) or length < .01:
        raise ValueError('Eixo da estação inválido')
    outward = np.array([b, -a]) / length
    right, standoff = station_adjustment(wall)
    center = center + right * np.array([a, b]) / length
    depth = standoff if goal is None else float((np.asarray(goal)-center) @ outward)
    if not math.isfinite(depth) or depth <= 0:
        raise ValueError('Destino incompatível com o eixo externo da estação')
    return [(center + outward*(depth+offset)).tolist() for offset in (*DOCK_OFFSETS_M, 0.)]


def station_geometry(meta):
    """Resolve também cadastros antigos. GPS do ponto original só vale no mesmo X,Y."""
    charge = meta.get('charging_point')
    wall = meta.get('wall')
    if not wall:
        return meta
    if not charge:
        points = docking_points(None, wall)
        return dict(meta, goal=points[-1], approach_points=points)
    xy = charge.get('xy') if isinstance(charge, dict) else None
    if (not isinstance(xy, list) or len(xy) != 2 or
            not all(type(v) in (int, float) and math.isfinite(v) for v in xy)):
        raise ValueError('Ponto de recarga X,Y inválido no mapa cadastrado')
    points = docking_points(None if charge.get('source') == 'apriltag' else xy, wall)
    goal = points[-1]
    charge = dict(charge, xy=goal)
    gps = charge.get('gps') or {}
    if math.dist(xy, goal) > 1e-6 and gps.get('latitude') is not None:
        charge['gps'] = dict(source='unavailable', datum='WGS84', latitude=None, longitude=None,
                             reason='A posição GPS cadastrada corresponde ao destino anterior.')
    return dict(meta, charging_point=charge, goal=goal, approach_points=points)


def map_stations(meta):
    """Existing maps have one station (the map ID); newer maps index them by tag."""
    entries = meta.get('stations')
    if entries is None:
        if meta.get('map_id') is None or not (meta.get('wall') or meta.get('charging_point')):
            return {}
        entries = {str(map_id(meta['map_id'])): meta}
    if not isinstance(entries, dict):
        raise ValueError('Cadastro de estações inválido')
    result = {}
    for label, entry in entries.items():
        key = map_id(label)
        if not isinstance(entry, dict) or map_id(entry.get('tag_id', key)) != key:
            raise ValueError('ID da estação incompatível com o cadastro')
        wall = entry.get('wall')
        if wall:
            check_wall(wall)
        info = station_geometry({k: entry.get(k) for k in ('goal','wall','charging_point')})
        goal = (info['charging_point'] or {}).get('xy', info['goal'])
        if not isinstance(goal, list) or len(goal) != 2 or not all(type(x) in (int,float) and math.isfinite(x) for x in goal):
            raise ValueError(f'Destino X,Y inválido para a estação {key}')
        result[str(key)] = dict(info, goal=goal, tag_id=key)
    return result


def active_map():
    folder = ROOT/'mapas'
    pointer = ROOT/'mapa-ativo'
    if pointer.exists():
        key = map_id(pointer.read_text().strip())
    else:
        files = list(folder.glob('*.xy'))
        if len(files) != 1:
            raise ValueError('Selecione o mapa de docking no mapScan.')
        key = map_id(files[0].stem)
    return key, folder/f'{key}.xy'


def previous_dock_geometry(key, digest):
    """Último referencial da mesma revisão, apenas para iniciar o registro LiDAR."""
    pointer = ROOT / f'referencia-dock-{map_id(key)}'
    try:
        job = pointer.read_text().strip()
        if not re.fullmatch('[0-9a-f]{32}', job):
            return None
        meta, points = decode((ROOT / (job + '.xy')).read_bytes())
        if (meta['id'] != job or meta.get('kind') != 'docking' or meta.get('map_id') != key
                or meta.get('reference_sha256') != digest):
            return None
        check_wall(meta.get('wall'))
        return meta['wall'], points
    except (OSError, ValueError, KeyError, TypeError):
        return None


def floor_segment_checker(meta, floor):
    """Check continuous segments on the original survey grid for registered dock orders."""
    if meta.get('kind') != 'docking' or meta.get('map_pose') is None:
        return lambda a, b, radius: cobertura.covered_segment(floor, a, b, radius)
    key, path = active_map()
    payload = path.read_bytes()
    if key != meta['map_id'] or hashlib.sha256(payload).hexdigest() != meta['reference_sha256']:
        raise ValueError('Mapa de piso mudou após a localização.')
    saved, _ = decode(payload)
    original = cobertura.from_runs(saved.get('floor_runs', []))
    station = map_stations(saved)[str(meta['tag_id'])]
    native, local = station['wall'], meta['wall']
    def heading(wall):
        x, y = wall['across'][:2]
        return math.atan2(y, x)
    yaw = heading(native) - heading(local)
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array([[c, -s], [s, c]])
    def project(point):
        delta = np.asarray(point[:2]) - local['center'][:2]
        return rotation @ delta + native['center'][:2]
    if math.dist(project(meta['pose']), meta['map_pose'][:2]) > .03:
        raise ValueError('A transformação do piso diverge da posição registrada.')
    return lambda a, b, radius: cobertura.covered_segment(original, project(a), project(b), radius)


def prepared_reference(request):
    key = map_id(request.get('map_id'))
    if request.get('tag_id') != key:
        raise ValueError('O AprilTag observado difere do ID solicitado')
    path = ROOT/'mapas'/f'{key}.xy'
    if not path.exists():
        raise ValueError(f'Mapa {key} ausente na Raspberry. Calibre a parede e salve com esse ID.')
    payload = path.read_bytes()  # atomic replacement leaves readers on one complete revision
    digest = hashlib.sha256(payload).hexdigest()
    if request.get('reference_sha256', digest) != digest:
        raise ValueError('Mapa cadastrado mudou durante a identificação da estação')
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
    if not .50 <= math.dist(center, request['pose'][:2]) <= 30:
        raise ValueError('Distância à parede fora do intervalo de aproximação')
    saved = station_geometry(saved)
    charge = saved.get('charging_point')
    xy = ((np.asarray(charge['xy'])-wall['center'][:2]) @ rotation[:2,:2] + center
          if charge else None)
    observed = calibrated_wall(observed, wall)
    approach = docking_points(xy, observed)
    goal = approach[-1]
    meta = dict(request, kind='docking', goal=goal, wall=observed, wall_center=observed['center'],
                floor_runs=cobertura.reframe(saved.get("floor_runs", []), wall["center"],rotation,center),
                approach_points=approach,
                home_gps=(saved.get('charging_point') or {}).get('gps'),
                reference_sha256=digest)
    return meta, transformed


def activate_saved(request, *, retry_claim=None):
    meta, transformed = prepared_reference(request)
    data = encode(meta, transformed)
    return receive(data, hashlib.sha256(data).hexdigest(), retry_claim=retry_claim)


def receive(payload, digest, *, retry_claim=None):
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
        if m.get('localization') == 'fast_lio_map':
            key, registry = active_map()
            if key != m['map_id'] or hashlib.sha256(registry.read_bytes()).hexdigest() != m['reference_sha256']:
                raise ValueError('O mapa ativo mudou durante a localização. Selecione novamente.')
        token = m.get('mission_token')
        if token:
            if not re.fullmatch('[0-9a-f]{64}', token):
                raise ValueError('Identificação da missão inválida')
            claim = ROOT/'mission-claim'
            previous = claim.read_text() if claim.exists() else None
            if retry_claim is not None:
                # Only the observer of a fresh AUTO edge can supply this local argument.
                # Keep the old claim on disk throughout perception and handoff.
                if (not current.get('id') or retry_claim != (previous, current['id'])):
                    raise ValueError('A missão ou a ordem mudou durante a nova tentativa')
            elif previous == token:
                raise ValueError('Docking já acionado nesta execução da missão')
            atomic(claim, token.encode())
        atomic(path, payload)
        if m.get('kind') in ('docking', 'saida'):
            atomic(ROOT/f"referencia-dock-{map_id(m['map_id'])}", m['id'].encode())
        record('recebida', kind=m.get('kind', 'xy'), id=m['id'], goal=m['goal'],
               approach_points=m.get('approach_points'), collection=m['collection'],
               sha256=digest, map_id=m.get('map_id'), tag_id=m.get('tag_id'),
               station_action=('UNDOCK' if m['kind']=='saida' else 'DOCK') if m.get('station_token') else None)
        return status()


def cancel(job):
    with locked():
        current = status()
        if current.get('id') != job or current['state'] not in ACTIVE:
            raise ValueError('Esta ordem não está ativa')
        (ROOT/(job+'.cancel')).touch()


def resume_passage(job, stamp, raw):
    with locked():
        old = status()
        leg = old.get('leg_index')
        if (old.pop('state') != 'interrompida' or old.get('id') != job or old.get('kind') != 'saida'
                or leg not in (0, 1) or (ROOT/(job+'.cancel')).exists()
                or old.get('message') != f'Rover passou pelo plano de P{leg+1} fora da tolerância'):
            raise ValueError('A ordem não está interrompida na passagem intermediária indicada')
        if not -.1 <= time.time()-stamp < .55 or len(raw) != 4 or not all(map(math.isfinite, raw)):
            raise ValueError('Sem pose inicial recente para a continuação')
        old['resume'] = dict(leg=leg, pose=old['pose'], raw=raw, stamp=stamp)
        old.pop('message')
        record('recebida', **old)
        return status()


def publish_startup(dock_tolerance):
    """Anuncia o limite carregado sem reemitir a última entrada como evento novo."""
    path = ROOT/'status.json'
    with locked():
        old = status()
        old['active_dock_tolerance_m'] = dock_tolerance
        if old['state'] in ACTIVE:
            record(**dict(old, state='interrompida', message='Executor reiniciado'))
        else:
            # O PC usa a idade deste arquivo para decidir se deve capturar fotos.
            mtime = path.stat().st_mtime_ns if path.exists() else None
            atomic(path, json.dumps(old, allow_nan=False).encode(), preserve_mtime_ns=mtime)


def worker():
    from executar_xy import DOCK_ARRIVAL_M, navigate
    from evidencias_docking import CAMERA_URL, SAMSUNG_URL, EvidenciasDocking
    from docking_apriltag.config import load
    try:
        samsung = load('/config/docking_apriltag.yaml')['camera']['url']
    except (OSError, ValueError, KeyError):
        samsung = SAMSUNG_URL
    evidence = EvidenciasDocking(ROOT / 'evidencias_docking', os.getenv('ROVER_DOCK_CAMERA_URL', CAMERA_URL),
                                 os.getenv('ROVER_CAMERA_URL', samsung))
    ROOT.mkdir(parents=True, exist_ok=True)
    publish_startup(DOCK_ARRIVAL_M)
    while True:
        with locked():
            old = status()
            if old.pop('state') != 'recebida':
                old = None
            else:
                old['active_dock_tolerance_m'] = DOCK_ARRIVAL_M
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
            result = navigate(m, points, (ROOT/(job+'.cancel')).exists, update,
                              resume=old.pop('resume', None))
            outcome = 'saída concluída' if m.get('kind') == 'saida' else 'concluída'
            old.update(result)
        except Exception as exc:
            outcome = 'interrompida'
            old['message'] = str(exc)
            print(f'{job}: {exc}', file=sys.stderr, flush=True)
        record(outcome, **old)
        # Use this order's terminal event, independently of polling and subsequent orders.
        evidence.observe(dict(old, state=outcome), 0)


if __name__ == '__main__':
    if sys.argv[1:] == ['servir']:
        worker()
    elif sys.argv[1] == 'mais-proxima':
        if len(sys.argv) != 3 or not re.fullmatch('[a-f0-9]{32}', sys.argv[2]):
            raise ValueError('Identificação da coleta atual inválida')
        from missao_tag import main
        main(dispatch=True, collection=sys.argv[2])
    elif sys.argv[1] == 'parede':
        key = map_id(sys.argv[2])
        try:
            _, path = active_map()
        except ValueError:
            path = ROOT/'mapas'/f'{key}.xy'
        saved = decode(path.read_bytes())[0] if path.exists() else {}
        station = map_stations(saved).get(str(key), {})
        print(json.dumps(dict(wall=station.get('wall'),name=saved.get('map'))))
    elif sys.argv[1] == 'selecionar-mapa':
        print(json.dumps(store_map(sys.stdin.buffer.read(MAX_BYTES+1), sys.argv[2],
                                   replace_wall=True, select=True)))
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
