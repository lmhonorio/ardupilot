"""Validated camera, station and tag registry. Transforms map child into parent."""
from pathlib import Path
import math
import re
import numpy as np
import yaml
from common.docking_stations import distance_and_bearing, destination

FAMILIES = {'tag16h5': 'DICT_APRILTAG_16h5', 'tag25h9': 'DICT_APRILTAG_25h9',
            'tag36h10': 'DICT_APRILTAG_36h10', 'tag36h11': 'DICT_APRILTAG_36h11'}


def matrix(value, name):
    m = np.asarray(value, dtype=float)
    if (m.shape != (4, 4) or not np.isfinite(m).all() or
        not np.allclose(m[3], [0, 0, 0, 1]) or
        not np.allclose(m[:3, :3].T @ m[:3, :3], np.eye(3), atol=1e-6) or
        abs(np.linalg.det(m[:3, :3])-1) > 1e-6):
        raise ValueError('Transformacao rigida invalida: '+name)
    return m


def load(path, control=False):
    from urllib.parse import urlsplit
    c = yaml.safe_load(Path(path).expanduser().read_text())
    if not isinstance(c, dict) or c.get('version') != 1:
        raise ValueError('Configuracao AprilTag: version deve ser 1')
    if type(c.get('validated')) is not bool:
        raise ValueError('validated deve ser booleano')
    camera = c['camera']
    if type(camera.get('manage_stream', True)) is not bool:
        raise ValueError('camera.manage_stream deve ser booleano')
    u = urlsplit(camera['url'])
    if u.scheme not in ('http', 'https') or not u.hostname:
        raise ValueError('camera.url deve apontar ao servidor HTTP(S) MJPEG')
    if c['family'] not in FAMILIES:
        raise ValueError('Familia AprilTag nao suportada')
    for key in ('max_frame_age_s', 'read_timeout_s', 'reconnect_s'):
        if not math.isfinite(camera[key]) or not .05 <= camera[key] <= 10:
            raise ValueError('Limite de camera invalido: '+key)
    k = np.asarray(camera['K'], dtype=float)
    d = np.asarray(camera['D'], dtype=float)
    if (k.shape != (3, 3) or not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0
        or not np.allclose(k[2], [0, 0, 1]) or abs(k[0, 1]) > 1e-8
        or d.ndim != 1 or len(d) not in (4, 5, 8, 12, 14) or not np.isfinite(d).all()):
        raise ValueError('Intrinsecos K/D invalidos')
    if any(type(camera[n]) is not int or not 16 <= camera[n] <= 8192 for n in ('width', 'height')):
        raise ValueError('Resolucao de calibracao invalida')
    matrix(camera['T_base_camera'], 'T_base_camera')
    if not camera.get('fixed_mount'):
        raise ValueError('Este backend exige camera rigidamente fixa no rover')
    delay = camera.get('latency_bound_s')
    if delay is not None and (not math.isfinite(delay) or not 0 <= delay <= 2):
        raise ValueError('latency_bound_s invalido')
    if control and (not c.get('validated') or delay is None):
        raise ValueError('AprilTag nao comissionado: medir K/D, extrinsecos, tags e atraso antes de validated: true')
    stations, names, ids = [], set(), set()
    for s in c['stations']:
        name = s['name']
        if not re.fullmatch(r'[A-Za-z0-9_-]+', name) or name in names:
            raise ValueError('Nome de estacao invalido/duplicado')
        dims = np.asarray(s['dimensions_m'], float)
        if dims.shape != (3,) or not np.isfinite(dims).all() or np.min(dims) <= 0:
            raise ValueError('Dimensoes da estacao invalidas')
        far, near = s['approach_gps_4m'], s['approach_gps_2m']
        for pt in (far, near):
            if len(pt) != 2 or not all(math.isfinite(v) for v in pt) or not -90 < pt[0] < 90 or not -180 <= pt[1] <= 180:
                raise ValueError('GPS invalido')
        distance, heading = distance_and_bearing(far, near)
        if abs(distance-2) > .10:
            raise ValueError('Pontos de aproximacao devem distar 2 m')
        _, backward = distance_and_bearing(near, far)
        entry = destination(near, (backward+180) % 360, 2)
        center = destination(near, (backward+180) % 360, 2+dims[0]/2)
        if not s['tags']:
            raise ValueError('Estacao sem AprilTags')
        for tag in s['tags']:
            if type(tag['id']) is not int or tag['id'] < 0 or tag['id'] in ids:
                raise ValueError('ID AprilTag invalido/duplicado')
            if not math.isfinite(tag['size_m']) or not .01 <= tag['size_m'] <= 2:
                raise ValueError('Tamanho da tag invalido')
            matrix(tag['T_station_tag'], 'T_station_tag')
            ids.add(tag['id'])
        stations.append(dict(nome=name, latitude=center[0], longitude=center[1],
            ponto_4m=dict(latitude=far[0], longitude=far[1]),
            ponto_2m=dict(latitude=near[0], longitude=near[1]),
            entrada=dict(latitude=entry[0], longitude=entry[1]),
            azimute_entrada_graus=heading, rumo_entrada_graus=heading,
            dimensoes_internas=dims.tolist(), distancia_alvo_parede_m=float(dims[0]/2),
            apriltags=s['tags']))
        names.add(name)
    if not stations:
        raise ValueError('Cadastre ao menos uma estacao')
    c['registry'] = stations
    return c
