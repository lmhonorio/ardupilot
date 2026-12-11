"""Localização de visualização: varredura FAST-LIO atual no PLY escolhido no PC."""
import json
import hashlib
import math
import threading
import time
import uuid
from collections import OrderedDict

import numpy as np
from scipy.ndimage import distance_transform_edt, maximum_filter
from scipy.signal import fftconvolve

from localizacao_xy import Localizacao, transform
import ordem_xy as orders


class MapSelection:
    """Referência escolhida no PC e revisão confirmada para o docking na Pi."""

    def __init__(self, folder, onboard):
        self.folder, self.onboard = folder, onboard
        self.condition = threading.Condition()
        self.current = dict(name='', revision=0, message='')
        self.closed = False
        self.worker = threading.Thread(target=self.run, daemon=True, name='selecionar-mapa')
        self.worker.start()

    def view(self):
        with self.condition:
            return self.current.copy()

    def select(self, name):
        with self.condition:
            self.current = dict(name=name, revision=self.current['revision']+1,
                                message='Verificando mapa de docking…' if name else '')
            self.condition.notify_all()
            return self.view()

    def close(self):
        with self.condition:
            self.closed = True
            self.condition.notify_all()

    def run(self):
        from servidor import load_points
        handled = 0
        while True:
            with self.condition:
                self.condition.wait_for(lambda: self.closed or self.current['revision'] != handled)
                if self.closed:
                    return
                name, handled = self.current['name'], self.current['revision']
            if not name:
                continue
            try:
                if not self.onboard:
                    raise ValueError('Modo offline. Mapa disponível apenas no PC.')
                metadata = self.folder/(name+'.json')
                track = json.loads(metadata.read_bytes()) if metadata.exists() else {}
                meta = dict(track.get('docking') or {})
                if meta.get('map_id', track.get('map_id')) is None:
                    raise ValueError('Mapa sem ID de estação. Cadastro de docking preservado.')
                if not (meta.get('stations') or meta.get('charging_point') or meta.get('wall')):
                    raise ValueError('Mapa sem parede calibrada. Cadastro de docking preservado.')
                key = orders.map_id(meta.get('map_id', track.get('map_id')))
                if meta.get('collection') is None:
                    # Map saved with ID by the desktop in visualization-only mode.
                    meta.update(version=1, id=uuid.uuid4().hex, frame='camera_init',
                                collection=track['collection'], pose=track['pose'],
                                origin=track['origin'], yaw=track['yaw'], exclusion=track['exclusion'],
                                sign=-1 if track['mounting']=='invertida' else 1,
                                stamp=track['pose_stamp'], stable_seconds=10.)
                meta.update(kind='mapa', map_id=key, map=name)
                meta = orders.station_geometry(meta)
                data = orders.encode(meta, load_points(self.folder/(name+'.ply')))
                orders.decode(data)
                orders.map_stations(meta)
                digest = hashlib.sha256(data).hexdigest()
                while True:
                    with self.condition:
                        if self.closed or self.current['revision'] != handled:
                            break
                    try:
                        reply = json.loads(self.onboard.remote_command(['selecionar-mapa', digest], data))
                        if reply.get('sha256') != digest or reply.get('map_id') != key:
                            raise ValueError('Revisão não confirmada pela Raspberry')
                    except ValueError as exc:
                        with self.condition:
                            if self.current['revision'] == handled:
                                self.current['message'] = f'Docking pendente · {exc}. Nova tentativa em 5 s.'
                                self.condition.wait_for(lambda: self.closed or self.current['revision'] != handled, 5)
                        continue
                    with self.condition:
                        if self.current['revision'] == handled:
                            self.current['message'] = f'Docking na Raspberry · mapa ID {key} confirmado.'
                    break
            except (ValueError, OSError, TypeError, KeyError, IndexError) as exc:
                with self.condition:
                    if self.current['revision'] == handled:
                        self.current['message'] = str(exc)


class SavedReference:
    def __init__(self, points, track, live):
        meta = track.get('docking') or {}
        if (meta.get('frame', 'camera_init') != 'camera_init' or
                meta.get('sign', live.axis_sign) != live.axis_sign or
                track.get('mounting', 'invertida' if live.axis_sign == -1 else 'normal') !=
                ('invertida' if live.axis_sign == -1 else 'normal')):
            raise ValueError('Montagem do LiDAR incompatível com o mapa salvo.')
        if len(points) < 45 or not np.isfinite(points).all():
            raise ValueError('Mapa salvo sem pontos suficientes para localizar o rover.')
        self.reg = Localizacao(points)
        self.track = track
        self.base = np.zeros(3)
        self.dz = 0.
        self.dyaw = meta.get('yaw', track.get('yaw', live.yaw_offset))-live.yaw_offset
        self.saved_pose = track.get('pose') or meta.get('pose')
        self.exclusion = max(live.exclusion, track.get('exclusion', 0.))
        self.grid = None
        self.last_search = -math.inf
        self.count = 0
        self.stamp = None
        self.result = None

    def seeds(self, scan, pose):
        # Correlate horizontal occupancy over translations and headings; ICP validates in 3D.
        cell = .24
        if self.grid is None:
            xy = np.floor(self.reg.tree.data[:, :2]/cell).astype(int)
            self.low = xy.min(axis=0)
            xy -= self.low
            shape = xy.max(axis=0)+1
            if max(shape) > 1024 or np.prod(shape) > 180000:
                raise ValueError('Mapa extenso demais para busca global; aproxime a origem FAST-LIO.')
            occupied = np.zeros(shape, dtype=bool)
            occupied[tuple(xy.T)] = True
            self.grid = np.exp(-.6*distance_transform_edt(~occupied)**2).astype('f')
        rel = scan[:, :2]-pose[:2]
        ranges = np.linalg.norm(rel,axis=1)
        rel = rel[(ranges > max(.65,self.exclusion)) & (ranges < 10) & (scan[:,2] >= pose[2]-.20)]
        if len(rel)<45:
            raise ValueError('Varredura insuficiente para localizar no mapa salvo.')
        _, indices = np.unique(np.floor(rel/.10).astype(int), axis=0, return_index=True)
        rel = rel[indices]
        candidates = []
        for deg in range(0,360,5):
            yaw = math.radians(deg)
            rot = np.array([[math.cos(yaw), math.sin(yaw)],[-math.sin(yaw), math.cos(yaw)]])
            bins = np.unique(np.floor(rel@rot/cell).astype(int),axis=0)
            low = bins.min(axis=0)
            bins -= low
            kernel = np.zeros(bins.max(axis=0)+1,dtype='f')
            kernel[tuple(bins.T)] = 1.
            score = fftconvolve(self.grid,kernel[::-1,::-1],mode='full')/len(bins)
            peaks = np.argwhere((score==maximum_filter(score, size=5)) & (score>.35))
            for i in sorted(peaks, key=lambda k: score[tuple(k)], reverse=True)[:4]:
                center = (self.low+i-np.array(kernel.shape)+1-low)*cell
                delta = center-np.asarray(pose[:2])@rot
                candidates.append((float(score[tuple(i)]), center, [*delta, yaw]))
        selected = []
        for score, center, seed in sorted(candidates,key=lambda v:-v[0]):
            if all(np.linalg.norm(center-c)>.4 or
                   abs(math.remainder(seed[2]-s[2],2*math.pi))>math.radians(12)
                   for c,s in selected):
                selected.append((center,seed))
                if len(selected)>=12:
                    break
        return [s for _,s in selected]

    def match(self, scan, raw):
        shifted = transform(scan, self.base)
        shifted[:,2] += self.dz
        xyz = transform(np.asarray([raw[:3]]), self.base)[0]
        xyz[2] += self.dz
        return self.reg.match(shifted, [*xyz, raw[3]+self.dyaw+self.base[2]], self.exclusion)

    def locate(self, sample, collection, trail):
        ts, scan, raw = sample
        if ts != self.stamp:
            self.stamp = ts
            try:
                try:
                    pose, residual = self.match(scan,raw)
                except ValueError:
                    if time.monotonic()-self.last_search < 5:
                        raise
                    self.last_search = time.monotonic()
                    fits = []
                    for seed in self.seeds(scan,raw):
                        self.base = np.asarray(seed)
                        self.dz = self.saved_pose[2]-raw[2] if self.saved_pose else 0.
                        self.reg.correction = np.zeros(3)
                        try:
                            p,r = self.match(scan,raw)
                            fits.append((r,p,self.base.copy(),self.reg.correction.copy()))
                        except ValueError:
                            continue
                    if not fits:
                        raise ValueError('Sem correspondência suficiente com o mapa salvo.')
                    fits.sort(key=lambda f:f[0])
                    residual,pose,self.base,self.reg.correction = fits[0]
                    if any(r < residual+.015 and (math.dist(p[:2],pose[:2])>.4 or
                           abs(math.remainder(p[3]-pose[3],2*math.pi))>.20) for r,p,_,_ in fits[1:]):
                        raise ValueError('Localização ambígua; observe outra parte do ambiente.')
                    self.count = 0
                pose[3] = math.remainder(pose[3], 2*math.pi)
                self.count += 1
                self.result = (dict(pose=pose,residual=residual, message='Rover localizado') if self.count>=2
                               else dict(pose=None,message='Confirmando posição com outra varredura…'))
            except ValueError as exc:
                self.count = 0
                self.base = np.zeros(3)
                self.dz = 0.
                self.reg.correction = np.zeros(3)
                self.result = dict(pose=None,message=str(exc))
        result = dict(self.result, collection=collection, trail=[])
        if result['pose'] is not None and trail:
            path = transform(np.asarray(trail, dtype=float),self.base)
            path[:,2] += self.dz
            result['trail'] = transform(path,self.reg.correction).tolist()
        return result

    def inverse_frame(self):
        """Rigid transform from saved coordinates to this FAST-LIO session."""
        origin = transform(np.array([[*self.base[:2], self.dz]]), self.reg.correction)[0]
        yaw = self.base[2] + self.reg.correction[2]
        c, s = math.cos(yaw), math.sin(yaw)
        return origin, np.array([[c,-s,0], [s,c,0], [0,0,1]])

    def station_layer(self):
        origin, inverse = self.inverse_frame()
        meta = self.track.get('docking') or {}
        stations = orders.map_stations(dict(meta, map_id=meta.get('map_id', self.track.get('map_id'))))
        for entry in stations.values():
            xy = ((np.array(entry['goal']) - origin[:2]) @ inverse[:2,:2]).tolist()
            wall = entry['wall']
            if wall:
                entry['wall'] = dict(wall, center=((wall['center']-origin) @ inverse).tolist(),
                                     across=(wall['across'] @ inverse).tolist(), up=(wall['up'] @ inverse).tolist())
            entry['goal'] = xy
            if entry.get('charging_point'):
                entry['charging_point'] = dict(entry['charging_point'], xy=xy)
            entry['approach_points'] = orders.docking_points(xy, entry['wall'])
        return stations

    def live_layer(self, name):
        """Bring the archived geometry back to the current FAST-LIO frame."""
        origin, inverse = self.inverse_frame()
        def to_live(points):
            return (np.asarray(points, dtype=float) - origin) @ inverse

        points = to_live(self.reg.tree.data).astype('<f4')
        cells = dict(zip(map(tuple, np.floor(points/.10).astype(np.int64)), points))
        overlay = self.track.get('tag_overlay') or {}
        meta = self.track.get('docking') or {}
        wall = meta.get('wall') or overlay.get('wall')
        meta = orders.station_geometry(dict(meta, wall=wall))
        if wall:
            orders.check_wall(wall)
            wall = dict(wall, center=to_live(wall['center']).tolist(),
                        across=(wall['across'] @ inverse).tolist(), up=(wall['up'] @ inverse).tolist())
        charge = meta.get('charging_point') or {}
        xy = charge.get('xy') or meta.get('goal') or (overlay.get('destination') or [])[:2]
        goal = to_live([*xy,0.])[:2].tolist() if xy else None
        reference = dict(name=name, map_id=meta.get('map_id', self.track.get('map_id')),
                         wall=wall, goal=goal, stations=self.station_layer())
        if overlay.get('corners') and charge.get('source') != 'manual' and goal:
            display = dict(overlay, wall=wall, destination=[*goal, to_live(overlay['destination'])[2]])
            for field in ('corners','points','wall_corners'):
                if overlay.get(field):
                    display[field] = to_live(overlay[field]).tolist()
            reference['overlay'] = display
        return cells, reference


class SavedViews:
    def __init__(self, folder, live):
        self.live, self.folder = live, folder
        self.cache = OrderedDict()
        self.lock = threading.RLock()

    def locate(self, name, revision=0):
        from servidor import load_points
        with self.lock:
            live = self.live
            with live.lock:
                sample = live.latest_scan
                collection = live.collection
                received_at = live.updated
                trail = list(live.trail)
                if sample is None or live.updated is None or time.monotonic()-live.updated > 3:
                    return dict(pose=None,trail=[],message='Aguardando varredura e odometria recentes.')
            key = (name, collection, revision)
            if key not in self.cache:
                path = self.folder/(name+'.json')
                track = json.loads(path.read_bytes()) if path.exists() else {}
                self.cache[key] = SavedReference(load_points(self.folder/(name+'.ply')),track,live)
                if len(self.cache)>2:
                    self.cache.popitem(last=False)
            self.cache.move_to_end(key)
            result = self.cache[key].locate(sample,collection,trail)
            with live.lock:
                if live.collection != collection or time.monotonic()-received_at > 3:
                    return dict(pose=None,trail=[],message='Aguardando varredura da coleta atual.')
            return result

    def prepare_live(self, name, revision, collection):
        with self.lock:
            with self.live.lock:
                received_at = self.live.updated
            result = self.locate(name, revision)
            if result.get('collection') != collection or result['pose'] is None:
                raise ValueError(result['message'] if result['pose'] is None else 'A coleta mudou.')
            cells, reference = self.cache[name, collection, revision].live_layer(name)
            return cells, reference, received_at
