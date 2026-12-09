"""Localização de visualização: varredura FAST-LIO atual no PLY escolhido no PC."""
import json
import math
import threading
import time
from collections import OrderedDict

import numpy as np
from scipy.ndimage import distance_transform_edt, maximum_filter
from scipy.signal import fftconvolve

from localizacao_xy import Localizacao, transform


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


class SavedViews:
    def __init__(self, folder, live):
        self.live, self.folder = live, folder
        self.cache = OrderedDict()
        self.lock = threading.Lock()

    def locate(self, name):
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
            key = (name, collection)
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
