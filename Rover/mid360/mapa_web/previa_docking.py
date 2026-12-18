"""Prévia passiva para os ensaios do mapScan. Executada uma vez na Raspberry."""
import hashlib
import json
import math
import time


def saved_route(cloud, rows, pose, station, radius, *, avoidance=True):
    """Passive preview in the native grid of the saved map."""
    import numpy as np
    from scipy.ndimage import distance_transform_edt, label
    from scipy.spatial import cKDTree
    from acesso_p2 import clear_segment, first_axis_contact, direct_path, floor_radius
    from cobertura import covered_segment, footprint_mask, from_runs
    from localizacao_xy import Percurso
    from navegacao import CELL, grid_path

    xy = np.asarray(pose[:2])
    entry = Percurso(station['goal'],station['wall'],require_p1=True)
    p2,p1,dest = np.asarray(entry.points)
    floor = from_runs(rows)
    survey_radius = floor_radius(radius)
    result = dict(start=xy.tolist(), references=entry.points, via=[], last=None, goal=None,
                  waiting=False, blocked=None, partial=None, map_only=True)
    def blocked(message):
        result.update(blocked=message, via=[], last=None, goal=None)
        return result

    if not floor:
        return blocked('O mapa salvo não contém cobertura de piso. Mapeie e salve por ID.')
    if math.dist(xy,p2)>30.:
        return blocked('P2 fora da janela de planejamento de 30 m.')
    try:
        entry.select_start(pose)
        if not avoidance:
            path = direct_path(entry, pose, station['wall'], radius)
            vertices = [xy,*path]
            if not all(covered_segment(floor,a,b,survey_radius) for a,b in zip(vertices,vertices[1:])):
                return blocked('Trajeto direto atravessa piso desconhecido no mapa.')
            result.update(via=path[:-1], last='P1 obrigatório', goal=path[-1])
            return result
    except ValueError as exc:
        return blocked(str(exc))
    limits = np.floor(np.array([xy,p2,p1,dest])/CELL).astype(int)
    lo = limits.min(axis=0)-math.ceil(30./CELL)
    hi = limits.max(axis=0)+math.ceil(30./CELL)
    indices = np.array(list(floor))-lo
    indices = indices[((indices>=0)&(indices<=hi-lo)).all(axis=1)]
    known = np.zeros(tuple(hi-lo+1),bool)
    known[tuple(indices.T)] = True
    corridor = footprint_mask(known,survey_radius)
    obstacles = cKDTree(cloud[:,:2])
    usable = np.argwhere(corridor)
    if len(usable):
        centres = (usable+lo+.5)*CELL
        corridor[tuple(usable.T)] = obstacles.query(centres)[0] > radius+CELL/math.sqrt(2)
    if entry.index == 0:
        # Reserve the station itself during the approach, including the footprint.
        ii,jj = np.ogrid[:known.shape[0],:known.shape[1]]
        rear = station['wall']['center']
        axis = entry.arrival.axis
        dx,dy = (ii+lo[0]+.5)*CELL-rear[0],(jj+lo[1]+.5)*CELL-rear[1]
        depth = -(dx*axis[0]+dy*axis[1])
        side = -dx*axis[1]+dy*axis[0]
        reserved = ((depth>=-CELL/2)&(depth<=(rear[:2]-p1)@axis+CELL/2)&
                    (np.abs(side)<=station['wall']['width_m']/2+CELL/2))
        allowed = corridor & (distance_transform_edt(~reserved)*CELL > radius+math.sqrt(2)*CELL)
        def cell(point):
            return tuple(np.floor(point/CELL).astype(int)-lo)
        start = cell(xy)
        if not allowed[start]:
            return blocked('A partida está sem corredor mapeado com a folga do rover.')
        regions,_ = label(allowed)
        join = first_axis_contact(xy,p2,p1,allowed,corridor,lo)
        if join is None:
            join = p2
        if regions[start]!=regions[cell(join)]:
            join = next((point for point in p2+np.arange(CELL,math.dist(p2,p1)-.4,CELL)[:,None]*axis
                         if regions[cell(point)]==regions[start] and clear_segment(corridor,lo,point,p1)),None)
            if join is None:
                return blocked('Dijkstra não encontrou conexão pelo piso livre até P2 ou a retomada do eixo.')
        chain = grid_path(allowed,start,cell(join),lo)
        vertices = [xy,*chain,join]
        i = 0
        while i<len(vertices)-1:
            j = i+1
            if not clear_segment(allowed,lo,vertices[i],vertices[j]):
                return blocked('O caminho até P2 perde a folga entre duas células.')
            while j+1<len(vertices) and clear_segment(allowed,lo,vertices[i],vertices[j+1]):
                j+=1
            result['via'].append(list(vertices[j]))
            i=j
        result['last'] = 'P2' if np.array_equal(join,p2) else 'Retomada do eixo'
    else:
        join=entry.axis_target(pose)
        if not clear_segment(corridor,lo,xy,join):
            return blocked("A interceptação do eixo não tem folga mapeada.")
        result["via"].append(join.tolist())

    # Check the continuous station axis at the actual coordinates. The point-to-
    # obstacle distance changes by at most the distance between samples.
    length=math.dist(join,dest)
    axis_points=np.linspace(join,dest,max(2,1+math.ceil(length/.025)))
    clearance=obstacles.query(axis_points)[0]
    half_step=length/(len(axis_points)-1)/2
    for i,(a,b) in enumerate(zip(axis_points,axis_points[1:])):
        if not covered_segment(floor,a,b,survey_radius):
            reason='o piso medido não cobre a largura do rover'
        elif min(clearance[i],clearance[i+1]) <= radius+half_step:
            reason='há um retorno da nuvem dentro da margem de proteção'
        else:
            continue
        message=f'Eixo interrompido a {math.dist(a,dest):.2f} m da recarga: {reason}.'
        if i:
            result['via'].append(a.tolist())
            result['last']='Limite do trecho livre'
        if not result['via']:
            return blocked(message)
        result['partial']=message
        return result
    result['via'].append(p1.tolist())
    result['last']='P1 obrigatório'
    result['goal']=dest.tolist()
    return result


def live_layer(layer, saved_pose, raw):
    yaw=raw[3]-saved_pose[3]
    c,s=math.cos(yaw),math.sin(yaw)
    def local(point):
        x,y=point[0]-saved_pose[0],point[1]-saved_pose[1]
        return [raw[0]+c*x-s*y,raw[1]+s*x+c*y]
    return dict(layer,start=local(layer['start']),via=[local(p) for p in layer['via']],
                references=[local(p) for p in layer['references']],
                goal=local(layer['goal']) if layer['goal'] is not None else None)


def main():
    import sys
    sys.path.insert(0, '/opt/mapa')
    from acesso_p2 import protection_radius, avoidance_enabled, floor_radius
    from dominio_ros import domain
    from missao_tag import nearest_order
    from ordem_xy import active_map, decode, map_stations
    from saida_dock import Monitor

    with domain('mapscan_previa_estacao', 21) as node:
        meta, _ = nearest_order(Monitor(node), lambda: True)
    _, path = active_map()
    packet = path.read_bytes()
    if hashlib.sha256(packet).hexdigest() != meta['reference_sha256']:
        raise ValueError('O mapa ativo na Raspberry mudou. Calcule a prévia novamente.')
    saved, cloud = decode(packet)
    radius = protection_radius(saved['exclusion'], docking=True)
    station = map_stations(saved)[str(meta['tag_id'])]
    avoidance = avoidance_enabled()
    layer = saved_route(cloud,saved.get('floor_runs',[]),meta['map_pose'],station,radius,avoidance=avoidance)
    print(json.dumps(dict(stamp=time.time(),tag=meta['tag_id'],map_name=saved.get('map'),
                          obstacle_avoidance=avoidance,protection_radius=radius,
                          floor_radius=floor_radius(radius),raw=meta['pose'],saved=layer,
                          live=live_layer(layer,meta['map_pose'],meta['pose'])), allow_nan=False))


if __name__ == '__main__':
    try:
        main()
    except ValueError as exc:
        raise SystemExit(str(exc))
