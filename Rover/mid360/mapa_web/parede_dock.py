"""Registro do marcador no centro da face interna do fundo, no mapa do PC."""
import math

import numpy as np


def dot(points, vector):
    return np.einsum('...i,i->...', points, vector)


def vertical_planes(points):
    """Extract finite vertical faces; floor and roof cannot win the fit."""
    rng = np.random.default_rng(733)
    remaining = points
    planes = []
    for _ in range(10):
        if len(remaining) < 36:
            break
        best_count = 0
        for sample in rng.integers(0, len(remaining), (240, 3)):
            a, b, c = remaining[sample]
            n = np.cross(b-a, c-a)
            length = np.linalg.norm(n)
            if length < .025 or abs(n[2]) > .23 * length:
                continue
            mask = np.abs(dot(remaining-a, n/length)) < .035
            count = np.count_nonzero(mask)
            if count > best_count:
                best_count, best = count, mask
        if best_count < 25:
            break
        face = remaining[best]
        mid = np.mean(face, axis=0)
        _, _, axes = np.linalg.svd(face-mid, full_matrices=False)
        n = axes[-1]
        mask = np.abs(dot(remaining-mid,n)) < .035
        face, remaining = remaining[mask], remaining[~mask]
        if abs(n[2]) < .23 and np.ptp(face[:,2]) > .24:
            planes.append((mid,n,face))
    return planes


def calibrar_parede(mapped, scans, rover, guess, size):
    """Require the back plane and both adjacent sides, with vertical extent in raw scans."""
    eye = np.asarray(rover[:3])
    guess = np.asarray(guess)
    sight = guess[:2]-eye[:2]
    distance = np.linalg.norm(sight)
    if distance < .15 or not math.isfinite(distance):
        raise ValueError('Direção do dock indefinida')
    sight /= distance
    def crop(points):
        xy = points[:,:2]-guess[:2]
        return points[(abs(dot(xy,sight)) < max(1.6, .38*distance)) &
                      (abs(dot(xy,[-sight[1],sight[0]])) < 1.8) &
                      (abs(points[:,2]-guess[2]) < 1.8)]
    raw = np.concatenate([crop(scan) for scan in scans]) if len(scans) else np.empty((0,3))
    points = np.vstack((crop(mapped),raw))
    _, idx = np.unique(np.floor(points/.045).astype(int), axis=0, return_index=True)
    planes = vertical_planes(points[idx])
    candidates = []
    for mid, normal, face in planes:
        if dot(eye-mid,normal)<0:
            normal = -normal
        if -dot(normal[:2],sight)<.62:
            continue
        across = np.cross([0.,0.,1.],normal)
        across /= np.linalg.norm(across)
        up = np.cross(normal,across)
        lateral = dot(face-mid,across)
        visible_width = np.percentile(lateral,[1,99])
        edges = []
        for side, sn, pts in planes:
            cosine = dot(sn,across)
            if abs(cosine)<.92:
                continue
            depth = dot(pts-mid,normal)
            near = pts[(depth > .055)&(depth < 1.45)]
            if len(near)<12 or np.min(abs(depth))>.15 or np.ptp(dot(near-mid,normal)) < .22:
                continue
            edges.append(dot(side-mid,sn)/cosine)
        # The two enclosing sides are adjacent. Spanning an intervening
        # vertical partition would join the dock to a neighboring bay.
        edges.sort()
        for left,right in zip(edges,edges[1:]):
            width = right-left
            if not max(.32,size*1.5)<width<2.6:
                continue
            if left < visible_width[0]-.12 or right > visible_width[1]+.12:
                continue
            # Both side intersections must bound the camera's sightline at the back.
            ray = guess-eye
            denom = dot(ray,normal)
            if denom >= -.1:
                continue
            intersection = eye + ray*(dot(mid-eye,normal)/denom)
            x = dot(intersection-mid,across)
            if not left-.05 <= x <= right+.05:
                continue
            raw_face = raw[np.abs(dot(raw-mid,normal))<.045]
            u = dot(raw_face-mid,across)
            h = dot(raw_face-mid,up)
            # The web map cuts off low returns. Estimate both edges from the
            # full scans in independent strips across the interior of the wall.
            limits = []
            breaks = np.linspace(left+.04, right-.04, 5)
            for a,b in zip(breaks,breaks[1:]):
                heights = h[(u>=a)&(u<b)]
                if len(heights)>=8:
                    limits.append(np.percentile(heights,[1,99]))
            if len(limits)<3:
                continue
            bottom,top = np.median(limits,axis=0)
            if top-bottom < max(.30,1.5*size) or np.any(np.median(abs(limits-np.array([bottom,top])),axis=0)>.10):
                continue
            center = mid + (left+right)*.5*across + (bottom+top)*.5*up
            if abs(dot(intersection-center,up))>(top-bottom)/2+.10:
                continue
            candidates.append(dict(center=center.tolist(), across=across.tolist(), up=up.tolist(),
                                   width_m=float(width), height_m=float(top-bottom)))
    if len(candidates)!=1:
        raise ValueError('Fundo do dock ambíguo ou incompleto: enquadre o fundo e as duas laterais '
                         'e acumule varreduras da altura da parede antes de calibrar.')
    return candidates[0]


def face_overlay(wall, mapped, scans, visual_corners, size):
    center, across, up = (np.asarray(wall[k]) for k in ('center','across','up'))
    normal = np.cross(across,up)
    edge = np.asarray(visual_corners[1])-visual_corners[0]
    roll = math.atan2(dot(edge,up),dot(edge,across))
    right = math.cos(roll)*across+math.sin(roll)*up
    vertical = np.cross(normal,right)
    if vertical[2]<0:
        vertical = -vertical
    def rectangle(x,y,w,h):
        return (center + np.array([[-1,1],[1,1],[1,-1],[-1,-1]]) @
                np.stack([x*w/2,y*h/2])).tolist()
    inside = []
    for points in (mapped,*scans):
        d = points-center
        mask = (abs(dot(d,normal))<=.035)&(abs(dot(d,right))<=size/2)&(abs(dot(d,vertical))<=size/2)
        inside.extend(points[mask].round(4).tolist())
    return dict(points=inside, corners=rectangle(right,vertical,size,size), depth='parede',
                wall=wall, wall_corners=rectangle(across,up,wall['width_m'],wall['height_m']))


def confirmar_parede_cadastrada(wall, scans, pose, guess, *, registrada=False):
    """Confirm the back plane; constrain its sides by registration or wall returns."""
    center, across, up = (np.array(wall[k],dtype=float) for k in ('center','across','up'))
    normal = np.cross(across,up)
    eye = np.array(pose[:3])
    width, height = wall['width_m'], wall['height_m']
    if (eye-center) @ normal <= .45:
        raise ValueError('Rover fora da abertura cadastrada')
    if guess is None and not registrada:
        raise ValueError('Estação sem direção óptica ou registro no mapa')
    if guess is not None:
        ray = np.asarray(guess)-eye
        den = ray @ normal
        if den >= -.12:
            raise ValueError('A tag não está sendo vista pela abertura cadastrada')
        t = ((center-eye) @ normal)/den
        intersection = eye+t*ray
        if (t <= 0 or abs((intersection-center)@across) > min(.28,width*.32) or
                abs((intersection-center)@up) > min(.30,height*.40)):
            raise ValueError('Direção da tag diverge do centro da parede cadastrada')
    basis = np.column_stack([across,up,normal])
    patches = []
    for scan in scans:
        local = (scan-center) @ basis
        near = ((abs(local[:,0]) < width/2+.12) & (abs(local[:,1]) < height/2+.1) &
                (local[:,2]>-.12) & (local[:,2]<1.15))
        patches.append(local[near])
    if not patches:
        raise ValueError('Sem varreduras da parede')
    patch = np.concatenate(patches)
    _,idx = np.unique(np.floor(patch/.035).astype(int),axis=0,return_index=True)
    x,z,d = patch[idx].T
    back = (abs(x)<width*.46) & (abs(z)<height*.46) & (abs(d)<.095)
    if back.sum()<35 or np.ptp(x[back])<width*.65 or np.ptp(z[back])<height*.55:
        raise ValueError('Retornos insuficientes no fundo da estação cadastrada')
    # Fit the back normal and exclude neighboring surfaces with a different slope.
    design = np.c_[x[back],z[back],np.ones(back.sum())]
    slope, tilt, offset = np.linalg.lstsq(design,d[back],rcond=None)[0]
    if math.hypot(slope,tilt)>.09 or np.median(abs(design@[slope,tilt,offset]-d[back]))>.025:
        raise ValueError('Plano do fundo diverge da parede cadastrada')
    if registrada:
        # Lateral position and yaw already constrained by the whole environment.
        return dict(wall,center=(center+normal*offset).tolist())
    edges = []
    for side in (-1,1):
        mask = (abs(x-side*width/2)<.085) & (abs(z)<height*.5) & (d>.09) & (d<1.1)
        if mask.sum()<14 or np.ptp(d[mask])<.23 or np.min(d[mask])>.28 or np.ptp(z[mask])<.18:
            raise ValueError('Cobertura insuficiente nas duas laterais da estação cadastrada')
        edges.append(float(np.median(x[mask])))
    if abs(edges[1]-edges[0]-width)>.085:
        raise ValueError('Largura medida diverge do cadastro')
    n = normal-slope*across-tilt*up
    n /= np.linalg.norm(n)
    a = np.cross([0.,0.,1.],n)
    a /= np.linalg.norm(a)
    return dict(wall,center=(center+normal*offset+across*np.mean(edges)).tolist(),
                across=a.tolist(),up=np.cross(n,a).tolist(),width_m=edges[1]-edges[0])


def parede_por_registro(wall, reference, scans, guess, exclusion):
    from localizacao_xy import Localizacao
    registration = Localizacao(reference)
    latest = scans[-1][0]
    recent = [scan for scan in scans if latest-scan[0]<1.8]
    if len(recent)<3:
        raise ValueError('Aguardando três varreduras recentes para registrar a estação')
    for scan in recent[-3:]:
        registration.match(scan[1],scan[2],exclusion)
    dx,dy,yaw = registration.correction
    c,s = math.cos(yaw),math.sin(yaw)
    inverse = np.array([[c,s,0],[-s,c,0],[0,0,1]])
    aligned = dict(wall,center=(inverse@(np.array(wall['center'])-[dx,dy,0])).tolist(),
                   across=(inverse@wall['across']).tolist(),up=(inverse@wall['up']).tolist())
    return confirmar_parede_cadastrada(aligned,[scan[1] for scan in scans],
                                       scans[-1][2],guess,registrada=True)
