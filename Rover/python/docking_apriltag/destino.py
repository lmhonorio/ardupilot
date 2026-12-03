"""Geometria do docking com distância medida a partir da origem de medição do MID360."""
import math
import cv2
import numpy as np

DISTANCIA = .20
TOL_DIST = .015
TOL_LATERAL = .025
TOL_RUMO = math.radians(3)


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def rot(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s], [s, c]])


def plano_da_tag(points, pixels, camera, lidar):
    """A imagem delimita o quadrilátero; somente retornos reais determinam o plano."""
    # Raw MID360 is upside down, X forward.
    origin = np.asarray(camera['T_base_camera'], float)[:3,3] - lidar
    center, normal, _, _ = centro_no_plano(np.asarray(points, float)*[1.,-1.,-1.], pixels, camera, origin)
    return center, normal


def centro_no_plano(xyz, pixels, camera, origin):
    """Centro óptico do marcador sobre o plano LiDAR; XYZ no referencial FLU da base, origem no LiDAR."""
    T = np.asarray(camera['T_base_camera'], float)
    corners = cv2.undistortPoints(np.asarray(pixels, float).reshape(4,1,2),
                                  np.asarray(camera['K'], float), np.asarray(camera['D'], float)).reshape(4,2)
    optical = (xyz-origin) @ T[:3,:3]
    front = np.isfinite(optical).all(axis=1) & (optical[:,2]>.01)
    xyz, optical = xyz[front], optical[front]
    uv = optical[:,:2]/optical[:,2,None]
    edges = np.roll(corners,-1,axis=0)-corners
    rel = uv[:,None,:]-corners
    cross = edges[:,0]*rel[:,:,1]-edges[:,1]*rel[:,:,0]
    inside = np.all(cross>=0,axis=1) | np.all(cross<=0,axis=1)
    patch = xyz[inside]
    if len(patch)<12 or np.any(np.ptp(uv[inside],axis=0)<.45*np.ptp(corners,axis=0)):
        raise ValueError('MID360: cobertura insuficiente no quadrilátero da tag')
    center = patch.mean(axis=0)
    _,spread,vectors = np.linalg.svd(patch-center,full_matrices=False)
    normal = vectors[-1]
    if spread[1]/math.sqrt(len(patch))<.012 or np.max(abs((patch-center)@normal))>.012:
        raise ValueError('MID360: retornos sem plano único bem definido')
    if normal@center>0: normal=-normal
    # Intersection of the two image diagonals gives the physical center ray.
    h = np.column_stack([corners,np.ones(4)])
    ray = np.cross(np.cross(h[0],h[2]),np.cross(h[1],h[3]))
    if abs(ray[2])<1e-12:raise ValueError('Quadrilátero degenerado')
    direction = T[:3,:3] @ (ray/ray[2])
    if normal@direction>=-.4:raise ValueError('Tag excessivamente oblíqua')
    scale = ((center-origin)@normal)/(normal@direction)
    if scale<=0:raise ValueError('Plano atrás da câmera')
    directions = h @ T[:3,:3].T
    denom = directions @ normal
    if np.any(denom >= -1e-6):
        raise ValueError('Canto da tag fora do plano visível')
    outline = origin + directions * (((center-origin) @ normal) / denom)[:, None]
    return origin+scale*direction, normal, patch, outline


def objetivo(center, normal, pose):
    """Centro da tag e normal em FLU com origem no LiDAR; pose do LiDAR no mapa."""
    if abs(normal[2]) > math.sin(math.radians(12)):
        raise ValueError('A tag deve estar na parede vertical da estação')
    horizontal = np.linalg.norm(normal[:2])
    inward = -normal[:2]/horizontal
    left = np.array([-inward[1], inward[0]])
    yaw = math.atan2(inward[1], inward[0])
    offset = (DISTANCIA + normal[2]*center[2])/horizontal
    target = center[:2] - inward*offset
    goal = pose[:2] + rot(pose[3]) @ target
    return (goal, wrap(pose[3]+yaw), float(-normal@center),
            float(-left@center[:2]), yaw)


def conferir_folga(width, radius):
    if not math.isfinite(radius) or radius<=0:
        raise ValueError('Raio de proteção inválido')
    if width<=2*radius or DISTANCIA-TOL_DIST<=radius:
        raise ValueError(f'Docking inviável: vão {width:.2f} m, raio protegido {radius:.2f} m '
                         f'e alvo a {DISTANCIA:.2f} m da parede pelo MID360')


def dentro_da_tolerancia(gap, lateral, yaw):
    return abs(gap-DISTANCIA)<=TOL_DIST and abs(lateral)<=TOL_LATERAL and abs(yaw)<=TOL_RUMO


def conferir_modo(mode, armed, fase, modo_anterior=None):
    if not armed:
        raise ValueError('Docking cancelado: rover desarmado')
    if fase == 'preparo':
        return
    if mode == 'GUIDED' or (fase == 'transicao' and mode == modo_anterior):
        return
    raise ValueError(f'Docking cancelado: modo {mode} durante {fase}')


def ajuste_final(gap, lateral, yaw):
    if gap < DISTANCIA-TOL_DIST:
        raise ValueError('Passou da distância final; parada para conferência')
    if abs(lateral)>.10 or abs(yaw)>math.radians(20):
        raise ValueError('Fora do corredor de entrada')
    if gap<=DISTANCIA+TOL_DIST and not dentro_da_tolerancia(gap,lateral,yaw):
        raise ValueError('Na distância final, mas fora do alinhamento; parada')
    correction = math.atan2(-lateral, max(.12, gap-DISTANCIA))
    w = float(np.clip(1.2*(yaw+correction), -.25,.25))
    v = min(.08, max(0.,.45*(gap-DISTANCIA))) if abs(yaw+correction)<.18 else 0.
    return v,w
