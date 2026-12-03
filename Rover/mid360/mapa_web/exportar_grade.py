"""Exporta a projeção de um PLY do mapa web em PGM/YAML para mapas ROS."""
import argparse
import os
import tempfile
from pathlib import Path

import numpy as np
from servidor import load_points


def export(path, floor, clearance, resolution):
    points = load_points(path)
    z = points[:, 2] - floor
    ground = np.abs(z) <= .05
    obstacle = (z > .05) & (z <= clearance)
    if not ground.any():
        raise ValueError('Nenhum retorno na altura do piso indicada.')
    indices = np.floor(points[:, :2]/resolution).astype(np.int64)
    keep = ground | obstacle
    origin = indices[keep].min(axis=0)
    width, height = indices[keep].max(axis=0) - origin + 1
    if int(width)*int(height) > 16000000:
        raise ValueError('Grade muito grande. Aumente a resolução em metros/célula.')
    grid = np.full((height, width), 205, dtype=np.uint8)
    x, y = (indices-origin).T
    grid[height-1-y[ground], x[ground]] = 254
    grid[height-1-y[obstacle], x[obstacle]] = 0
    output = Path(tempfile.mkdtemp(prefix=path.stem+'-grade-', dir=path.parent))
    (output/'mapa.pgm').write_bytes(f'P5\n{width} {height}\n255\n'.encode()+grid.tobytes())
    ox, oy = origin*resolution
    (output/'mapa.yaml').write_text(
        f'image: mapa.pgm\nmode: trinary\nresolution: {resolution}\n'
        f'origin: [{ox}, {oy}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return output/'mapa.yaml'


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('arquivo', type=Path)
    parser.add_argument('--piso-z', required=True, type=float, help='Altura do piso em camera_init (m)')
    parser.add_argument('--altura', required=True, type=float, help='Faixa de obstáculos acima do piso (m)')
    parser.add_argument('--resolucao', type=float, default=.10)
    a = parser.parse_args()
    if not np.isfinite([a.piso_z,a.altura,a.resolucao]).all() or a.altura<=.05 or a.resolucao<=0:
        parser.error('Confira as alturas e a resolução.')
    print(export(a.arquivo, a.piso_z, a.altura, a.resolucao))
