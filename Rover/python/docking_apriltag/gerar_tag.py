"""Generate a printable AprilTag; print the BLACK square at the configured size."""
import argparse
from pathlib import Path
import cv2
import numpy as np
from .config import load
from .detector import Detector


def printable_pdf(path, marker, size_m, station, family, tag_id):
    """Vector A4 PDF, fixed metric black square, with a one-cell quiet border."""
    mm=72/25.4; width=210*mm; height=297*mm; side=size_m*1000*mm
    cells=len(marker); cell=side/cells
    if side+2*cell>width:
        raise ValueError('Tag e margem branca nao cabem em A4; use um tamanho menor')
    x=(width-side)/2; y=(height-side)/2
    commands=['0 g']
    for row in range(cells):
        for col in range(cells):
            if marker[row,col]==0:
                commands.append('%.6f %.6f %.6f %.6f re f' % (x+col*cell,y+(cells-row-1)*cell,cell,cell))
    lines=[station+' / '+family+' / ID '+str(tag_id),
           'Imprimir a 100% - sem ajustar a pagina',
           'Quadrado preto: %.1f mm. Medir antes de usar.' % (size_m*1000)]
    for i,text in enumerate(lines):
        text=text.replace('\\','\\\\').replace('(','\\(').replace(')','\\)')
        commands.append('BT /F1 11 Tf 35 %.2f Td (%s) Tj ET' % (height-30-i*16,text))
    stream=('\n'.join(commands)+'\n').encode('ascii')
    objects=[b'<< /Type /Catalog /Pages 2 0 R >>',
             b'<< /Type /Pages /Kids [3 0 R] /Count 1 >>',
             ('<< /Type /Page /Parent 2 0 R /MediaBox [0 0 %.6f %.6f] /Resources << /Font << /F1 4 0 R >> >> /Contents 5 0 R >>'%(width,height)).encode(),
             b'<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>',
             ('<< /Length %d >>\nstream\n'%len(stream)).encode()+stream+b'endstream']
    pdf=bytearray(b'%PDF-1.4\n');offsets=[]
    for i,obj in enumerate(objects,1):
        offsets.append(len(pdf));pdf+=('%d 0 obj\n'%i).encode()+obj+b'\nendobj\n'
    start=len(pdf);pdf+=b'xref\n0 6\n0000000000 65535 f \n'
    for offset in offsets:pdf+=('%010d 00000 n \n'%offset).encode()
    pdf+=('trailer\n<< /Size 6 /Root 1 0 R >>\nstartxref\n%d\n%%%%EOF\n'%start).encode()
    Path(path).write_bytes(pdf)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',required=True);p.add_argument('--id',type=int,required=True)
    p.add_argument('--output',required=True)
    p.add_argument('--pdf',help='PDF A4 vetorial no tamanho fisico cadastrado')
    a=p.parse_args();c=load(a.config);d=Detector(c)
    tags=[t for s in c['registry'] for t in s['apriltags'] if t['id']==a.id]
    if len(tags)!=1:p.error('ID nao cadastrado')
    if hasattr(cv2.aruco,'generateImageMarker'):
        marker=cv2.aruco.generateImageMarker(d.dictionary,a.id,800)
    else:marker=cv2.aruco.drawMarker(d.dictionary,a.id,800)
    image=np.full((1000,1000),255,np.uint8);image[100:900,100:900]=marker
    if not cv2.imwrite(str(Path(a.output)),image):raise RuntimeError('Falha ao gravar imagem')
    if a.pdf:
        size=d.dictionary.markerSize+2
        small=(cv2.aruco.generateImageMarker(d.dictionary,a.id,size) if hasattr(cv2.aruco,'generateImageMarker')
               else cv2.aruco.drawMarker(d.dictionary,a.id,size))
        station=next(s['nome'] for s in c['registry'] if any(t['id']==a.id for t in s['apriltags']))
        printable_pdf(a.pdf,small,tags[0]['size_m'],station,c['family'],a.id)
    print('Quadrado PRETO deve medir %.3f m; imagem completa com margem %.3f m.' % (tags[0]['size_m'],tags[0]['size_m']*1.25))


if __name__=='__main__':main()
