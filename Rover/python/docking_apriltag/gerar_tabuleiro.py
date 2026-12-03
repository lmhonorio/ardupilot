"""Tabuleiro metrico A4 paisagem: 10x7 quadrados de 25 mm, 9x6 cantos."""
import argparse
from pathlib import Path
import cv2
import numpy as np


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output-dir',required=True)
    a=p.parse_args();folder=Path(a.output_dir);folder.mkdir(parents=True,exist_ok=True)
    name='tabuleiro_9x6_25mm_A4'
    # Integer pixels per millimetre; PNG is a preview, PDF fixes physical dimensions.
    scale=12
    image=np.full((210*scale,297*scale),255,np.uint8)
    left,lower=23.5,17.5
    for row in range(7):
        for col in range(10):
            if (row+col)%2==0:
                x=int((left+25*col)*scale);y=int((lower+25*row)*scale)
                image[y:y+25*scale,x:x+25*scale]=0
    if not cv2.imwrite(str(folder/(name+'.png')),image):raise RuntimeError('Falha ao salvar PNG')
    mm=72/25.4;width,height=297*mm,210*mm
    ops=['0 g']
    for row in range(7):
        for col in range(10):
            if (row+col)%2==0:
                ops.append('%.7f %.7f %.7f %.7f re f'%((left+25*col)*mm,(lower+25*(6-row))*mm,25*mm,25*mm))
    ops+=['BT /F1 10 Tf %.4f %.4f Td (Calibracao: 9 x 6 cantos internos / 10 x 7 quadrados / lado 25 mm) Tj ET'%(left*mm,202*mm),
          'BT /F1 10 Tf %.4f %.4f Td (Imprimir a 100%% - tamanho real - sem ajustar. Conferir 25 mm com regua.) Tj ET'%(left*mm,7*mm)]
    stream=('\n'.join(ops)+'\n').encode('ascii')
    objects=[b'<< /Type /Catalog /Pages 2 0 R >>',b'<< /Type /Pages /Kids [3 0 R] /Count 1 >>',
        ('<< /Type /Page /Parent 2 0 R /MediaBox [0 0 %.7f %.7f] /Resources << /Font << /F1 4 0 R >> >> /Contents 5 0 R >>'%(width,height)).encode(),
        b'<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>',
        ('<< /Length %d >>\nstream\n'%len(stream)).encode()+stream+b'endstream']
    pdf=bytearray(b'%PDF-1.4\n');offsets=[]
    for i,obj in enumerate(objects,1):
        offsets.append(len(pdf));pdf+=('%d 0 obj\n'%i).encode()+obj+b'\nendobj\n'
    start=len(pdf);pdf+=b'xref\n0 6\n0000000000 65535 f \n'
    for offset in offsets:pdf+=('%010d 00000 n \n'%offset).encode()
    pdf+=('trailer\n<< /Size 6 /Root 1 0 R >>\nstartxref\n%d\n%%%%EOF\n'%start).encode()
    (folder/(name+'.pdf')).write_bytes(pdf)
    print(folder/(name+'.pdf'))
    print(folder/(name+'.png'))


if __name__=='__main__':main()
