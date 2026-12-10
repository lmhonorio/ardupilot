#!/usr/bin/env python3
"""Gera o roteiro A4 a partir do Markdown; requer reportlab."""
import html
import re
import textwrap
from pathlib import Path
from reportlab.graphics import renderSVG
from arquitetura_migracao import arquitetura, perfis
from reportlab.lib import colors
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import SimpleDocTemplate, Paragraph, Spacer, PageBreak, Preformatted

root=Path(__file__).resolve().parent
source=root/'MIGRACAO_BANCADA_ROVER_REAL.md'
out=source.with_suffix('.pdf')
fonts=Path('/usr/share/fonts/truetype/dejavu')
for name,file in [('Body','DejaVuSans.ttf'),('Bold','DejaVuSans-Bold.ttf'),('Mono','DejaVuSansMono.ttf')]:
    pdfmetrics.registerFont(TTFont(name,str(fonts/file)))
styles={
 'h1':ParagraphStyle('h1',fontName='Bold',fontSize=16,leading=20,spaceAfter=12),
 'h2':ParagraphStyle('h2',fontName='Bold',fontSize=10.5,leading=14,spaceBefore=8,spaceAfter=5,keepWithNext=True),
 'body':ParagraphStyle('body',fontName='Body',fontSize=9.2,leading=12.5,spaceAfter=6),
 'check':ParagraphStyle('check',fontName='Body',fontSize=9.2,leading=13,spaceAfter=5),
 'code':ParagraphStyle('code',fontName='Mono',fontSize=7.1,leading=9.5,spaceAfter=8,backColor=colors.HexColor('#f0f0f0'),borderPadding=5),
}
document=source.read_text()
edition=re.search(r'Edição de (\d{2}/\d{2}/\d{4})',document).group(1)
story=[]
for page_no,page in enumerate(document.split('<!-- page -->')):
    if page_no:story.append(PageBreak())
    code=None
    for line in page.strip().splitlines():
        if line.startswith('```'):
            if code is None:code=[]
            else:
                wrapped=[]
                for row in code:wrapped.extend(textwrap.wrap(row,110,replace_whitespace=False,drop_whitespace=False) or [''])
                story.append(Preformatted('\n'.join(wrapped),styles['code']));code=None
            continue
        if code is not None:code.append(line);continue
        if not line.strip():continue
        if line.startswith('!['):
            asset=re.fullmatch(r'!\[[^\]]+\]\((?:\.\./infograficos/)?(arquitetura_migracao|perfis_migracao)\.svg\)',line)
            if not asset:
                raise ValueError(f'Figura desconhecida: {line}')
            name=asset.group(1)
            figure=arquitetura() if name=='arquitetura_migracao' else perfis()
            renderSVG.drawToFile(figure,str(root.parent/'infograficos'/(name+'.svg')))
            story.append(figure)
            continue
        style='body'
        if line.startswith('# '):line=line[2:];style='h1'
        elif line.startswith('## '):line=line[3:];style='h2'
        elif line.startswith('[ ]'):line='☐'+line[3:];style='check'
        elif line.startswith('- '):line='• '+line[2:]
        story.append(Paragraph(html.escape(line),styles[style]))

def footer(canvas,doc):
    canvas.setFont('Body',8)
    canvas.drawString(38,25,'ROVER • Migração para o veículo real • '+edition)
    canvas.drawRightString(A4[0]-38,25,'Página %d'%doc.page)
    canvas.line(38,39,A4[0]-38,39)

doc=SimpleDocTemplate(str(out),pagesize=A4,rightMargin=38,leftMargin=38,
    topMargin=38,bottomMargin=48,title='Rover — Migração da bancada para o veículo real',
    author='Projeto Rover')
doc.build(story,onFirstPage=footer,onLaterPages=footer)
print(out)
