"""Consolida no PC o manifesto do ensaio, as leituras da tag e os JPEGs originais."""
import argparse
import base64
from html import escape
import json
import math
import os
from pathlib import Path
import statistics
import tempfile
import time


def report(manifest, output):
    data = json.loads(manifest.read_bytes())
    folder = manifest.parent
    log = folder/'logsdedocking.txt'
    measures = {}
    if log.exists():
        for line in log.read_text().splitlines():
            row = json.loads(line)
            measures[row['ordem']] = row
    steps = data['etapas']
    entries = [s for s in steps if s['fase']=='entrada']
    exits = {s['ciclo']:s for s in steps if s['fase']=='saída'}
    def finished(step):
        return step.get('manobra_completa', step.get('estado') in ('concluída','saída concluída'))
    completed = sum(finished(s) and finished(exits.get(s['ciclo'],{})) for s in entries)
    docked = sum(finished(s) for s in entries)
    successes = sum(s['estado']=='concluída' for s in entries)
    count = data['planejados']
    lines, stats = [], {key:[] for key in ('erro_xy_m','distancia_m','x_m','y_m','z_m')}
    valid = pairs = 0

    def cm(x):
        return f'{100*x:.2f}' if isinstance(x,(int,float)) and math.isfinite(x) else '—'
    for s in entries:
        job = s.get('ordem','')
        row = measures.get(job,{})
        valid += row.get('distancia_m') is not None
        photos = []
        photo_count=0
        for key in ('','-samsung'):
            # Interrupted orders have their own evidence namespace.
            path = folder/(job+('-interrompida' if s.get('estado_executor',s['estado'])=='interrompida' else '')+key+'.jpg')
            if job and path.is_file():
                image = base64.b64encode(path.read_bytes()).decode('ascii')
                photos.append(f'<img loading="lazy" src="data:image/jpeg;base64,{image}" alt="Foto do ciclo {s["ciclo"]}">')
                photo_count+=1
            else:
                photos.append('Sem foto')
        pairs += photo_count==2
        numbers = [s.get('erro_xy_m')] + [row.get(k) for k in ('distancia_m','x_m','y_m','z_m')]
        for key,value in zip(stats,numbers):
            if value is not None and math.isfinite(value):
                stats[key].append(value)
        exit_step=exits.get(s['ciclo'],{})
        info=' · '.join(str(x) for x in (s.get('mensagem'),exit_step.get('mensagem'),row.get('motivo'),
                           'Calibração óptica pendente' if row.get('calibracao_validada') is False else '') if x)
        cells=[str(s['ciclo']), escape(s['estado']),escape(exit_step.get('estado','—')),
               escape(row.get('hora_docking','—')), *map(cm,numbers), *photos]
        lines.append('<tr>'+''.join(f'<td>{c}</td>' for c in cells)+'</tr>'+
                     f'<tr><td colspan="11">{escape(job)} · {escape(info)}</td></tr>')
    records=''.join(lines)
    summary=[]
    for k,values in stats.items():
        sample = [cm(f(values)) for f in (statistics.mean,min,max)] if values else ['—']*3
        deviation = cm(statistics.stdev(values)) if len(values)>1 else '—'
        summary.append('<tr>'+''.join(f'<td>{x}</td>' for x in [k,len(values),*sample,deviation])+'</tr>')
    prep=next((s for s in steps if s['fase']=='preparação'),{})
    title=f'Ensaio de docking · {escape(data["ensaio"])}'
    pct=(f'{100*successes/len(entries):.1f}%' if entries else '—')
    page=f"""<!doctype html><html lang="pt-BR"><meta charset="utf-8"><title>{title}</title>
<style>body{{font:16px system-ui;margin:2rem;color:#183241}}table{{border-collapse:collapse;margin-bottom:2rem;width:100%}}
td,th{{border:1px solid #bcc8ca;padding:.4em;text-align:left}}img{{width:150px;max-width:100%}}tr{{break-inside:avoid}}
@media print{{@page{{size:A4 landscape;margin:12mm}} body{{margin:0;font-size:10px}}}}</style>
<h1>{title}</h1><p>Estado: {escape(data['estado'])}. {escape(data.get('motivo',''))}</p>
<p>Estação {data['estacao']}. Preparação: {escape(prep.get('estado','dispensada'))}. Ciclos completos: {completed}/{count}.
Entradas físicas: {docked}. Entradas dentro de {cm(data.get('tolerancia_entrada_m', .02))} cm: {successes} de {len(entries)} iniciadas ({pct}). Leituras válidas da tag: {valid}. Pares de fotos: {pairs}.</p>
<h2>Resultados em centímetros</h2><p>Erro XY é a distância FAST-LIO ao destino. D, X, Y e Z vêm da câmera.
X positivo para a direita, Y para baixo e Z para a frente. As estatísticas usam apenas observações disponíveis.</p>
<table><tr><th>Campo (valores em cm)</th><th>Amostras</th><th>Média</th><th>Mínimo</th><th>Máximo</th><th>Desvio padrão amostral</th></tr>{''.join(summary)}</table>
<table><thead><tr>{''.join('<th>'+k+'</th>' for k in ('Ciclo','Entrada','Saída','Hora do docking (UTC)','Erro XY','D','X','Y','Z','Estação','Samsung'))}</tr></thead><tbody>{records}</tbody></table></html>"""
    with tempfile.NamedTemporaryFile(dir=output.parent,delete=False) as temp:
        temp.write(page.encode('utf-8'))
    os.replace(temp.name,output)
    return data['estado']


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('manifesto',type=Path)
    p.add_argument('--acompanhar',action='store_true')
    a=p.parse_args()
    output=a.manifesto.with_suffix('.html')
    finished=None
    while True:
        if a.manifesto.exists():
            status=report(a.manifesto,output)
            if status!='em execução' and finished is None:
                finished=time.monotonic()
            if not a.acompanhar or (finished is not None and time.monotonic()-finished>=30):
                print(output)
                break
        elif not a.acompanhar:
            p.error('Manifesto ainda não recebido no PC')
        time.sleep(4)
