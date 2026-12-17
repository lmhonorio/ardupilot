import io
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import MagicMock, patch

from PIL import Image
from evidencias_docking import EvidenciasDocking, MAX_AGE, primeiro_jpeg
from envio_xy import Envio


class EvidenciasTest(unittest.TestCase):
    def test_frame_inteiro_inclusive_com_marcadores_fragmentados(self):
        buf = io.BytesIO()
        Image.new('RGB', (20, 20)).save(buf, 'JPEG')
        jpeg = buf.getvalue()
        response = MagicMock()
        response.__enter__.return_value = response
        response.headers.get_content_type.return_value = 'multipart/x-mixed-replace'
        with patch('evidencias_docking.urlopen', return_value=response):
            response.read1.side_effect = [b'--frame\r\n\r\n'+jpeg[:1], jpeg[1:-1], jpeg[-1:]+b'\r\n']
            self.assertEqual(primeiro_jpeg('http://teste/'), jpeg)
            response.read1.side_effect = [b'--frame\r\n\r\n'+jpeg[:-1], b'']
            with self.assertRaises(ValueError):
                primeiro_jpeg('http://teste/')

    def test_monitor_fotografa_entrada_concluida_e_interrompida(self):
        with tempfile.TemporaryDirectory() as folder, patch('threading.Thread.start'):
            client = Envio('rover@teste', folder)
            with patch.object(client.evidence, 'capture') as capture, patch(
                    'evidencias_docking.threading.Thread') as thread, patch(
                    'envio_xy.subprocess.run') as query, patch.object(client.stop, 'wait') as wait:
                thread.side_effect = lambda *, target, args, **kw: MagicMock(start=lambda: target(*args))
                job = 'a'*32
                states = [('livre',0), ('executando',0), ('interrompida',0),
                          ('concluída',MAX_AGE+1), ('concluída',1), ('concluída',2)]
                import json
                query.side_effect = [MagicMock(stdout=f'{age}\n'.encode()+json.dumps(
                    dict(state=state, id=job)).encode()) for state, age in states]
                wait.side_effect = lambda _: client.stop.set() if wait.call_count == len(states) else None
                client.monitor()
                self.assertEqual([c.args[0] for c in capture.call_args_list], [job+'-interrompida', job])

    def test_tenta_novamente_e_preserva_foto_apos_reinicio(self):
        with tempfile.TemporaryDirectory() as folder, patch('evidencias_docking.time.sleep'), patch(
                'evidencias_docking.primeiro_jpeg', side_effect=[OSError('offline'), b'foto1', b'foto2']) as read:
            for job in ['a'*32, 'a'*32, 'b'*32]:
                EvidenciasDocking(folder, 'http://teste/').capture(job, time.monotonic()+10)
            self.assertEqual(read.call_count, 3)
            self.assertEqual(sorted(p.read_bytes() for p in Path(folder).iterdir()), [b'foto1', b'foto2'])

    def test_duas_entradas_seguidas_e_saida(self):
        with tempfile.TemporaryDirectory() as folder, patch(
                'evidencias_docking.primeiro_jpeg', return_value=b'jpeg') as read:
            camera = EvidenciasDocking(folder, 'http://teste/')
            jobs = ['a'*32, 'b'*32, 'c'*32]
            workers = [camera.observe(dict(id=j, kind='docking', state='concluída'), 0) for j in jobs[:2]]
            self.assertIsNone(camera.observe(dict(id=jobs[2], kind='saida', state='interrompida'), 0))
            for worker in workers:
                worker.join()
            self.assertEqual(sorted(p.stem for p in Path(folder).glob('*.jpg')), jobs[:2])
            self.assertEqual(read.call_count, 2)

    def test_rede_volta_com_fotos_anteriores_e_captura_local_simultanea(self):
        from evidencias_docking import copiar_fotos
        import subprocess
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            a, b = 'a'*32+'.jpg', 'b'*32+'-interrompida.jpg'
            def transfer(cmd, **kwargs):
                stage = Path(cmd[-1])
                (stage/a).write_bytes(b'jpeg-A')
                (stage/b).write_bytes(b'jpeg-B')
                (folder/a).write_bytes(b'captura PC')
            with patch('evidencias_docking.subprocess.run', side_effect=subprocess.TimeoutExpired('ssh', 60)):
                with self.assertRaises(subprocess.TimeoutExpired):
                    copiar_fotos('rover@teste', folder)
            with patch('evidencias_docking.subprocess.run', side_effect=transfer):
                copiar_fotos('rover@teste', folder)
            self.assertEqual((folder/a).read_bytes(), b'captura PC')
            self.assertEqual((folder/b).read_bytes(), b'jpeg-B')

    def test_duas_cameras_e_relatorio_ignora_ordem_de_outro_ensaio(self):
        import json
        from relatorio_ensaio import report
        with tempfile.TemporaryDirectory() as tmp:
            folder=Path(tmp)
            jpeg=io.BytesIO()
            Image.new('RGB',(10,10)).save(jpeg,'JPEG')
            job='c'*32
            def immediate(*,target,args,**kw):
                return MagicMock(start=lambda:target(*args))
            with patch('evidencias_docking.threading.Thread',side_effect=immediate), patch(
                    'evidencias_docking.primeiro_jpeg',return_value=jpeg.getvalue()) as read:
                EvidenciasDocking(folder,'estacao','celular').observe(dict(id=job,kind='docking',state='concluída'),0)
                self.assertEqual({c.args[0] for c in read.call_args_list},{'estacao','celular'})
            (folder/'logsdedocking.txt').write_text('\n'.join(json.dumps(dict(ordem=i,distancia_m=d))
                                           for i,d in [(job,.3123),('d'*32,9.99)]))
            manifest=folder/'ensaio.json'
            manifest.write_text(json.dumps(dict(ensaio='teste',estacao=0,planejados=20,estado='interrompido',
                etapas=[dict(ciclo=1,fase='entrada',estado='concluída',ordem=job,erro_xy_m=.015),
                        dict(ciclo=1,fase='saída',estado='interrompida')])))
            output=folder/'relatorio.html'
            report(manifest,output)
            html=output.read_text()
            self.assertIn('Ciclos completos: 0/20',html)
            self.assertIn('31.23',html)
            self.assertNotIn('999.00',html)
            self.assertEqual(html.count('data:image/jpeg;base64,'),2)
