"""Exercise mapScan's actual canvas and refresh loop without connecting to the rover."""
from html.parser import HTMLParser
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

BROWSER = shutil.which('google-chrome') or shutil.which('chromium')
HARNESS = r"""
(async()=>{
 const check=(condition,msg)=>{if(!condition)throw Error(msg)};
 const labels=new Set(), paint=ctx.fillText.bind(ctx);
 ctx.fillText=(text,...args)=>{labels.add(text);paint(text,...args)};
 const name='20261217-172449-9b0c8cf0-id-0';
 const job={kind:'docking',id:'mission',map_id:0,tag_id:0,collection:'pi',online:true,
   state:'executando',report_age_s:0,station_action:'DOCK',fast_lio_pose:[0,0,0,0],
   pose:[0,0,0,0],approach_points:[[1,0],[3,0],[4,0]],goal:[4,0],via_p2:[[1,0]],leg_index:0};
 const station={tag_id:0,goal:[10,24],approach_points:[[10,21],[10,23],[10,24]]};
 const state={collection:'pc',files:[name],map_selection:{name:'',live:true,revision:1},count:2,
   pose:[0,0,0,0],age:0,pose_age:0,live_connected:true,nav_enabled:true,xy:job,
   radius:.2,nav:'',motion_filter:false,stations:{},station_map_id:0};
 window.fetch=async(path,opts)=>{
   if(opts?.method==='POST')throw Error('unexpected command');
   if(path==='/status')return Response.json(state);
   if(path==='/floor')return Response.json([]);
   if(path==='/live'||path.startsWith('/saved/'))return new Response(new Float32Array([0,0,0,1,1,1]));
   if(path.startsWith('/track/'))return Response.json({map_id:0,docking:{stations:{'0':station}}});
   if(path.startsWith('/localizar/'))return Response.json({pose:[10,20,0,1.57],trail:[],residual:.01,collection:'pc'});
   throw Error(path);
 };
 const rendered=async()=>{
   labels.clear();await refresh();
   for(const label of ['P2 · 3 m','P1 · 1 m','Destino','Eixo da estação'])
     check(labels.has(label),label+' missing: '+el('notice').textContent+' '+[...labels]);
 };
 await rendered();check(route.length===2&&route[1][0]===1,'P2');
 job.leg_index=1;job.axis_target=[1.5,0];job.via_p2=[];
 await rendered();check(route.length===4&&route[1][0]===1.5,'P1');
 job.leg_index=2;job.stage='P1 confirmado → destino';
 await rendered();check(route.length===2&&route[1][0]===4,'destination');
 job.checking_final_hold=true;await rendered();check(!route.length,'braking');
 job.checking_final_hold=false;state.map_selection={name,live:false,revision:2};
 await rendered();check(route.at(-1)[1]===24&&approachPoints[0][1]===21,'saved frame');
 job.map_id=1;await refresh();check(!route.length&&!approachPoints,'wrong map');
 state.map_selection={name:'',live:true,revision:3};job.report_age_s=5;
 await refresh();check(!approachPoints&&!route.length,'stale session');
 job.report_age_s=0;state.live_connected=false;
 await refresh();check(!pose&&!approachPoints&&!route.length,'disconnect');
 Object.assign(job,{kind:'docking',state:'interrompida',distance:.04534558,heading_error_deg:0,
                    active_dock_tolerance_m:.05,arrival_tolerance_m:.02});
 await refresh();
 const info=()=>el('dockErrors').textContent;
 check(info().includes('Limite de entrada ativo 5 cm')&&info().includes('limite desta tentativa 2 cm')&&
       info().includes('4.53 cm'),'active vs historical '+info());
 job.online=false;
 await refresh();check(!info().includes('ativo'),'offline limit');
 job.online=true;job.arrival_tolerance_m=.05;
 await refresh();check(info().includes('ativo 5 cm')&&!info().includes('tentativa 2 cm'),'new limit');
 document.body.dataset.result='ok';
})().catch(e=>document.body.dataset.result=String(e.stack));
"""


class Result(HTMLParser):
    value = None

    def handle_starttag(self, tag, attrs):
        if tag == 'body':
            self.value = dict(attrs).get('data-result')


@unittest.skipUnless(BROWSER, 'Chrome/Chromium indisponível')
class MissionDisplay(unittest.TestCase):
    def test_mission(self):
        html = Path(__file__).with_name('index.html').read_text()
        with tempfile.TemporaryDirectory() as tmp:
            page = Path(tmp) / 'mission.html'
            page.write_text(html.replace('window.onresize=draw;poll();', HARNESS))
            for suffix in ('', '?teste=p2'):
                with self.subTest(suffix=suffix):
                    proc = subprocess.run([BROWSER, '--headless', '--disable-gpu', '--no-first-run',
                                           '--disable-background-networking', '--disable-dev-shm-usage',
                                           '--user-data-dir='+tmp+'/profile', '--virtual-time-budget=4000',
                                           '--dump-dom', page.as_uri()+suffix],
                                          capture_output=True, timeout=25, text=True)
                    self.assertEqual(proc.returncode, 0, proc.stderr[-500:])
                    result = Result()
                    result.feed(proc.stdout)
                    self.assertEqual(result.value, 'ok')
