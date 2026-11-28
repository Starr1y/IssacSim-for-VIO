import argparse,subprocess,json
from pathlib import Path
from evaluation_routes import make_route
from project_paths import ROOT, isaac_environment, isaac_root
ISAAC=isaac_root();PY=ISAAC/'kit/python/python.exe'
p=argparse.ArgumentParser();p.add_argument('--zone',choices=['rich','repeating','weak'],required=True);p.add_argument('--height',type=float,default=6);p.add_argument('--leg-s',type=float,default=5);a,kit=p.parse_known_args()
meta=make_route(a.zone,a.height,a.leg_s);print(json.dumps(meta,indent=2),flush=True)
env=isaac_environment(ISAAC)
subprocess.run([str(PY),'-u',str(ROOT/'capture_euroc.py'),'--config',meta['config'],*kit],env=env)
manifest=Path(meta['sequence'])/'manifest.json'
if not manifest.exists() or json.loads(manifest.read_text())['status']!='complete':raise RuntimeError('Capture was incomplete')
subprocess.run([str(PY),str(ROOT/'validate_euroc.py'),meta['sequence']],check=True,env=env)
subprocess.run([str(PY),str(ROOT/'run_and_evaluate.py'),meta['sequence'],'--result',meta['result']],check=True,env=env)
evaluation=json.loads((Path(meta['result'])/'evaluation.json').read_text())
print('EVALUATION_ZONE_COMPLETE' if evaluation['status']=='evaluated' else 'EVALUATION_ZONE_NO_ESTIMATES',meta['result'],flush=True)
