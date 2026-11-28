import argparse,subprocess,os,json
from pathlib import Path
from evaluation_routes import make_route
ROOT=Path(__file__).resolve().parent;ISAAC=Path('D:/isaac-sim-standalone-6.2.0');PY=ISAAC/'kit/python/python.exe'
p=argparse.ArgumentParser();p.add_argument('--zone',choices=['rich','repeating','weak'],required=True);p.add_argument('--height',type=float,default=6);p.add_argument('--leg-s',type=float,default=5);a,kit=p.parse_known_args()
meta=make_route(a.zone,a.height,a.leg_s);print(json.dumps(meta,indent=2),flush=True)
env=os.environ.copy();env.update(PYTHONPATH=str(ISAAC/'site'),CARB_APP_PATH=str(ISAAC/'kit'),ISAAC_PATH=str(ISAAC),EXP_PATH=str(ISAAC/'apps'))
subprocess.run([str(PY),'-u',str(ROOT/'capture_euroc.py'),'--config',meta['config'],*kit],env=env)
manifest=Path(meta['sequence'])/'manifest.json'
if not manifest.exists() or json.loads(manifest.read_text())['status']!='complete':raise RuntimeError('Capture was incomplete')
subprocess.run([str(PY),str(ROOT/'validate_euroc.py'),meta['sequence']],check=True,env=env)
subprocess.run([str(PY),str(ROOT/'run_and_evaluate.py'),meta['sequence'],'--result',meta['result']],check=True,env=env)
evaluation=json.loads((Path(meta['result'])/'evaluation.json').read_text())
print('EVALUATION_ZONE_COMPLETE' if evaluation['status']=='evaluated' else 'EVALUATION_ZONE_NO_ESTIMATES',meta['result'],flush=True)
