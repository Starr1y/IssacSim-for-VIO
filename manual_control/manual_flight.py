import json,os,subprocess,sys,tempfile
from pathlib import Path
HERE=Path(__file__).resolve().parent;ENV=Path('D:/IssacProjects/IsaacSim_OpenVINS_基础环境');ISAAC=Path('D:/isaac-sim-standalone-6.2.0');PY=ISAAC/'kit/python/python.exe'
env=os.environ.copy();env.update(PYTHONPATH=str(ISAAC/'site'),CARB_APP_PATH=str(ISAAC/'kit'),ISAAC_PATH=str(ISAAC),EXP_PATH=str(ISAAC/'apps'))
request=Path(tempfile.gettempdir())/('isaac_manual_'+str(os.getpid())+'.json')
if request.exists():raise FileExistsError(request)
command=[str(PY),'-u',str(HERE/'record_manual.py'),'--request',str(request),*sys.argv[1:]]
subprocess.run(command,env=env)
if not request.is_file():raise SystemExit('No flight was saved. Close the window after pressing Stop and export.')
meta=json.loads(request.read_text());print('EXPORTING',meta['sequence'],flush=True)
extra=[arg for arg in sys.argv[1:] if arg!='--control-test']
subprocess.run([str(PY),'-u',str(ENV/'capture_euroc.py'),'--config',meta['config'],*extra],env=env)
run=Path(meta['sequence']);manifest=run/'manifest.json'
if not manifest.exists() or json.loads(manifest.read_text()).get('status')!='complete':raise SystemExit('Export incomplete. See the console and recording folder: '+meta['recording'])
r=subprocess.run([str(PY),str(ENV/'validate_euroc.py'),str(run)],env=env)
if r.returncode:raise SystemExit(r.returncode)
meta['status']='complete';(HERE/'last_manual_capture.json').write_text(json.dumps(meta,indent=2))
print('MANUAL_CAPTURE_COMPLETE',run,flush=True)
