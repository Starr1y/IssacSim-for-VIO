"""Start local ROS estimator, receiver and RViz; manage them as one session."""
import argparse,json,os,subprocess,time,signal,shutil,hashlib
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--run',required=True);p.add_argument('--no-viewer',action='store_true');p.add_argument('--receiver-only',action='store_true');a=p.parse_args();HERE=Path(__file__).resolve().parent;run=Path(a.run);run.mkdir(parents=True,exist_ok=True);cfg=json.loads((HERE/'network_config.json').read_text(encoding='utf-8-sig'));os.environ['ROS_DOMAIN_ID']=str(cfg['ros_domain_id']);os.environ['ROS_LOCALHOST_ONLY']='1';runtime=cfg.get('python_executable','/opt/isaac-vio-runtime/bin/python');jobs=[];logs=[];stopping=False

def stop(sig=None,frame=None):
 global stopping
 stopping=True
signal.signal(signal.SIGTERM,stop);signal.signal(signal.SIGINT,stop)
def spawn(name,args,env=None):
 f=open(run/(name+'.log'),'wb');logs.append(f);q=subprocess.Popen(args,stdout=f,stderr=subprocess.STDOUT,env=env);jobs.append(q);return q
try:
 core=str(Path(cfg.get('estimator_executable','~/isaac_openvins/live_features_build/openvins_live')).expanduser());config=str((HERE/cfg.get('estimator_config','../openvins_stereo_config/estimator_config.yaml')).resolve());scene=str((HERE/cfg.get('scene_file','scene.json')).resolve())
 scene_snapshot=run/'scene.json';shutil.copy2(scene,scene_snapshot);scene=str(scene_snapshot)
 profile=run/'estimator_profile';profile.mkdir(exist_ok=True)
 for source in Path(config).parent.glob('*.yaml'):shutil.copy2(source,profile/source.name)
 config=str(profile/Path(config).name)
 (run/'estimator_provenance.json').write_text(json.dumps({'config_snapshot':config,'executable':core,'algorithm':'OpenVINS stereo + IMU','ground_truth_used_by_estimator':False},indent=2))
 estimator_env=os.environ.copy()
 library_dir=cfg.get('estimator_library_dir')
 if library_dir:
  library=Path(library_dir).expanduser()/'libov_msckf_lib.so'
  if not library.is_file():raise FileNotFoundError('Estimator library missing: '+str(library))
  estimator_env['LD_LIBRARY_PATH']=str(library.parent)+':'+estimator_env.get('LD_LIBRARY_PATH','')
  provenance=json.loads((run/'estimator_provenance.json').read_text())
  provenance.update(library=str(library),library_sha256=hashlib.sha256(library.read_bytes()).hexdigest(),tracking='bidirectional KLT consistency')
  (run/'estimator_provenance.json').write_text(json.dumps(provenance,indent=2))
 est=spawn('estimator',[core,config,str(run/'estimate.tum')],env=estimator_env)
 args=[runtime,str(HERE/'receiver.py'),'--scene',scene,'--report',str(run/'receiver_report.json')]
 if cfg['mode']=='local':args+=['--port',str(cfg['local_port'])]
 elif cfg['mode']=='relay':
  if not cfg['relay_url'].startswith('wss://') or not cfg['token_file']:raise ValueError('Configure relay_url wss:// and token_file before relay mode')
  args+=['--relay-url',cfg['relay_url'],'--token-file',cfg['token_file'],'--stream',cfg['stream']]
  if cfg['ca_file']:args+=['--ca-file',cfg['ca_file']]
 else:raise ValueError('mode must be local or relay')
 rec=spawn('receiver',args)
 if cfg['mode']=='relay' and not a.receiver_only:
  args=[runtime,str(HERE/'uplink.py'),'--url',cfg['relay_url'],'--token-file',cfg['token_file'],'--stream',cfg['stream'],'--port',str(cfg['local_port'])]
  if cfg['ca_file']:args+=['--ca-file',cfg['ca_file']]
  up=spawn('uplink',args)
 viewer=None if a.no_viewer else spawn('rviz',['rviz2','-d',str(HERE/'live.rviz'),'--ros-args','-p','use_sim_time:=true'])
 while not stopping and not (run/'stop.request').exists():
  if any(p.poll() is not None for p in jobs):break
  time.sleep(.2)
finally:
 for p in reversed(jobs):
  if p.poll() is None:p.terminate()
 for p in jobs:
  try:p.wait(timeout=5)
  except subprocess.TimeoutExpired:p.kill()
 for log in logs:log.close()
