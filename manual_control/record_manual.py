"""Record keyboard-controlled poses, then hand off a matching EuRoC capture request."""
import argparse,json,sys,time
from pathlib import Path
from datetime import datetime
HERE=Path(__file__).resolve().parent;ENV=Path('D:/IssacProjects/IsaacSim_OpenVINS_基础环境')
p=argparse.ArgumentParser();p.add_argument('--request',type=Path,required=True);p.add_argument('--control-test',action='store_true');a,kit=p.parse_known_args();sys.argv=[sys.argv[0],*kit]
from isaacsim import SimulationApp
app=SimulationApp({'headless':a.control_test,'width':1100,'height':720,'renderer':'RaytracedLighting','anti_aliasing':2})
sys.path.insert(0,str(ENV))
from euroc_export import dependencies
from flight_control import Controller
from flight_modes import FlightModes
np,Usd,Gf=dependencies()
from pxr import UsdGeom,UsdPhysics
import omni.usd,omni.timeline,omni.ui as ui,omni.appwindow,carb.input
from omni.kit.viewport.utility import get_active_viewport
cfg=json.loads((HERE/'control_config.json').read_text(encoding='utf-8-sig'));sensor=json.loads((ENV/'capture_config.json').read_text(encoding='utf-8-sig'))
assert sensor['imu']['rate_hz']==200 and sensor['camera']['rate_hz']==20
scene=ENV/'openvins_drone_lab.usda';omni.usd.get_context().open_stage(str(scene))
for _ in range(10):app.update()
stage=omni.usd.get_context().get_stage();stage.SetEditTarget(stage.GetSessionLayer());rig=stage.GetPrimAtPath('/World/DroneRig');UsdPhysics.RigidBodyAPI(rig).CreateRigidBodyEnabledAttr(False)
tr=rig.GetAttribute('xformOp:translate');qt=rig.GetAttribute('xformOp:orient');control=Controller(cfg);modes=FlightModes(control)
tr.Set(Gf.Vec3d(*control.p));qt.Set(Gf.Quatf(1))
timeline=omni.timeline.get_timeline_interface();timeline.stop();timeline.set_auto_update(False);timeline.set_looping(False);timeline.set_end_time(cfg['max_duration_s']+10);timeline.commit()
keyboard=omni.appwindow.get_default_app_window().get_keyboard();inputs=carb.input.acquire_input_interface();held=set()
key_names=['W','A','S','D','I','K','Q','E','X'];mapping={getattr(carb.input.KeyboardInput,n):n for n in key_names}
def event(e):
 if e.input in mapping:
  if e.type in (carb.input.KeyboardEventType.KEY_PRESS,carb.input.KeyboardEventType.KEY_REPEAT):held.add(mapping[e.input])
  elif e.type==carb.input.KeyboardEventType.KEY_RELEASE:held.discard(mapping[e.input])
  return False  # handled flight key: do not propagate to later subscribers
 return True  # other keys (including Space) remain available to Isaac
subscription=inputs.subscribe_to_keyboard_events(keyboard,event)
viewport=get_active_viewport()
if viewport:viewport.camera_path='/World/DroneRig/ChaseCamera'
def play():held.clear();timeline.play();timeline.commit()
def pause():held.clear();timeline.pause();timeline.commit()
def stop():held.clear();modes.cancel();timeline.stop();timeline.commit()
def maneuver(action):held.clear();modes.request(action);play()
def view(path):
 if viewport:viewport.camera_path=path
window=ui.Window('Manual Flight Control',width=650,height=350)
with window.frame:
 with ui.VStack(spacing=5):
  status=ui.Label('READY: press Play. First 5 seconds hold still.',word_wrap=True)
  ui.Label('WASD move | I up | K down | Q/E yaw | X brake',word_wrap=True)
  ui.Label('Stop saves your flight and exports its images + IMU.',word_wrap=True)
  with ui.HStack():ui.Button('Takeoff',clicked_fn=lambda:maneuver('takeoff'));ui.Button('Return + land',clicked_fn=lambda:maneuver('land'));ui.Button('Full takeoff/landing demo',clicked_fn=lambda:maneuver('demo'))
  with ui.HStack():ui.Button('Play',clicked_fn=play);ui.Button('Pause',clicked_fn=pause);ui.Button('Stop and export',clicked_fn=stop)
  with ui.HStack():
   ui.Button('Follow drone',clicked_fn=lambda:view('/World/DroneRig/ChaseCamera'))
   ui.Button('Dense blocks +25,0',clicked_fn=lambda:view('/World/EvaluationCamera_rich'))
   ui.Button('Repeated corridor -25,0',clicked_fn=lambda:view('/World/EvaluationCamera_repeating'))
   ui.Button('Low texture 0,+30',clicked_fn=lambda:view('/World/EvaluationCamera_weak'))
  ui.Button('Landing view',clicked_fn=lambda:view('/World/LandingOverview'))
  with ui.HStack():ui.Button('Overview',clicked_fn=lambda:view('/World/Overview'));ui.Button('Drone camera',clicked_fn=lambda:view('/World/DroneRig/Camera'))
started=False;samples=[(control.p[:],[1.,0.,0.,0.])];dt=.005;imu_rate=200
try:
 print('MANUAL_READY',flush=True)
 if a.control_test:play()
 while app.is_running():
  wall=time.monotonic();app.update()
  if not a.control_test and not omni.appwindow.get_default_app_window().is_focused():held.clear()
  if not timeline.is_playing():
   held.clear()
   if started and timeline.is_stopped():break
   time.sleep(.01);continue
  started=True
  for _ in range(4):
   t=(len(samples)-1)/imu_rate
   if a.control_test:
    held.clear()
    if 3<=t<5:held.add('W')
    elif 5<=t<6:held.update(['D','I'])
    elif 6<=t<7:held.add('Q')
   active=held if t>=cfg['initial_hold_s'] else set()
   pos,q,_=modes.step(active,dt,enabled=t>=cfg['initial_hold_s']);samples.append((pos,q))
  pos,q=samples[-1];tr.Set(Gf.Vec3d(*pos));qt.Set(Gf.Quatf(q[0],Gf.Vec3f(*q[1:])))
  t=(len(samples)-1)/imu_rate;timeline.set_current_time(t);timeline.commit()
  status.text=f'{"INITIAL HOLD" if t<cfg["initial_hold_s"] else modes.mode}  t={t:.2f}s | XYZ {pos[0]:.1f}, {pos[1]:.1f}, {pos[2]:.1f}'
  if (a.control_test and t>=8) or t>=cfg['max_duration_s']:stop();break
  if not a.control_test:time.sleep(max(0,.02-(time.monotonic()-wall)))
 if not started or len(samples)<=10:raise RuntimeError('No flight recorded')
 # Record a smooth braking tail instead of cutting a moving trajectory at Stop.
 status.text='BRAKING: saving flight, then exporting data...'
 for i in range(600):
  samples.append(control.step(set(),dt))
  if i%4==0 and app.is_running():
   pos,q=samples[-1];tr.Set(Gf.Vec3d(*pos));qt.Set(Gf.Quatf(q[0],Gf.Vec3f(*q[1:])));app.update()
 # End on a camera grid boundary so every exported IMU interval ends at an image.
 samples=samples[:((len(samples)-1)//10)*10+1]
 name='manual_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f');root=Path(sensor['output_root']);record=root/(name+'_recording');record.mkdir(parents=True,exist_ok=False)
 saved=record/'recorded_scene.usda';stage.GetRootLayer().Export(str(saved));s=Usd.Stage.Open(str(saved));s.SetEndTimeCode(len(samples)-1);s.SetStartTimeCode(0);s.SetTimeCodesPerSecond(200)
 r=s.GetPrimAtPath('/World/DroneRig');x=r.GetAttribute('xformOp:translate');qattr=r.GetAttribute('xformOp:orient');x.Clear();qattr.Clear()
 for i,(pos,q) in enumerate(samples):x.Set(Gf.Vec3d(*pos),i);qattr.Set(Gf.Quatf(q[0],Gf.Vec3f(*q[1:])),i)
 s.GetRootLayer().Save()
 sensor.update(scene_file=str(saved),sequence_name=name,start_s=0.,duration_s=None);sensor['extras']['copy_reference_map_and_dem']=False
 capture=record/'capture_config.json';capture.write_text(json.dumps(sensor,indent=2))
 (record/'control_config_used.json').write_text(json.dumps(cfg,indent=2))
 a.request.write_text(json.dumps({'status':'ready','config':str(capture),'sequence':str(root/name),'recording':str(record)},indent=2))
 print('MANUAL_RECORDED',len(samples),'poses',record,flush=True)
finally:
 held.clear();inputs.unsubscribe_to_keyboard_events(keyboard,subscription);app.close()
