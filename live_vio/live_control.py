"""PID-controlled software flight plant, stereo capture and online VIO."""
import argparse,sys,json,time,base64,io,math
from pathlib import Path
from datetime import datetime
HERE=Path(__file__).resolve().parent;ENV=Path('D:/IssacProjects/IsaacSim_OpenVINS_基础环境')
p=argparse.ArgumentParser();p.add_argument('--control-test',action='store_true');p.add_argument('--demo-test',action='store_true');p.add_argument('--performance-baseline',action='store_true');p.add_argument('--session-report',type=Path);p.add_argument('--receiver-report',type=Path);p.add_argument('--station-session',type=Path);p.add_argument('--host',default='127.0.0.1');p.add_argument('--port',type=int,default=18765);a,kit=p.parse_known_args();sys.argv=[sys.argv[0],*kit]
from isaacsim import SimulationApp
render_settings=json.loads((ENV/'capture_config.json').read_text(encoding='utf-8-sig')).get('rendering',{})
render_mode='RealTimePathTracing' if a.performance_baseline else render_settings.get('renderer','RaytracedLighting')
app=SimulationApp({'headless':a.control_test or a.demo_test,'width':1100,'height':720,'renderer':render_mode,'minimal_shading_mode':render_settings.get('minimal_shading_mode',2),'anti_aliasing':3 if a.performance_baseline else 2})
sys.path.insert(0,str(ENV));sys.path.insert(0,str(ENV/'manual_control'))
from euroc_export import dependencies,prepare,write_csv,matrix
from autopilot import Autopilot
from imu_noise import ImuNoise
sys.path.insert(0,str(ENV/'ground_station'))
from ipc import SimulationLink,read_json
from wire import Sender
from frame_writer import FrameWriter
from visual_hover import VisualHover
np,Usd,Gf=dependencies()
from pxr import UsdGeom,UsdPhysics
import omni.usd,omni.timeline,omni.ui as ui,omni.appwindow,carb.input
import omni.replicator.core as rep
from omni.kit.viewport.utility import get_active_viewport
from PIL import Image
cfg=json.loads((ENV/'capture_config.json').read_text(encoding='utf-8-sig'));controls=json.loads((ENV/'manual_control/control_config.json').read_text(encoding='utf-8-sig'))
cfg['rendering']={'renderer':render_mode,'minimal_shading_mode':render_settings.get('minimal_shading_mode',2),'anti_aliasing':3 if a.performance_baseline else 2,'background_writer':not a.performance_baseline}
cfg['extras']['export_synthetic_geodetic_gt']=False
cfg['camera']['rt_subframes']=1  # Live mode uses one subframe; first capture below warms up with four.
assert cfg['imu']['rate_hz']==200 and cfg['camera']['rate_hz']==20 and cfg['camera']['stereo'] and cfg['camera']['baseline_m']==.2
name='live_manual_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f');root=Path(cfg['output_root']);run=root/name;record=root/(name+'_recording');record.mkdir(parents=True);images=record/'images';images.mkdir()
source=ENV/'openvins_drone_lab.usda';omni.usd.get_context().open_stage(str(source))
for _ in range(10):app.update()
stage=omni.usd.get_context().get_stage();stage.SetEditTarget(stage.GetSessionLayer());rig=stage.GetPrimAtPath('/World/DroneRig');UsdPhysics.RigidBodyAPI(rig).CreateRigidBodyEnabledAttr(False)
tr=rig.GetAttribute('xformOp:translate');qt=rig.GetAttribute('xformOp:orient');control=Autopilot(controls);modes=control
link=SimulationLink(a.station_session) if a.station_session else None
visual_hover=VisualHover(cfg['camera']);hover_epoch=None
restart_file=a.session_report.with_name('restart.request') if a.session_report else None
tr.Set(Gf.Vec3d(*control.p));qt.Set(Gf.Quatf(1))
w,h=cfg['camera']['resolution_wh'];cameras=[];rgbs=[];parameters=[];products=[]
for i in range(2):
 cam=UsdGeom.Camera.Define(stage,f'/World/DroneRig/LiveCamera{i}');offset=list(cfg['camera']['body_offset_m']);offset[0]+=i*cfg['camera']['baseline_m'];cam.AddTranslateOp().Set(Gf.Vec3d(*offset))
 cam.CreateFocalLengthAttr(cfg['camera']['focal_length_mm']);cam.CreateHorizontalApertureAttr(cfg['camera']['horizontal_aperture_mm']);cam.CreateVerticalApertureAttr(cfg['camera']['horizontal_aperture_mm']*h/w);cam.CreateClippingRangeAttr(Gf.Vec2f(.05,1000));cam.CreateFStopAttr(0);cam.CreateShutterOpenAttr(0);cam.CreateShutterCloseAttr(0)
 rp=rep.create.render_product(str(cam.GetPath()),(w,h));rgb=rep.AnnotatorRegistry.get_annotator('rgb');rgb.attach([rp]);pa=rep.AnnotatorRegistry.get_annotator('camera_params');pa.attach([rp]);cameras.append(cam);rgbs.append(rgb);parameters.append(pa);products.append(rp)
rep.orchestrator.set_capture_on_play(False)

timeline=omni.timeline.get_timeline_interface();timeline.stop();timeline.set_auto_update(False);timeline.set_looping(False);timeline.set_end_time(controls['max_duration_s']+10);timeline.commit()
held=set();inputs=carb.input.acquire_input_interface();aw=omni.appwindow.get_default_app_window();keyboard=aw.get_keyboard();names=['W','A','S','D','I','K','Q','E','X'];mapping={getattr(carb.input.KeyboardInput,k):k for k in names}
def event(e):
 if e.input in mapping:
  if e.type in [carb.input.KeyboardEventType.KEY_PRESS,carb.input.KeyboardEventType.KEY_REPEAT]:held.add(mapping[e.input])
  elif e.type==carb.input.KeyboardEventType.KEY_RELEASE:held.discard(mapping[e.input])
  return False  # handled flight key: do not propagate to later subscribers
 return True  # other keys (including Space) remain available to Isaac
sub=inputs.subscribe_to_keyboard_events(keyboard,event);viewport=get_active_viewport()
if viewport:viewport.camera_path='/World/DroneRig/ChaseCamera'
def play():held.clear();timeline.play();timeline.commit()
def pause():held.clear();timeline.pause();timeline.commit()
def stop():held.clear();modes.cancel();timeline.stop();timeline.commit()
def maneuver(action):
 held.clear()
 try:modes.request(action);play()
 except ValueError as exc:modes.note=str(exc)
window=ui.Window('Live flight and OpenVINS',width=650,height=350)
with window.frame:
 with ui.VStack(spacing=5):
  label=ui.Label('READY: start receiver/estimator, then Play. Hold still at least 5s.',word_wrap=True)
  ui.Label('WASD move | I up / K down | Q/E yaw | X brake',word_wrap=True)
  ui.Label('PID autopilot | Stereo XY lock in hover | X brakes and holds.',word_wrap=True)
  with ui.HStack():ui.Button('Takeoff',clicked_fn=lambda:maneuver('takeoff'));ui.Button('Return + land',clicked_fn=lambda:maneuver('land'));ui.Button('Autonomous takeoff / hover / land',clicked_fn=lambda:maneuver('demo'))
  with ui.HStack():ui.Button('Play',clicked_fn=play);ui.Button('Pause',clicked_fn=pause);ui.Button('Stop and save',clicked_fn=stop)
  with ui.HStack():
   ui.Button('Follow drone',clicked_fn=lambda:setattr(viewport,'camera_path','/World/DroneRig/ChaseCamera'))
   ui.Button('Dense blocks +25,0',clicked_fn=lambda:setattr(viewport,'camera_path','/World/EvaluationCamera_rich'))
   ui.Button('Repeated corridor -25,0',clicked_fn=lambda:setattr(viewport,'camera_path','/World/EvaluationCamera_repeating'))
   ui.Button('Low texture 0,+30',clicked_fn=lambda:setattr(viewport,'camera_path','/World/EvaluationCamera_weak'))
  ui.Button('Landing view',clicked_fn=lambda:setattr(viewport,'camera_path','/World/LandingOverview'))
  ui.Button('High-altitude overview',clicked_fn=lambda:setattr(viewport,'camera_path','/World/HighAltitudeOverview'))
  with ui.HStack():ui.Button('Overview',clicked_fn=lambda:setattr(viewport,'camera_path','/World/Overview'));ui.Button('Drone camera',clicked_fn=lambda:setattr(viewport,'camera_path',str(cameras[0].GetPath())))
origin=int(cfg['timestamp_origin_ns']);dt=.005;noise=cfg['imu'];noise_model=ImuNoise(noise);rng=np.random.default_rng(noise['seed']);bg=np.zeros(3);ba=np.zeros(3);samples=[];rows=[];checks=[];started=False;sender=None;seq=0;writer=None;timings=[];control_rows=[]

def sample(acc=(0,0,0)):
 global bg,ba
 n=len(samples);q=np.array([math.cos(math.radians(control.yaw)/2),0.,0.,math.sin(math.radians(control.yaw)/2)]);R=matrix(q,np)
 gyro=np.array([0.,0.,math.radians(control.yaw_rate)]);force=R.T@(np.asarray(acc)-np.array([0,0,-noise['gravity_m_s2']]))
 gyro,force,bg,ba=[np.asarray(v) for v in noise_model.apply(gyro,force,dt)]
 v={'ns':origin+n*5000000,'p':control.p[:],'q':q.tolist(),'v':control.v[:],'R':R.tolist(),'gyro':gyro.tolist(),'accel':force.tolist(),'bg':bg.tolist(),'ba':ba.tolist()};samples.append(v);return [str(v['ns']),*v['gyro'],*v['accel']]
try:
 print('LIVE_CONTROL_READY',flush=True)
 if a.demo_test:modes.request('demo');play()
 elif a.control_test:play()
 pending=[];brake_frames=None;start_wall=time.monotonic();estimator_ready=a.receiver_report is None;gate_release_s=None
 while app.is_running():
  wall=time.monotonic();app.update();after_ui=time.monotonic()
  if restart_file and restart_file.exists():
   if started:break
   a.session_report.write_text(json.dumps({'status':'not_started'}),encoding='utf-8')
   raise SystemExit(0)
  if not (a.control_test or a.demo_test) and not aw.is_focused():held.clear()
  if link:
   for command in link.poll():
    try:
     action=command['action'];data=command.get('data',{})
     if action=='imu_noise':
      noise_model.configure(data['enabled'],data.get('scale',1.),simulation_s=len(samples)*dt)
     elif action=='stop':
      if not started:raise ValueError('No capture yet; start a mission or press Play first')
      stop()
     elif action=='pause':pause();modes.velocity_until=0.
     elif action=='play':play()
     else:
      held.clear();modes.request(action,**data)
      if action in ('mission','takeoff','land','return_land','goto','route','velocity'):play()
     link.ack(command,True,('已接受，等待静止初始化后执行：' if not estimator_ready and action in ('mission','takeoff','route') else '已接受：')+modes.mode)
    except (ValueError,KeyError,TypeError) as exc:link.ack(command,False,str(exc))
   elapsed=(len(samples)-1)*dt if samples else 0.
   receiver=read_json(a.receiver_report,{}) if a.receiver_report else {}
   gate_reason='等待OpenVINS静止初始化，完成后自动执行' if not estimator_ready else ('等待静止准备时间结束' if elapsed<controls['initial_hold_s'] else '')
   link.publish(dict(**control.telemetry(),imu_noise=noise_model.telemetry(),gate_reason=gate_reason,lifecycle='ready',playing=timeline.is_playing(),simulation_s=elapsed,estimator_ready=estimator_ready,controls_ready=estimator_ready and elapsed>=controls['initial_hold_s'],frames=len(rows),imu_samples=len(samples),sequence=str(run),receiver=receiver))
  if brake_frames is None and not timeline.is_playing():
   held.clear()
   if started:brake_frames=60
   else:time.sleep(.01);continue
   if not timeline.is_stopped():brake_frames=None;time.sleep(.01);continue
  if not started:
   sender=Sender(a.host,a.port);sender.send({'type':'start','session':name,'config':cfg,'origin_ns':str(origin),'imu_source':'acceleration-lag plant acceleration and yaw rate, with configured noise; not PhysX'})
   if not a.performance_baseline:writer=FrameWriter(sender,images)
   started=True;pending=[sample()]
  elif seq>0:
   if not estimator_ready and a.receiver_report and a.receiver_report.exists():
    try:
     initialization_report=read_json(a.receiver_report,{})
     estimator_ready=initialization_report.get('estimator_initialized',False) or initialization_report.get('counts',{}).get('estimates',0)>0
    except (ValueError,OSError):pass
    if estimator_ready:gate_release_s=(len(samples)-1)*dt;print('ESTIMATOR_READY_CONTROLS_ENABLED',gate_release_s,flush=True)
   for _ in range(10):
    t=(len(samples)-1)*dt
    if a.control_test:
     held.clear()
     if 5<=t<8:held.add('I')
     elif 8<=t<11:held.update(['W','Q'])
    enabled=t>=controls['initial_hold_s'] and estimator_ready and brake_frames is None
    active=held if enabled else set();_,_,acc=modes.step(active,dt,enabled=enabled);pending.append(sample(acc))
  v=samples[-1];tr.Set(Gf.Vec3d(*v['p']));qt.Set(Gf.Quatf(v['q'][0],Gf.Vec3f(*v['q'][1:])))
  timeline.set_current_time((len(samples)-1)*dt);timeline.commit();rep.orchestrator.step(delta_time=0.,rt_subframes=4 if seq==0 else cfg['camera']['rt_subframes'],pause_timeline=False)
  filename=str(v['ns'])+'.png';frames=[rgb.get_data().copy() for rgb in rgbs]
  assert all(pixels.shape[:2]==(h,w) for pixels in frames)
  epoch=control.hover_epoch if control.mode in control.HOVER_MODES and brake_frames is None else None
  if epoch!=hover_epoch:
   visual_hover.reset();hover_epoch=epoch
  if epoch is not None and control.phase_time>=.55 and seq%4==0:
   control.observe_visual_hover(visual_hover.observe(*frames))
  after_render=time.monotonic()
  packet={'type':'frame','session':name,'seq':seq,'timestamp_ns':str(v['ns']),'imu':pending,'gt':[*v['p'],*v['q'][1:],v['q'][0]]}
  if writer:
   writer.submit(packet,frames,pump=app.update)
  else:
   pngs=[]
   for i,pixels in enumerate(frames):
    buffer=io.BytesIO();Image.fromarray(pixels).convert('L').save(buffer,format='PNG');png=buffer.getvalue();folder=images/f'cam{i}';folder.mkdir(exist_ok=True);(folder/filename).write_bytes(png);pngs.append(base64.b64encode(png).decode())
   packet['pngs']=pngs;sender.send(packet)
  after_write=time.monotonic();timings.append([seq,(len(samples)-1)*dt,(after_ui-wall)*1000,(after_render-after_ui)*1000,(after_write-after_render)*1000,(after_write-wall)*1000])
  observation=control.hover_measurement()
  xy=observation['offset_body_m'] if observation else [None,None]
  control_rows.append([(len(samples)-1)*dt,modes.mode,*control.p,*control.v,*control.target,*control.commanded_accel,*control.plant.wind,bool(observation),*xy])
  pending=[];rows.append([v['ns'],filename]);seq+=1
  if seq%100==1:
   for i,pa in enumerate(parameters):
    cw=np.linalg.inv(np.asarray(pa.get_data()['cameraViewTransform']).reshape(4,4));offset=np.array(cfg['camera']['body_offset_m']);offset[0]+=i*cfg['camera']['baseline_m'];expected=np.array(v['p'])+np.array(v['R'])@offset;error=float(np.linalg.norm(cw[3,:3]-expected));re=float(np.linalg.norm(cw[:3,:3].T-np.array(v['R'])))
    assert error<1e-4 and re<1e-4;checks.append({'camera':i,'timestamp_ns':v['ns'],'render_camera_position_error_m':error,'render_camera_rotation_matrix_error':re})
   print('LIVE_STEREO_SENT',seq,'t=',(len(samples)-1)*dt,flush=True)
  t=(len(samples)-1)*dt
  phase='WAITING FOR VIO INITIALIZATION' if not estimator_ready else f'INITIAL HOLD: {controls["initial_hold_s"]-t:.1f}s simulation time left' if t<controls['initial_hold_s'] else modes.mode+' / KEYS READY'
  label.text=f'{phase} t={t:.2f}s | keys={",".join(sorted(held)) or "-"} | XYZ {v["p"][0]:.2f}, {v["p"][1]:.2f}, {v["p"][2]:.2f} | {modes.note}'
  if brake_frames is not None:
   brake_frames-=1
   if brake_frames<=0:break
  elif (a.demo_test and modes.demo_complete) or (a.control_test and t>=12) or t>=controls['max_duration_s']:modes.cancel();brake_frames=60
  if not (a.control_test or a.demo_test):time.sleep(max(0,.05-(time.monotonic()-wall)))
 if not started:raise RuntimeError('No live session started')
 if writer:writer.finish(pump=app.update)
 write_csv(record/'frame_timing.csv',['seq','simulation_s','ui_ms','render_and_control_ms','write_queue_ms','total_frame_ms'],timings)
 write_csv(record/'flight_control.csv',['simulation_s','mode','x','y','z','vx','vy','vz','target_x','target_y','target_z','command_ax','command_ay','command_az','wind_ax','wind_ay','wind_az','visual_hover_active','visual_dx_body_m','visual_dy_body_m'],control_rows)
 (record/'control_config_used.json').write_text(json.dumps(controls,indent=2),encoding='utf-8')
 (record/'autopilot_events.json').write_text(json.dumps(control.events,indent=2),encoding='utf-8')
 (record/'pid_events.json').write_text(json.dumps(control.pid_events,indent=2),encoding='utf-8')
 if writer:write_csv(record/'background_timing.csv',['seq','encode_write_ms','send_ms'],writer.stats)
 sender.send({'type':'end','session':name,'frames':len(rows),'imu':len(samples)});sender.close();sender=None
 # Save exactly the same measurements used by the online estimator.
 saved=record/'recorded_scene.usda';stage.GetRootLayer().Export(str(saved));s=Usd.Stage.Open(str(saved));s.SetTimeCodesPerSecond(200);s.SetEndTimeCode(len(samples)-1)
 r=s.GetPrimAtPath('/World/DroneRig');x=r.GetAttribute('xformOp:translate');q=r.GetAttribute('xformOp:orient');x.Clear();q.Clear()
 for i,v in enumerate(samples):x.Set(Gf.Vec3d(*v['p']),i);q.Set(Gf.Quatf(v['q'][0],Gf.Vec3f(*v['q'][1:])),i)
 s.GetRootLayer().Save();cfg.update(scene_file=str(saved),sequence_name=name,start_s=0.,duration_s=None);cfg['extras']['copy_reference_map_and_dem']=False
 t={k:np.array([v[k] for v in samples]) for k in ['p','q','v','R','gyro','accel','bg','ba']};t.update(seconds=np.arange(len(samples))*dt,ns=np.array([v['ns'] for v in samples]),cam_indices=np.arange(0,len(samples),10),dt=dt,duration_s=(len(samples)-1)*dt)
 cfg['imu']['runtime_noise_schedule']=noise_model.events
 (record/'imu_noise_events.json').write_text(json.dumps(noise_model.events,indent=2),encoding='utf-8')
 (record/'wind_events.json').write_text(json.dumps(control.wind_events,indent=2),encoding='utf-8')
 m=prepare(run,ENV,cfg,t)
 m.update(noise_enabled=any(e['enabled'] and e['scale']>0 for e in noise_model.events if e['simulation_s']<=t['duration_s']),noise_metadata_note='Runtime noise schedule records the actual injected noise. sensor.yaml and estimator use nominal calibration.',imu_noise_generator='python random.Random gaussian, white noise plus bias random walk',imu_noise_seed=noise['seed'])
 m.update(wind_model=controls.get('wind',{}),wind_events=control.wind_events)
 for i in range(2):
  for pth in (images/f'cam{i}').glob('*.png'):pth.replace(run/f'mav0/cam{i}/data'/pth.name)
  write_csv(run/f'mav0/cam{i}/data.csv',['#timestamp [ns]','filename'],rows)
 m.update(status='complete',imu_source='acceleration-lag plant acceleration and body angular velocity with noise; identical to live stream',images_written_per_camera=[len(rows),len(rows)],render_pose_checks=checks,wall_seconds=time.monotonic()-start_wall,estimator_controls_gate_enabled=a.receiver_report is not None,controls_gate_release_s=gate_release_s,flight_mode='autonomous_pid_takeoff_landing' if a.demo_test else 'ground_station_pid_autopilot',controller='position outer loop + velocity PID + acceleration lag / drag plant',controller_feedback='simulator_state',rotor_physics=False,imu_noise_schedule=noise_model.events,autopilot_uses_simulator_state=True,autopilot_uses_openvins_feedback=False,frame_timing_csv=str(record/'frame_timing.csv'),rendering=cfg['rendering'])
 m['controller_feedback']='stereo keyframe for hover XY position when locked; simulator state for velocity, Z and fallback'
 (run/'manifest.json').write_text(json.dumps(m,indent=2),encoding='utf-8');(HERE/'last_live_capture.json').write_text(json.dumps({'sequence':str(run),'recording':str(record)},indent=2),encoding='utf-8');print('LIVE_CAPTURE_COMPLETE',run,flush=True)
 if link:
  link.publish(dict(**control.telemetry(),imu_noise=noise_model.telemetry(),lifecycle='complete',playing=False,simulation_s=(len(samples)-1)*dt,estimator_ready=estimator_ready,frames=len(rows),imu_samples=len(samples),sequence=str(run)),force=True)
 if a.session_report:a.session_report.write_text(json.dumps({'status':'complete','sequence':str(run),'recording':str(record)},indent=2),encoding='utf-8')
except Exception as exc:
 import traceback;traceback.print_exc()
 if link:link.publish(dict(lifecycle='failed',note=repr(exc)),force=True)
 if a.session_report:a.session_report.write_text(json.dumps({'status':'failed','error':repr(exc),'recording':str(record)},indent=2),encoding='utf-8')
 raise
finally:
 if writer and not writer.closed:
  try:writer.finish()
  except Exception:pass
 if sender:sender.close()
 if link:link.close()
 inputs.unsubscribe_to_keyboard_events(keyboard,sub);app.close()
