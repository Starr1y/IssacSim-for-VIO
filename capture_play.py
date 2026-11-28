"""Capture a EuRoC-style synthetic sequence. Edit capture_config.json to configure."""
import argparse, csv, json, sys, time
from pathlib import Path
from project_paths import load_capture_config
ROOT=Path(__file__).resolve().parent
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--config',type=Path,default=ROOT/'capture_config.json')
p.add_argument('--duration',type=float,help='Override capture duration in simulated seconds')
p.add_argument('--sequence',help='Override output sequence folder name; existing folders are never overwritten')
p.add_argument('--control-test',choices=['complete','stop'],help=argparse.SUPPRESS)
p.add_argument('--prepare-only',action='store_true',help='Export IMU/GT/calibration only, without images or renderer')
a,kit_args=p.parse_known_args()
cfg=load_capture_config(a.config)
if a.sequence:cfg['sequence_name']=a.sequence
if a.duration is not None:cfg['duration_s']=a.duration
from datetime import datetime
cfg['sequence_name'] += '_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f')
name=cfg['sequence_name']
if not name or name in ['.','..'] or Path(name).name!=name or '/' in name or '\\' in name:raise ValueError('sequence_name must be one folder name')
scene=Path(cfg['scene_file'])
if not scene.is_absolute():scene=a.config.resolve().parent/scene
if not scene.is_file():raise FileNotFoundError(scene)
run=Path(cfg['output_root'])/name
if run.exists():raise FileExistsError('Choose a new sequence_name; folder exists: '+str(run))
app=None
if not a.prepare_only:
    from isaacsim import SimulationApp
    # Do not forward collector-specific flags to Kit.
    sys.argv=[sys.argv[0],*kit_args]
    app=SimulationApp({'headless':bool(a.control_test),'width':960,'height':720,'renderer':cfg.get('rendering',{}).get('renderer','RaytracedLighting'),'anti_aliasing':cfg.get('rendering',{}).get('anti_aliasing',2),'minimal_shading_mode':cfg.get('rendering',{}).get('minimal_shading_mode',2)})
from euroc_export import dependencies,read_trajectory,prepare
try:
    np,Usd,Gf=dependencies()
    trajectory=read_trajectory(scene,cfg)
    manifest=prepare(run,scene.parent,cfg,trajectory)
    print('PREPARED',run,'IMU',manifest['imu_samples'],'images/camera',manifest['camera_frames_expected_per_camera'],flush=True)
    if a.prepare_only:sys.exit(0)
    import omni.usd, omni.timeline
    import omni.replicator.core as rep
    from pxr import UsdGeom,UsdPhysics
    from PIL import Image
    omni.usd.get_context().open_stage(str(scene))
    for _ in range(10):app.update()
    stage=omni.usd.get_context().get_stage()
    stage.SetEditTarget(stage.GetSessionLayer())
    rig=stage.GetPrimAtPath('/World/DroneRig')
    UsdPhysics.RigidBodyAPI(rig).CreateRigidBodyEnabledAttr(False)
    tr=rig.GetAttribute('xformOp:translate');orient=rig.GetAttribute('xformOp:orient')
    tr.Set(Gf.Vec3d(*trajectory['p'][0]));orient.Set(Gf.Quatf(float(trajectory['q'][0,0]),Gf.Vec3f(*trajectory['q'][0,1:])))
    if tr.GetNumTimeSamples()!=0:raise RuntimeError('Replay override did not mask animated source positions')
    w,h=cfg['camera']['resolution_wh'];camera_cfg=cfg['camera']
    cams=2 if camera_cfg['stereo'] else 1
    products=[];annotators=[];parameter_annotators=[]
    for i in range(cams):
        cam=UsdGeom.Camera.Define(stage,f'/World/DroneRig/EuRoCCam{i}')
        offset=list(camera_cfg['body_offset_m']);offset[0]+=i*camera_cfg['baseline_m']
        cam.AddTranslateOp().Set(Gf.Vec3d(*offset))
        cam.CreateFocalLengthAttr(camera_cfg['focal_length_mm'])
        cam.CreateHorizontalApertureAttr(camera_cfg['horizontal_aperture_mm'])
        cam.CreateVerticalApertureAttr(camera_cfg['horizontal_aperture_mm']*h/w)
        cam.CreateClippingRangeAttr(Gf.Vec2f(.05,1000));cam.CreateFStopAttr(0)
        cam.CreateShutterOpenAttr(0);cam.CreateShutterCloseAttr(0)
        rp=rep.create.render_product(str(cam.GetPath()),(w,h))
        rgb=rep.AnnotatorRegistry.get_annotator('rgb');rgb.attach([rp])
        params=rep.AnnotatorRegistry.get_annotator('camera_params');params.attach([rp])
        products.append(rp);annotators.append(rgb);parameter_annotators.append(params)
    # No physics is integrated during replay. All sensors use one integer-indexed source trajectory.
    timeline=omni.timeline.get_timeline_interface();timeline.stop();timeline.set_auto_update(False);timeline.set_looping(False);timeline.commit()
    rep.orchestrator.set_capture_on_play(False)
    import omni.ui as ui
    window=ui.Window('Stereo Capture',width=480,height=160)
    with window.frame:
        with ui.VStack():
            status_label=ui.Label('READY: click Play in Isaac Sim to start',word_wrap=True)
            ui.Label('Pause = suspend | Stop = finish and save',word_wrap=True)
            ui.Label(str(run),word_wrap=True)
    from omni.kit.viewport.utility import get_active_viewport
    viewport=get_active_viewport()
    if viewport:viewport.camera_path='/World/Overview'
    print('CAPTURE_READY: click Play in Isaac Sim',flush=True)
    if a.control_test:timeline.play();timeline.commit()
    while app.is_running() and not timeline.is_playing():app.update()
    if not app.is_running():raise RuntimeError('Window closed before capture started')
    rows=[[] for _ in range(cams)];checks=[]
    finish_reason='trajectory_end'
    test_pause_done=False
    indices=trajectory['cam_indices'];start_wall=time.monotonic()
    for frame_number,j in enumerate(indices):
        if a.control_test and frame_number==3 and not test_pause_done:
            timeline.pause();timeline.commit()
            before=timeline.get_current_time()
            for _ in range(8):app.update()
            assert abs(timeline.get_current_time()-before)<1e-9
            timeline.play();timeline.commit();test_pause_done=True
            print('CONTROL_TEST_PAUSE_RESUME_PASS',flush=True)
        if a.control_test=='stop' and frame_number==10:
            timeline.stop();timeline.commit()
        while app.is_running() and not timeline.is_playing() and not timeline.is_stopped():
            status_label.text='PAUSED: click Play to resume, Stop to save'
            app.update()
        if not app.is_running() or timeline.is_stopped():
            finish_reason='user_stop';break
        status_label.text=f'RECORDING: {frame_number+1}/{len(indices)} frames'
        pos=trajectory['p'][j];q=trajectory['q'][j]
        tr.Set(Gf.Vec3d(*pos));orient.Set(Gf.Quatf(float(q[0]),Gf.Vec3f(*q[1:])))
        timeline.set_current_time(float(trajectory['seconds'][j]));timeline.commit()
        rep.orchestrator.step(delta_time=0.0,rt_subframes=camera_cfg['rt_subframes'],pause_timeline=False)
        if timeline.is_stopped():
            finish_reason='user_stop';break
        ts=int(trajectory['ns'][j]);filename=str(ts)+'.png'
        for i,rgb in enumerate(annotators):
            pixels=rgb.get_data()
            if pixels.shape[:2]!=(h,w):raise RuntimeError(f'cam{i} returned invalid image shape {pixels.shape}')
            gray=Image.fromarray(pixels).convert('L')
            gray.save(str(run/f'mav0/cam{i}/data'/filename))
            rows[i].append([ts,filename])
        if frame_number in [0,len(indices)//2,len(indices)-1]:
            world=UsdGeom.Xformable(rig).ComputeLocalToWorldTransform(0)
            error=float(np.linalg.norm(np.array(world.ExtractTranslation())-pos))
            params=parameter_annotators[0].get_data()
            camera_view=np.asarray(params.get('cameraViewTransform',[])).reshape(4,4)
            camera_world=np.linalg.inv(camera_view)
            camera_actual=camera_world[3,:3]
            rotation_error=float(np.linalg.norm(camera_world[:3,:3].T-trajectory['R'][j]))
            expected=pos+trajectory['R'][j]@np.asarray(camera_cfg['body_offset_m'])
            camera_error=float(np.linalg.norm(camera_actual-expected))
            checks.append({'timestamp_ns':ts,'body_translation_error_m':error,'body_position_m':list(pos),'render_camera_position_m':camera_actual.tolist(),'render_camera_expected_m':expected.tolist(),'render_camera_position_error_m':camera_error,'render_camera_rotation_matrix_error':rotation_error})
            if rotation_error>1e-4:raise RuntimeError('Render camera orientation does not match GT')
            if camera_error>1e-4:raise RuntimeError('Render camera parameters do not match GT')
            if error>1e-7:raise RuntimeError('Rendered rig translation does not match GT')
        if frame_number%100==0 or frame_number==len(indices)-1:
            print(f'CAPTURE {frame_number+1}/{len(indices)} at source t={trajectory["seconds"][j]:.3f}s',flush=True)
    from euroc_export import write_csv
    for i in range(cams):write_csv(run/f'mav0/cam{i}/data.csv',['#timestamp [ns]','filename'],rows[i])
    # Crop precomputed IMU/GT and extras to the last image actually captured.
    if not rows[0]:raise RuntimeError('Stopped before the first image was captured')
    last_ts=rows[0][-1][0]
    for relative in ['mav0/imu0/data.csv','mav0/state_groundtruth_estimate0/data.csv','extras/pose_height.csv','extras/gt_geodetic.csv']:
        path=run/relative
        if path.exists():
            with path.open(newline='',encoding='utf-8') as f:data=list(csv.reader(f))
            write_csv(path,data[0],(row for row in data[1:] if int(row[0])<=last_ts))
    manifest.update(finish_reason=finish_reason,requested_duration_s=manifest['duration_s'],duration_s=(last_ts-int(trajectory['ns'][0]))/1e9,imu_samples=int(np.searchsorted(trajectory['ns'],last_ts))+1,camera_frames_expected_per_camera=len(rows[0]))
    manifest.update(status='complete' ,images_written_per_camera=[len(x) for x in rows],render_pose_checks=checks,wall_seconds=time.monotonic()-start_wall)
    (run/'manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
    print('CAPTURE_COMPLETE',run,flush=True)
    timeline.stop();timeline.commit()
    status_label.text=f'SAVED: {len(rows[0])} frames. Close this window and relaunch for another take.'
    if not a.control_test:
        while app.is_running():app.update()
except Exception as error:
    if (run/'manifest.json').is_file():
        failed=json.loads((run/'manifest.json').read_text());failed['status']='failed';failed['error']=repr(error)
        (run/'manifest.json').write_text(json.dumps(failed,indent=2),encoding='utf-8')
    raise
finally:
    if app is not None:app.close()



