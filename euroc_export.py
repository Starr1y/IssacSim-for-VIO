"""EuRoC-format export of a baked USD sensor trajectory; no flight dynamics."""
import csv, json, math, shutil
from pathlib import Path
from project_paths import isaac_root

def dependencies():
    import os, sys
    base=isaac_root()
    try: import numpy
    except ImportError:
        bundle=next(base.glob('extscache/omni.cip.pip-*/pip_prebundle'))
        sys.path.insert(0,str(bundle))
    try: from pxr import Usd
    except ImportError:
        lib=next(base.glob('extscache/omni.usd.libs-*/pxr')).parent
        sys.path.insert(0,str(lib))
        globals()['_usd_dll']=os.add_dll_directory(str(lib/'bin'))
    import numpy as np
    from pxr import Usd, Gf
    return np, Usd, Gf

def matrix(q,np):
    w,x,y,z=q
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])

def read_trajectory(scene,cfg,duration_override=None):
    np,Usd,Gf=dependencies()
    stage=Usd.Stage.Open(str(scene))
    if not stage:raise ValueError('Cannot open scene: '+str(scene))
    if str(stage.GetMetadata('upAxis'))!='Z' or abs(float(stage.GetMetadata('metersPerUnit'))-1)>1e-9:
        raise ValueError('Exporter requires metre units and Z up')
    from pxr import UsdGeom
    parent=UsdGeom.Xformable(stage.GetPrimAtPath('/World')).ComputeLocalToWorldTransform(0)
    if parent!=Gf.Matrix4d(1):raise ValueError('/World must have identity transform')
    prim=stage.GetPrimAtPath('/World/DroneRig')
    if not prim:raise ValueError('Missing /World/DroneRig')
    tr=prim.GetAttribute('xformOp:translate');qt=prim.GetAttribute('xformOp:orient')
    rate=int(cfg['imu']['rate_hz']);camrate=int(cfg['camera']['rate_hz'])
    if rate<camrate or rate%camrate or 1000000000%rate:raise ValueError('IMU rate must be a multiple of camera rate and divide 1e9')
    dt=1/rate;start=float(cfg['start_s']);end=stage.GetEndTimeCode()/stage.GetTimeCodesPerSecond()
    duration=duration_override if duration_override is not None else cfg['duration_s']
    duration=end-start if duration is None else float(duration)
    if start<0 or duration<=0 or start+duration>end+1e-7:raise ValueError('Requested interval exceeds scene trajectory')
    if abs(start*rate-round(start*rate))>1e-7 or abs(duration*rate-round(duration*rate))>1e-7:raise ValueError('Start and duration must be on IMU sample grid')
    seconds=start+np.arange(round(duration*rate)+1)*dt
    def at(t):
        t=max(0,min(end,float(t)))*stage.GetTimeCodesPerSecond()
        p=np.array(tr.Get(t),dtype=float);q=qt.Get(t)
        q=np.array([q.GetReal(),*q.GetImaginary()],dtype=float);q/=np.linalg.norm(q)
        return p,q
    # Include real neighbouring trajectory samples where available to avoid endpoint derivative artifacts.
    padded=np.arange(-2,len(seconds)+2)*dt+start
    samples=[at(t) for t in padded]
    ppad=np.array([v[0] for v in samples]);qpad=np.array([v[1] for v in samples])
    for i in range(1,len(qpad)):
        if qpad[i]@qpad[i-1]<0:qpad[i]*=-1
    vpad=np.gradient(ppad,dt,axis=0,edge_order=2)
    apad=np.gradient(vpad,dt,axis=0,edge_order=2)
    qdot=np.gradient(qpad,dt,axis=0,edge_order=2)
    # Angular velocity: 2 * vector(conjugate(q) Hamilton-product qdot).
    w=qpad[:,0:1];xyz=qpad[:,1:];dw=qdot[:,0:1];dv=qdot[:,1:]
    gyro=2*(w*dv-dw*xyz-np.cross(xyz,dv))
    p=ppad[2:-2];q=qpad[2:-2];v=vpad[2:-2];acc=apad[2:-2]
    R=np.array([matrix(x,np) for x in q]);g=np.array([0,0,-float(cfg['imu']['gravity_m_s2'])])
    specific=np.einsum('nji,nj->ni',R,acc-g)
    gyro=gyro[2:-2]
    n=len(seconds);bg=np.zeros((n,3));ba=np.zeros((n,3));omega=gyro.copy();force=specific.copy()
    im=cfg['imu']
    if im['noise_enabled']:
        rng=np.random.default_rng(int(im['seed']))
        bg[1:]=np.cumsum(rng.normal(size=(n-1,3))*im['gyroscope_random_walk']*math.sqrt(dt),axis=0)
        ba[1:]=np.cumsum(rng.normal(size=(n-1,3))*im['accelerometer_random_walk']*math.sqrt(dt),axis=0)
        omega+=bg+rng.normal(size=(n,3))*im['gyroscope_noise_density']/math.sqrt(dt)
        force+=ba+rng.normal(size=(n,3))*im['accelerometer_noise_density']/math.sqrt(dt)
    origin=int(cfg['timestamp_origin_ns']);ns=origin+np.rint(seconds*rate).astype(np.int64)*(1000000000//rate)
    return dict(seconds=seconds,ns=ns,p=p,q=q,v=v,R=R,gyro=omega,accel=force,bg=bg,ba=ba,ideal_gyro=gyro,ideal_accel=specific,cam_indices=np.arange(0,n,rate//camrate),dt=dt,duration_s=duration)

def write_csv(path,header,rows):
    path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('w',newline='',encoding='utf-8') as f:
        writer=csv.writer(f);writer.writerow(header);writer.writerows(rows)

def transform(cfg,index):
    np,_,_=dependencies();T=np.diag([1.,-1.,-1.,1.]);T[:3,3]=cfg['camera']['body_offset_m']
    T[0,3]+=index*cfg['camera']['baseline_m'];return T

def matrix_yaml(name,T):
    values=', '.join(format(float(v),'.12g') for v in T.reshape(-1))
    return f'{name}:\n  cols: 4\n  rows: 4\n  data: [{values}]\n'

def geodetic(enu,extra):
    # WGS84 ENU -> ECEF -> geodetic; arbitrary configured origin is explicit in manifest.
    np,_,_=dependencies();a=6378137.;e2=6.6943799901413165e-3
    lat=math.radians(extra['origin_lat_deg']);lon=math.radians(extra['origin_lon_deg']);h=extra['origin_ellipsoid_height_m']
    sl,cl,so,co=math.sin(lat),math.cos(lat),math.sin(lon),math.cos(lon)
    N=a/math.sqrt(1-e2*sl*sl);o=np.array([(N+h)*cl*co,(N+h)*cl*so,(N*(1-e2)+h)*sl])
    E=np.array([[-so,-sl*co,cl*co],[co,-sl*so,cl*so],[0,cl,sl]])
    xyz=enu@E.T+o;x,y,z=xyz.T;rho=np.hypot(x,y);phi=np.arctan2(z,rho*(1-e2))
    for _ in range(8):
        N=a/np.sqrt(1-e2*np.sin(phi)**2);height=rho/np.cos(phi)-N
        phi=np.arctan2(z,rho*(1-e2*N/(N+height)))
    return np.column_stack([np.degrees(phi),np.degrees(np.arctan2(y,x)),height])

def prepare(root,asset_root,cfg,trajectory):
    np,_,_=dependencies();t=trajectory
    root.mkdir(parents=True,exist_ok=False)
    (root/'capture_config_used.json').write_text(json.dumps(cfg,indent=2),encoding='utf-8')
    cams=2 if cfg['camera']['stereo'] else 1
    w,h=cfg['camera']['resolution_wh'];fx=w*cfg['camera']['focal_length_mm']/cfg['camera']['horizontal_aperture_mm'];K=[fx,fx,w/2,h/2]
    for i in range(cams):
        c=root/f'mav0/cam{i}';(c/'data').mkdir(parents=True)
        text=f'sensor_type: camera\ncomment: synthetic pinhole camera, optical frame X right Y down Z forward\n'+matrix_yaml('T_BS',transform(cfg,i))
        text+=f'rate_hz: {cfg["camera"]["rate_hz"]}\nresolution: {json.dumps([w,h])}\ncamera_model: pinhole\nintrinsics: {json.dumps(K)}\ndistortion_model: radial-tangential\ndistortion_coefficients: [0.0, 0.0, 0.0, 0.0]\n'
        (c/'sensor.yaml').write_text(text,encoding='utf-8')
    im=cfg['imu'];idir=root/'mav0/imu0';idir.mkdir(parents=True)
    text='sensor_type: imu\ncomment: synthetic trajectory-derived specific force and angular velocity\n'+matrix_yaml('T_BS',np.eye(4))+f'rate_hz: {im["rate_hz"]}\n'
    for key in ['gyroscope_noise_density','gyroscope_random_walk','accelerometer_noise_density','accelerometer_random_walk']:
        text+=f'{key}: {im[key] if im["noise_enabled"] else 0.0}\n'
    (idir/'sensor.yaml').write_text(text,encoding='utf-8')
    write_csv(idir/'data.csv',['#timestamp [ns]','w_RS_S_x [rad s^-1]','w_RS_S_y [rad s^-1]','w_RS_S_z [rad s^-1]','a_RS_S_x [m s^-2]','a_RS_S_y [m s^-2]','a_RS_S_z [m s^-2]'],([int(ts),*om,*ac] for ts,om,ac in zip(t['ns'],t['gyro'],t['accel'])))
    gt=root/'mav0/state_groundtruth_estimate0';gt.mkdir(parents=True)
    (gt/'sensor.yaml').write_text('sensor_type: visual-inertial\ncomment: exact source trajectory with numerical derivatives, body is IMU frame\n'+matrix_yaml('T_BS',np.eye(4)),encoding='utf-8')
    header=['#timestamp [ns]']+[f'p_RS_R_{a} [m]' for a in 'xyz']+[f'q_RS_{a} []' for a in 'wxyz']+[f'v_RS_R_{a} [m s^-1]' for a in 'xyz']+[f'b_w_RS_S_{a} [rad s^-1]' for a in 'xyz']+[f'b_a_RS_S_{a} [m s^-2]' for a in 'xyz']
    write_csv(gt/'data.csv',header,([int(t['ns'][j]),*t['p'][j],*t['q'][j],*t['v'][j],*t['bg'][j],*t['ba'][j]] for j in range(len(t['ns']))))
    ex=cfg['extras'];ix=t['cam_indices']
    if ex['export_image_aligned_pose']:
        write_csv(root/'extras/pose_height.csv',['#timestamp [ns]','east_m','north_m','up_m','qw','qx','qy','qz','height_above_flat_ground_m'],([int(t['ns'][j]),*t['p'][j],*t['q'][j],t['p'][j,2]] for j in ix))
    if ex['export_synthetic_geodetic_gt']:
        lla=geodetic(t['p'][ix],ex)
        write_csv(root/'extras/gt_geodetic.csv',['#timestamp [ns]','latitude_deg','longitude_deg','ellipsoid_height_m'],([int(t['ns'][j]),*val] for j,val in zip(ix,lla)))
    if ex['copy_reference_map_and_dem']:
        for name in ['01_map','07_dem']:
            if (asset_root/name).exists():shutil.copytree(asset_root/name,root/'extras'/name)
    cal=root/'calibration';cal.mkdir()
    chain={}
    for i in range(cams):
        chain[f'cam{i}']={'T_imu_cam':transform(cfg,i).tolist(),'cam_overlaps':[1-i] if cams==2 else [],'camera_model':'pinhole','distortion_model':'radtan','distortion_coeffs':[0.,0.,0.,0.],'intrinsics':K,'resolution':[w,h],'rostopic':f'/cam{i}/image_raw','timeshift_cam_imu':0.0}
    # JSON is valid YAML; this file is convenient calibration input, not an estimator configuration.
    (cal/'kalibr_imucam_chain.yaml').write_text(json.dumps(chain,indent=2),encoding='utf-8')
    manifest={'status':'prepared_no_images','synthetic':True,'imu_source':'central finite differences of the same baked USD poses used for rendering; not PhysX IMU readings','duration_s':t['duration_s'],'imu_samples':len(t['ns']),'camera_frames_expected_per_camera':len(ix),'camera_count':cams,'timestamp_origin_ns':cfg['timestamp_origin_ns'],'timestamp_semantics':'integer nanoseconds at an arbitrary synthetic epoch; no real acquisition UTC claim','world_frame':'ENU metres, Z up','quaternion':'Hamilton wxyz, body/IMU to world','accelerometer':'specific force R_WB.T @ (a_world - gravity_world) + bias + noise','noise_enabled':im['noise_enabled'],'numerical_derivative_dt_s':t['dt'],'geodetic_origin_is_synthetic':True,'reference_assets_note':'copied reference map/DEM must match source scene; not regenerated by exporter','OpenVINS_status':'not executed; format alone does not configure or run OpenVINS'}
    (root/'manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
    return manifest
