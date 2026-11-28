"""Run the installed OpenVINS mono/stereo adapter on a selected compatible Isaac sequence."""
import argparse,json,subprocess,sys,csv
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('sequence',type=Path);p.add_argument('--result',type=Path,required=True);a=p.parse_args()
a.sequence=a.sequence.resolve();a.result=a.result.resolve();a.result.mkdir(parents=True,exist_ok=True)
if (a.result/'estimate.tum').exists():raise FileExistsError('Choose a new result folder; estimate.tum already exists')
config=json.loads((a.sequence/'capture_config_used.json').read_text(encoding='utf-8-sig'));m=json.loads((a.sequence/'manifest.json').read_text())
if m['status']!='complete':raise ValueError('Incomplete capture')
c=config['camera'];imu=config['imu']
if c['resolution_wh']!=[752,480] or c['focal_length_mm']!=4 or c['horizontal_aperture_mm']!=6.4 or c['body_offset_m']!=[0,0,-.12] or imu['rate_hz']!=200 or c['rate_hz']!=20:raise ValueError('This profile requires the verified 752x480 20Hz / 200Hz camera/IMU calibration')
if not imu['noise_enabled']:raise ValueError('Update the estimator noise calibration before running noise-free captures')
expected={'gyroscope_noise_density':.00016968,'accelerometer_noise_density':.002,'gyroscope_random_walk':.000019393,'accelerometer_random_walk':.003}
if any(abs(imu[k]-v)>1e-12 for k,v in expected.items()):raise ValueError('IMU noise differs from estimator profile')
def wslpath(path):
 path=Path(path).resolve();return '/mnt/'+path.drive[0].lower()+str(path)[2:].replace('\\','/')
profile='openvins_stereo_config' if c['stereo'] else 'openvins_mono_config'
if c['stereo'] and c['baseline_m']!=.2:raise ValueError('Stereo profile requires a 0.20m baseline')
cal=Path('D:/IssacProjects/IsaacSim_OpenVINS_基础环境')/profile/'estimator_config.yaml'
cmd=['wsl.exe','-d','Ubuntu-22.04','--','/home/starry/isaac_openvins/live_stereo_build/openvins_dataset',wslpath(cal),wslpath(a.sequence),wslpath(a.result/'estimate.tum')]
if c['stereo']:
 network=json.loads((cal.parent.parent/'live_vio/network_config.json').read_text(encoding='utf-8-sig'))
 library_dir=network.get('estimator_library_dir')
 if library_dir:cmd=cmd[:4]+['env','LD_LIBRARY_PATH='+library_dir]+cmd[4:]
with (a.result/'run.log').open('wb') as log:r=subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT)
report={'sequence':str(a.sequence),'exit_code':r.returncode,'input_camera_frames':m['camera_frames_expected_per_camera'],'camera_count':2 if c['stereo'] else 1,'algorithm':'OpenVINS stereo' if c['stereo'] else 'OpenVINS mono','status':'not_evaluated'}
lines=(a.result/'estimate.tum').read_text().strip().splitlines() if (a.result/'estimate.tum').exists() else []
report['estimated_poses']=len(lines);report['output_frame_fraction']=len(lines)/report['input_camera_frames']
if not lines:report.update(status='no_estimates',position_rmse_m=None)
else:
 # Use Isaac's bundled numerical dependencies; no additional Python environment install.
 sys.path.insert(0,'D:/IssacProjects/IsaacSim_OpenVINS_基础环境')
 from euroc_export import dependencies
 np,_,_=dependencies();e=np.array([[float(v) for v in line.split()] for line in lines]);assert np.isfinite(e).all() and np.all(np.diff(e[:,0])>0)
 with (a.sequence/'mav0/state_groundtruth_estimate0/data.csv').open() as f:gt=list(csv.reader(f))[1:]
 base=int(gt[0][0]);times=np.array([(int(x[0])-base)*1e-9 for x in gt]);pos=np.array([[float(v) for v in x[1:4]] for x in gt])
 truth=np.column_stack([np.interp(e[:,0],times,pos[:,i]) for i in range(3)])
 x=e[:,1:4];xc=x-x.mean(0);yc=truth-truth.mean(0);u,s,vt=np.linalg.svd(xc.T@yc);d=np.eye(3);d[-1,-1]=np.linalg.det(u@vt);aligned=xc@u@d@vt+truth.mean(0);err=np.linalg.norm(aligned-truth,axis=1)
 report.update(status='evaluated',first_estimate_s=float(e[0,0]),last_estimate_s=float(e[-1,0]),position_rmse_m=float(np.sqrt(np.mean(err**2))),position_max_error_m=float(err.max()),alignment='SE3 position alignment; scale fixed at 1; full matched trajectory',singular_values=s.tolist())
 np.savetxt(a.result/'aligned_positions.csv',np.column_stack([e[:,0],aligned,truth,err]),delimiter=',',header='time,est_x,est_y,est_z,gt_x,gt_y,gt_z,error',comments='')
(a.result/'evaluation.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
print(json.dumps(report,indent=2))
if r.returncode not in [0,3]:sys.exit(r.returncode)
