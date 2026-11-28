"""Offline check of an online session; this evaluator is never fed back into the estimator."""
import argparse,csv,json,sys
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('session',type=Path);a=p.parse_args();run=a.session
sys.path.insert(0,'D:/IssacProjects/IsaacSim_OpenVINS_基础环境')
from euroc_export import dependencies,matrix
np,_,_=dependencies()
capture=json.loads((run/'capture.json').read_text());root=Path(capture['sequence']);e=np.loadtxt(run/'estimate.tum',ndmin=2);assert np.isfinite(e).all() and np.all(np.diff(e[:,0])>0)
with (root/'mav0/state_groundtruth_estimate0/data.csv').open() as f:gt=list(csv.reader(f))[1:]
origin=int(gt[0][0]);t=np.array([(int(x[0])-origin)*1e-9 for x in gt]);positions=np.array([[float(x) for x in r[1:4]] for r in gt]);target=np.column_stack([np.interp(e[:,0],t,positions[:,i]) for i in range(3)])
x=e[:,1:4];u,s,vt=np.linalg.svd((x-x.mean(0)).T@(target-target.mean(0)));d=np.eye(3);d[-1,-1]=np.linalg.det(u@vt);full=(x-x.mean(0))@u@d@vt+target.mean(0)
idx=round(e[0,0]*200);qgt=np.array([float(v) for v in gt[idx][4:8]]);qest=np.array([e[0,7],*e[0,4:7]]);R=matrix(qgt,np)@matrix(qest,np).T;first=x@R.T+(target[0]-R@x[0])
report=json.loads((run/'receiver_report.json').read_text());manifest=json.loads((root/'manifest.json').read_text());assert report['first_estimate_before_stream_end'] and not report['error'];assert report['counts']['frames']==manifest['images_written_per_camera'][0] and report['counts']['imu']==manifest['imu_samples']
report.update(dataset=str(root),first_estimate_s=float(e[0,0]),last_estimate_s=float(e[-1,0]),first_pose_aligned_position_rmse_m=float(np.sqrt(np.mean(np.sum((first-target)**2,axis=1)))),full_SE3_position_rmse_m=float(np.sqrt(np.mean(np.sum((full-target)**2,axis=1)))),full_SE3_max_error_m=float(np.linalg.norm(full-target,axis=1).max()),metric_scale_fixed_at_1=True,valid_session_transport=True,accuracy_acceptance_threshold_not_defined=True)
(run/'evaluation.json').write_text(json.dumps(report,indent=2),encoding='utf-8');np.savetxt(run/'position_comparison.csv',np.column_stack([e[:,0],first,full,target]),delimiter=',',header='time,first_x,first_y,first_z,full_x,full_y,full_z,gt_x,gt_y,gt_z',comments='');print(json.dumps(report,indent=2))
