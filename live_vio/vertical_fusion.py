"""Satellite-free vertical navigation for the current yaw-only Isaac flight model."""
import json
import math
from pathlib import Path

import numpy as np


SETTINGS = {
    'seed': 319, 'barometer_sigma_m': .30,
    'laser_sigma_m': .005, 'laser_mount_below_body_m': .12,
    'stereo_focal_px': 470., 'stereo_baseline_m': .20,
}


class SimulatedHeightSensors:
    """Only this sensor generator uses simulator state. Observations include independent noise."""

    def __init__(self, boxes):
        self.rng = np.random.default_rng(SETTINGS['seed'])
        self.pad = next((b for b in boxes if b['name'].endswith('/LandingMarker/WhiteBoard')), None)
        self.datum = self.pad['position'][2]+self.pad['size'][2]/2 if self.pad else None

    def observe(self, frame, elapsed, position):
        x, y, z = position
        observations = {}
        if frame % 2 == 0:
            drift = .42*math.sin(elapsed/50)+.004*elapsed
            observations['barometer'] = z+drift+self.rng.normal(0.,SETTINGS['barometer_sigma_m'])
        if self.pad:
            cx,cy,_ = self.pad['position']
            sx,sy,_ = self.pad['size']
            distance = z-SETTINGS['laser_mount_below_body_m']-self.datum
            # Simulated down beam over the surveyed flat landing board. Ignore off-board returns.
            if abs(x-cx)<sx/2-.1 and abs(y-cy)<sy/2-.1 and .2<=distance<=10.:
                observations['laser'] = distance+self.rng.normal(0.,SETTINGS['laser_sigma_m'])
        return observations


def stereo_range(left, right):
    """Sparse rectified stereo on the central footprint, with two-way matching.

    Returns optical depth and quality counts for this sampled ROI. A weak or
    nonplanar match set does not produce a metric range.
    """
    left=np.asarray(left,dtype=np.float32)
    right=np.asarray(right,dtype=np.float32)
    focal_baseline=SETTINGS['stereo_focal_px']*SETTINGS['stereo_baseline_m']
    disparities=np.arange(6,95)
    h,w=left.shape
    depths=[]
    tested=0
    candidates=0
    for row in range(h//2-44,h//2+45,22):
        for col in range(w//2-55,w//2+56,22):
            candidates+=1
            # Use the strongest local corner/gradient in each cell to avoid sampling a flat pixel.
            region=left[row-7:row+8,col-7:col+8]
            dy,dx=np.gradient(region)
            iy,ix=np.unravel_index(np.argmax(np.abs(dx*dy)),region.shape)
            y,x=row+iy-7,col+ix-7
            patch=left[y-3:y+4,x-3:x+4]
            if patch.std()<7.: continue
            tested+=1
            offsets=np.arange(-3,4)
            scan=right[y-3:y+4,(x-disparities)[:,None]+offsets].transpose(1,0,2).reshape(len(disparities),49)
            template=patch.ravel()-patch.mean()
            scan-=scan.mean(axis=1,keepdims=True)
            scores=(scan*template).sum(axis=1)/np.maximum(1e-6,np.linalg.norm(scan,axis=1)*np.linalg.norm(template))
            first=int(np.argmax(scores))
            score=float(scores[first])
            alternate=np.abs(np.arange(len(disparities))-first)>2
            if score<.80 or score-float(scores[alternate].max())<.045:continue
            disparity=float(disparities[first])
            # Check that the matched right patch also picks the original left patch.
            rx=x-int(disparity)
            backward=left[y-3:y+4,(rx+disparities)[:,None]+offsets].transpose(1,0,2).reshape(len(disparities),49)
            base=right[y-3:y+4,rx-3:rx+4].ravel()
            base=base-base.mean()
            backward-=backward.mean(axis=1,keepdims=True)
            reverse=(backward*base).sum(axis=1)/np.maximum(1e-6,np.linalg.norm(backward,axis=1)*np.linalg.norm(base))
            if abs(int(np.argmax(reverse))-first)>1: continue
            if 0<first<len(disparities)-1:
                a,b,c=scores[first-1:first+2]
                denominator=a-2*b+c
                if denominator < -1e-6:disparity+=float(np.clip(.5*(a-c)/denominator,-.5,.5))
            depths.append(focal_baseline/disparity)
    ratio=len(depths)/max(tested,1)
    if len(depths)<8:return None,ratio,0.,tested,candidates
    median=float(np.median(depths))
    tolerance=max(.04,min(.45,median*median/focal_baseline*.3))
    inliers=[d for d in depths if abs(d-median)<=tolerance]
    inlier_ratio=len(inliers)/len(depths)
    quality = ratio>=.30 and inlier_ratio>=.50 and len(inliers)>=8
    return (float(np.median(inliers)) if quality and 1.03<=median<=14. else None,
            ratio,inlier_ratio,tested,candidates)


class HeightFilter:
    """Sequential Z-only Kalman updates over [Z, Vz, IMU bias, barometric bias]."""

    def __init__(self):
        self.x=np.zeros(4)
        self.P=np.diag([4.,1.,.09,1.])
        self.time=None
        self.initialized=False
        self.rejected={}
        self.isolated_until={}

    def predict(self, timestamp, vertical_acceleration):
        dt=timestamp-self.time if self.time is not None else 0.
        self.time=timestamp
        if not self.initialized or not 0.<dt<.2:return
        half=dt*dt/2
        f=np.array([[1.,dt,-half,0.],[0.,1.,-dt,0.],[0.,0.,1.,0.],[0.,0.,0.,1.]])
        self.x=f@self.x+vertical_acceleration*np.array([half,dt,0.,0.])
        self.P=f@self.P@f.T+np.diag([1e-4,1e-2,.001,.008])*dt

    def observe(self, name, value, sigma):
        if not math.isfinite(value):return False
        if not self.initialized:
            self.x[0]=value
            self.initialized=True
        h=np.array([1.,0.,0.,1. if name=='barometer' else 0.])
        error=value-float(h@self.x)
        ph=self.P@h
        variance=float(h@ph)+sigma*sigma
        if self.time<self.isolated_until.get(name,-1.):return False
        if error*error>3.841459*variance:
            self.rejected[name]=self.rejected.get(name,0)+1
            if self.rejected[name]>=5:
                self.isolated_until[name]=self.time+2.
                self.rejected[name]=0
            return False
        self.rejected[name]=0
        gain=ph/variance
        self.x=self.x+gain*error
        residual=np.eye(4)-np.outer(gain,h)
        self.P=residual@self.P@residual.T+np.outer(gain,gain)*sigma*sigma
        return True


class VerticalNavigation:
    def __init__(self, boxes, gravity=9.81):
        self.sensors=SimulatedHeightSensors(boxes)
        self.filter=HeightFilter()
        self.gravity=gravity
        self.history=[]
        self.visual_ok=False
        self.visual_since=None
        self.quality_good=False
        self.last_pad_laser_time=None
        self.summary={}

    def frame(self, index, elapsed, origin_ns, imu, simulated_position, images=None):
        observations=self.sensors.observe(index,elapsed,simulated_position)
        for sample in imu:
            self.filter.predict((int(sample[0])-origin_ns)*1e-9,float(sample[6])-self.gravity)
        estimate=self.filter
        datum=self.sensors.datum
        laser=observations.get('laser')
        # The laser simulator emits a range only for the surveyed board. A recent
        # return authorizes stereo on that datum without a global XY observation.
        if laser is not None:self.last_pad_laser_time=elapsed
        near_pad=self.last_pad_laser_time is not None and elapsed-self.last_pad_laser_time<=.4
        inferred_range=estimate.x[0]-datum-SETTINGS['laser_mount_below_body_m'] if datum is not None and estimate.initialized else None
        depth=None
        ratio=inliers=0.
        if images is not None and near_pad and inferred_range is not None and .7<inferred_range<15.:
            depth,ratio,inliers,_,_=stereo_range(*images)
        if depth is not None and inferred_range is not None and abs(depth-inferred_range)>max(.5,.15*inferred_range):
            depth=None
        disagreement=depth is not None and laser is not None and abs(depth-laser)>.05
        good=depth is not None and not disagreement
        if index%4==0:
            if good!=self.quality_good or self.visual_since is None:self.visual_since=elapsed
            self.quality_good=good
            if self.visual_ok and not good and elapsed-self.visual_since>=.5:self.visual_ok=False
            if not self.visual_ok and good and elapsed-self.visual_since>=2.:self.visual_ok=True

        accepted=[]
        if laser is not None:
            height=laser+datum+SETTINGS['laser_mount_below_body_m']
            if estimate.observe('laser',height,.008 if laser<1.5 else (.05 if self.visual_ok and not disagreement else .012)):
                accepted.append('laser')
        if self.visual_ok and good:
            sigma=max(.025,.15*depth*depth/(SETTINGS['stereo_focal_px']*SETTINGS['stereo_baseline_m']))
            if laser is not None and laser<1.5:sigma=max(sigma,.10)
            if estimate.observe('stereo',depth+datum+SETTINGS['laser_mount_below_body_m'],sigma):
                accepted.append('stereo')
        if 'barometer' in observations:
            sigma=.30 if laser is None and not self.visual_ok else 1.4
            if estimate.observe('barometer',observations['barometer'],sigma):accepted.append('barometer')
        if not estimate.initialized:return
        if index%4==0:
            z=float(estimate.x[0])
            self.history.append([round(elapsed,6),round(z,6)])
            self.summary=dict(primary='laser' if 'laser' in accepted and (laser<1.5 or not self.visual_ok or disagreement)
                              else 'stereo' if 'stereo' in accepted else 'laser' if 'laser' in accepted
                              else 'barometer' if 'barometer' in accepted else 'inertial',
                              sources=accepted,stereo_valid_ratio=round(ratio,3),stereo_inlier_ratio=round(inliers,3),
                              stereo_laser_disagreement=bool(disagreement),stereo_ready=self.visual_ok,
                              laser_range_m=laser,stereo_range_m=depth,
                              barometric_height_m=observations.get('barometer'),sigma_m=round(math.sqrt(estimate.P[0,0]),5))
        return accepted

    def save(self, output):
        target=Path(output)/'fused_height.json'
        temporary=target.with_suffix('.json.tmp')
        temporary.write_text(json.dumps(dict(points=self.history,status=self.summary),separators=(',',':')),encoding='utf-8')
        temporary.replace(target)
