"""Update the baked figure-eight trajectory without rebuilding the environment."""
import argparse, json, math, os, shutil, sys
from pathlib import Path
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--height',type=float,default=30,help='Nominal altitude in metres')
p.add_argument('--x-range',type=float,default=40,help='East-west half-span in metres')
p.add_argument('--y-range',type=float,default=25,help='North-south half-span in metres')
p.add_argument('--duration',type=float,default=60,help='Motion duration after initial hold, seconds')
p.add_argument('--hold',type=float,default=3,help='Initial stationary duration, seconds')
p.add_argument('--z-amplitude',type=float,default=3.5)
p.add_argument('--roll',type=float,default=5,help='Roll amplitude in degrees')
p.add_argument('--pitch',type=float,default=6,help='Pitch amplitude in degrees')
p.add_argument('--yaw',type=float,default=18,help='Yaw amplitude in degrees')
p.add_argument('--output',type=Path,help='Optional different output USD path')
a=p.parse_args()
if a.duration<=0 or a.hold<0 or a.height<=0: p.error('duration/height must be positive and hold nonnegative')
if a.x_range<0 or a.y_range<0 or a.z_amplitude<0:p.error('ranges and z-amplitude must be nonnegative')
root=Path(__file__).resolve().parent
lib=Path('D:/isaac-sim-standalone-6.2.0/extscache/omni.usd.libs-1.0.3+187cf21b.wx64.r.cp312')
sys.path.insert(0,str(lib));dll=os.add_dll_directory(str(lib/'bin'))
from pxr import Usd,Gf
src=root/'openvins_drone_lab.usda'
dst=a.output.resolve() if a.output else src
if dst==src:
 backup=root/'openvins_drone_lab.before_trajectory_edit.usda'
 if not backup.exists():shutil.copy2(src,backup)
else:
 dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(src,dst)
s=Usd.Stage.Open(str(dst));rig=s.GetPrimAtPath('/World/DroneRig')
tr=rig.GetAttribute('xformOp:translate');rot=rig.GetAttribute('xformOp:orient')
tr.Clear();rot.Clear();tr.Set(Gf.Vec3d(0,0,a.height));rot.Set(Gf.Quatf(1))
rate=200;end=round((a.hold+a.duration)*rate)
s.SetTimeCodesPerSecond(rate);s.SetStartTimeCode(0);s.SetEndTimeCode(end)
for n in range(end+1):
 t=n/rate;u=max(0,min(1,(t-a.hold)/a.duration));theta=2*math.pi*(10*u**3-15*u**4+6*u**5);env=math.sin(math.pi*u)**2
 tr.Set(Gf.Vec3d(a.x_range*math.sin(theta),a.y_range*math.sin(2*theta),a.height+a.z_amplitude*env*math.sin(3*theta)),n)
 q=(Gf.Rotation(Gf.Vec3d(0,0,1),a.yaw*env*math.sin(theta))*Gf.Rotation(Gf.Vec3d(0,1,0),a.pitch*env*math.sin(3*theta))*Gf.Rotation(Gf.Vec3d(1,0,0),a.roll*env*math.sin(2*theta))).GetQuat()
 rot.Set(Gf.Quatf(q),n)
s.GetRootLayer().Save()
settings=vars(a).copy();settings['output']=str(dst);settings['pose_sample_rate_hz']=rate
(dst.parent/'trajectory_settings.json').write_text(json.dumps(settings,indent=2),encoding='utf-8')
print('Saved',dst,'with',end+1,'pose samples')
print('Close and reopen the USD in Isaac Sim to reload the trajectory.')
if a.height-a.z_amplitude<13:print('WARNING: altitude may intersect the tallest obstacles (~12 m).')
if a.x_range>90 or a.y_range>70:print('WARNING: trajectory approaches or exceeds the scene boundary.')
