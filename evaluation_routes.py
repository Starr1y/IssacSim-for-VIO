"""Generate identical 4 m square routes in the three controlled evaluation zones."""
import json,math,sys
from pathlib import Path
from datetime import datetime
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT))
from euroc_export import dependencies
np,Usd,Gf=dependencies()

def make_route(zone,height=6.,leg_s=5.):
 zones={z['id']:z for z in json.loads((ROOT/'evaluation_zones.json').read_text(encoding='utf-8'))['zones']}
 if zone not in zones:raise ValueError('zone must be rich, repeating or weak')
 if height<4 or height>60 or leg_s<2:raise ValueError('height must be 4..60 m; leg_s must be >=2 s')
 cfg=json.loads((ROOT/'capture_config.json').read_text(encoding='utf-8'));name='eval_'+zone+'_h'+str(height).replace('.','p')+'_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f');folder=Path(cfg['output_root'])/'evaluation_recordings'/name;folder.mkdir(parents=True)
 stage=Usd.Stage.Open(str(ROOT/'openvins_drone_lab.usda'));scene=folder/'route.usda';stage.GetRootLayer().Export(str(scene));s=Usd.Stage.Open(str(scene));rig=s.GetPrimAtPath('/World/DroneRig');tr=rig.GetAttribute('xformOp:translate');qt=rig.GetAttribute('xformOp:orient');tr.Clear();qt.Clear()
 cx,cy=zones[zone]['center'];points=[(cx-2,cy-2,height),(cx+2,cy-2,height),(cx+2,cy+2,height),(cx-2,cy+2,height),(cx-2,cy-2,height)];hold=5.;duration=hold+4*leg_s;steps=round(duration*200)
 tr.Set(Gf.Vec3d(*points[0]));qt.Set(Gf.Quatf(1));s.SetTimeCodesPerSecond(200);s.SetStartTimeCode(0);s.SetEndTimeCode(steps)
 for n in range(steps+1):
  t=n/200;elapsed=max(0,t-hold);leg=min(3,int(elapsed/leg_s));u=min(1.,(elapsed-leg*leg_s)/leg_s);h=10*u**3-15*u**4+6*u**5;p=[points[leg][i]+h*(points[leg+1][i]-points[leg][i]) for i in range(3)]
  phase=min(1.,elapsed/(4*leg_s));env=math.sin(math.pi*phase)**2;roll=2*env*math.sin(4*math.pi*phase);pitch=3*env*math.sin(2*math.pi*phase);yaw=5*env*math.sin(2*math.pi*phase)
  q=(Gf.Rotation(Gf.Vec3d(0,0,1),yaw)*Gf.Rotation(Gf.Vec3d(0,1,0),pitch)*Gf.Rotation(Gf.Vec3d(1,0,0),roll)).GetQuat();tr.Set(Gf.Vec3d(*p),n);qt.Set(Gf.Quatf(q),n)
 s.GetRootLayer().Save();cfg.update(scene_file=str(scene),sequence_name=name,duration_s=None,start_s=0.);cfg['extras']['copy_reference_map_and_dem']=False;cfg['rendering']={'renderer':'RaytracedLighting','anti_aliasing':2}
 config=folder/'capture_config.json';config.write_text(json.dumps(cfg,indent=2),encoding='utf-8');meta=dict(zone=zone,height_m=height,square_side_m=4,path_length_m=16,initial_hold_s=hold,leg_duration_s=leg_s,duration_s=duration,config=str(config),sequence=str(Path(cfg['output_root'])/name),result=str(Path(cfg['output_root'])/(name+'_result')))
 (folder/'route_metadata.json').write_text(json.dumps(meta,indent=2),encoding='utf-8');return meta

if __name__=='__main__':
 import argparse
 p=argparse.ArgumentParser();p.add_argument('--zone',choices=['rich','repeating','weak'],required=True);p.add_argument('--height',type=float,default=6);p.add_argument('--leg-s',type=float,default=5);a=p.parse_args();print(json.dumps(make_route(a.zone,a.height,a.leg_s),indent=2))
