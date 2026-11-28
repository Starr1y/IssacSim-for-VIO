from pathlib import Path
import sys,json
sys.path.insert(0,'D:/IssacProjects/IsaacSim_OpenVINS_基础环境')
from euroc_export import dependencies
np,Usd,Gf=dependencies()
from pxr import UsdGeom,UsdShade
scene=Path('D:/IssacProjects/IsaacSim_OpenVINS_基础环境/openvins_drone_lab.usda');s=Usd.Stage.Open(str(scene))
boxes=[]
for p in s.Traverse():
 if not str(p.GetPath()).startswith('/World/Environment/') or not p.IsA(UsdGeom.Cube):continue
 c=UsdGeom.Cube(p);m=UsdGeom.Xformable(p).ComputeLocalToWorldTransform(0);t=Gf.Transform(m);q=t.GetRotation().GetQuat();color=[.5,.5,.5]
 mat=UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial()[0]
 if mat:
  shader=UsdShade.Shader.Get(s,str(mat.GetPath())+'/Shader')
  if shader and shader.GetInput('diffuseColor'):color=list(shader.GetInput('diffuseColor').Get())
 boxes.append(dict(name=str(p.GetPath()),position=list(t.GetTranslation()),quaternion_xyzw=[*q.GetImaginary(),q.GetReal()],size=[float(v*c.GetSizeAttr().Get()) for v in t.GetScale()],color=color))
out={'source_scene':str(scene),'frame':'world','units':'metres','up_axis':'Z','method':'exact USD Cube world transforms; scene geometry, not reconstruction from VIO features','boxes':boxes}
Path('outputs/vio_replay/scene.json').write_text(json.dumps(out,indent=2))
print('Exported',len(boxes),'static scene boxes')
