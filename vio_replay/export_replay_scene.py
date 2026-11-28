from pathlib import Path
import argparse,json,sys
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root))
from euroc_export import dependencies
np,Usd,Gf=dependencies()
from pxr import UsdGeom,UsdShade
scene=root/'openvins_drone_lab.usda';s=Usd.Stage.Open(str(scene))
p=argparse.ArgumentParser(description='Export visible static USD cubes for RViz')
p.add_argument('--output',type=Path,default=root/'scene/rviz_scene.json')
a=p.parse_args()
boxes=[]
for p in s.Traverse():
 if not str(p.GetPath()).startswith('/World/Environment/') or not p.IsA(UsdGeom.Cube):continue
 if UsdGeom.Imageable(p).ComputeVisibility(0)==UsdGeom.Tokens.invisible:continue
 c=UsdGeom.Cube(p);m=UsdGeom.Xformable(p).ComputeLocalToWorldTransform(0);t=Gf.Transform(m);q=t.GetRotation().GetQuat();color=[.5,.5,.5]
 mat=UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial()[0]
 if mat:
  shader=UsdShade.Shader.Get(s,str(mat.GetPath())+'/Shader')
  if shader and shader.GetInput('diffuseColor'):color=list(shader.GetInput('diffuseColor').Get())
 boxes.append(dict(name=str(p.GetPath()),position=list(t.GetTranslation()),quaternion_xyzw=[*q.GetImaginary(),q.GetReal()],size=[float(v*c.GetSizeAttr().Get()) for v in t.GetScale()],color=color))
out={'source_scene':'../openvins_drone_lab.usda','frame':'world','units':'metres','up_axis':'Z','method':'visible exact USD static geometry; not SLAM reconstruction','boxes':boxes}
a.output.parent.mkdir(parents=True,exist_ok=True)
a.output.write_text(json.dumps(out,indent=2)+'\n',encoding='utf-8')
print('Exported',len(boxes),'static scene boxes')
