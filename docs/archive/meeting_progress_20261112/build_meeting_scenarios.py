from pathlib import Path
import sys,json,shutil
sys.path.insert(0,str(Path('outputs').resolve()))
from euroc_export import dependencies
np,Usd,Gf=dependencies()
from pxr import UsdGeom,UsdShade,Sdf
root=Path('D:/IssacProjects/IsaacSim_OpenVINS_基础环境')
out=root/'meeting_scenarios';out.mkdir(exist_ok=True)
for height in [30,300]:
 scene=out/f'weak_field_{height}m.usda'
 s=Usd.Stage.Open(str(root/'openvins_drone_lab.usda'));s.GetRootLayer().Export(str(scene));s=Usd.Stage.Open(str(scene))
 for name in ['Features','Obstacles','Walls']:
  s.GetPrimAtPath('/World/Environment/'+name).SetActive(False)
 floor=s.GetPrimAtPath('/World/Environment/Floor')
 floor.GetAttribute('xformOp:scale').Set(Gf.Vec3f(100,100,.2))
 def material(name,color):
  m=UsdShade.Material.Define(s,'/World/FieldMaterials/'+name)
  sh=UsdShade.Shader.Define(s,str(m.GetPath())+'/Shader');sh.CreateIdAttr('UsdPreviewSurface')
  sh.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color));sh.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(1)
  m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(),'surface');return m
 soil=material('Soil',(.28,.23,.17));rowmat=material('Rows',(.30,.245,.18))
 UsdShade.MaterialBindingAPI.Apply(floor).Bind(soil)
 for i in range(125):
  cube=UsdGeom.Cube.Define(s,f'/World/Environment/FieldRows/R{i:03d}');cube.CreateSizeAttr(1)
  cube.AddTranslateOp().Set(Gf.Vec3d(0,-49.6+i*.8,.012));cube.AddScaleOp().Set(Gf.Vec3f(100,.025,.002))
  UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(rowmat)
 if height==300:
  attr=s.GetPrimAtPath('/World/DroneRig').GetAttribute('xformOp:translate')
  for t in attr.GetTimeSamples():
   v=attr.Get(t);attr.Set(Gf.Vec3d(v[0],v[1],v[2]+270),t)
  cam=s.GetPrimAtPath('/World/DroneRig/Camera');cam.GetAttribute('clippingRange').Set(Gf.Vec2f(.05,1000))
 s.GetRootLayer().customLayerData={'scenario':'procedural weak-contrast repeating parallel rows; no photoreal soil claim','height_m':height}
 s.GetRootLayer().Save()
 cfg=json.loads((root/'capture_config.json').read_text(encoding='utf-8-sig'))
 cfg.update(scene_file=str(scene),sequence_name=f'meeting_weak_field_{height}m_20261112')
 cfg['extras']['copy_reference_map_and_dem']=False
 (out/f'capture_weak_field_{height}m.json').write_text(json.dumps(cfg,indent=2),encoding='utf-8')
 assert len(s.GetPrimAtPath('/World/DroneRig').GetAttribute('xformOp:translate').GetTimeSamples())==12601
 print('CREATED',scene)
Path('outputs/meeting_progress').mkdir(exist_ok=True)
shutil.copy2(__file__,'outputs/meeting_progress/build_meeting_scenarios.py')
