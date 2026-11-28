import argparse,json
from pathlib import Path
from project_paths import load_capture_config
p=argparse.ArgumentParser();p.add_argument('--check',action='store_true');args,unknown=p.parse_known_args()
print('IMPORT_SIMULATION_APP',flush=True)
from isaacsim import SimulationApp
print('START_SIMULATION_APP',flush=True)
app=SimulationApp({'headless':args.check,'width':960,'height':720})
import omni.usd
import omni.replicator.core as rep
import isaacsim.core.experimental.utils.app as app_utils
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.sensors.experimental.physics import IMUSensor
from pxr import UsdGeom
root=Path(__file__).resolve().parent
omni.usd.get_context().open_stage(str(root/'openvins_drone_lab.usda'))
for _ in range(15):app.update()
s=omni.usd.get_context().get_stage()
SimulationManager.setup_simulation(dt=.005,device='cpu')
imu=IMUSensor('/World/DroneRig/IMU')
# Render product fixes the camera resolution; capture/export is a separate step.
rp=rep.create.render_product('/World/DroneRig/Camera',(752,480))
rp_right=rep.create.render_product('/World/DroneRig/CameraRight',(752,480))
rgb_right=rep.AnnotatorRegistry.get_annotator('rgb');rgb_right.attach([rp_right])
rgb=rep.AnnotatorRegistry.get_annotator('rgb');rgb.attach([rp])
if args.check:
 diagnostic=Path(load_capture_config()['output_root'])/'diagnostics'
 diagnostic.mkdir(parents=True,exist_ok=True)
 app_utils.play()
 readings=[]
 for i in range(45):
  app.update()
  reading=imu.get_sensor_reading(read_gravity=True)
  if reading.is_valid:readings.append([reading.time,reading.linear_acceleration_x,reading.linear_acceleration_y,reading.linear_acceleration_z])
 frame=rgb.get_data();right_frame=rgb_right.get_data()
 result={'valid_imu_readings':len(readings),'last_readings':readings[-3:],'rgb_shape':list(frame.shape),'right_rgb_shape':list(right_frame.shape),'camera_count':2,'baseline_m':0.2}
 (diagnostic/'runtime_check.json').write_text(json.dumps(result,indent=2))
 if frame.size:
  from PIL import Image
  Image.fromarray(frame).save(diagnostic/'camera_preview.png')
  Image.fromarray(right_frame).save(diagnostic/'camera_right_preview.png')
 for _ in range(600):app.update()
 motion=imu.get_sensor_reading(read_gravity=True)
 result['motion_reading']={'time_s':motion.time,'valid':motion.is_valid,'accel':[motion.linear_acceleration_x,motion.linear_acceleration_y,motion.linear_acceleration_z],'gyro':[motion.angular_velocity_x,motion.angular_velocity_y,motion.angular_velocity_z]}
 (diagnostic/'runtime_check.json').write_text(json.dumps(result,indent=2))
 print('ENVIRONMENT_CHECK',result,flush=True)
 app_utils.stop()
 UsdGeom.Imageable(s.GetPrimAtPath('/World/DroneRig')).MakeInvisible()
 map_rp=rep.create.render_product('/World/MapCamera',(2000,1600))
 map_rgb=rep.AnnotatorRegistry.get_annotator('rgb');map_rgb.attach([map_rp])
 app_utils.play()
 for _ in range(60):app.update()
 map_frame=map_rgb.get_data()
 if map_frame.size:
  from PIL import Image
  Image.fromarray(map_frame).save(str(root/'01_map/reference_map.png'))
  metadata=json.loads((root/'01_map/map_metadata.json').read_text())
  metadata['map_status']='reference_map.png rendered from MapCamera with DroneRig hidden'
  (root/'01_map/map_metadata.json').write_text(json.dumps(metadata,indent=2))
  print('MAP_RENDERED',list(map_frame.shape),flush=True)
 else:raise RuntimeError('Map render returned no pixels')
 app.close()
else:
 from omni.kit.viewport.utility import get_active_viewport
 viewport=get_active_viewport()
 if viewport:viewport.set_active_camera('/World/Overview')
 while app.is_running():app.update()
 app.close()






