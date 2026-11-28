import json,time,csv
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from sensor_msgs.msg import Image,Imu
from nav_msgs.msg import Path as RosPath
from visualization_msgs.msg import MarkerArray
from rosgraph_msgs.msg import Clock
imu_expected={int(r[0]):[float(x) for x in r[1:]] for r in list(csv.reader(open('/mnt/d/IssacProjects/Outputs/openvins_full_20261031/mav0/imu0/data.csv')))[1:]}
seen_imu=set()
rclpy.init();n=Node('replay_validation');counts=dict(image=0,imu=0,gt=0,vio=0,scene=0,clock=0);last={};errors=[]
def cb(k,m):
 counts[k]+=1
 if k=='imu':
  ns=m.header.stamp.sec*1000000000+m.header.stamp.nanosec
  got=[m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z,m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z]
  if ns not in imu_expected or any(abs(x-y)>1e-10 for x,y in zip(got,imu_expected.get(ns,got))):errors.append('IMU payload mismatch')
  if ns in seen_imu:errors.append('duplicate IMU timestamp')
  seen_imu.add(ns)
 if k=='image':
  if (m.width,m.height,m.encoding)!=(752,480,'mono8'):errors.append('invalid image format')
 if k in ['gt','vio']:
  if m.header.frame_id!='world':errors.append('frame is not world')
  last[k]=len(m.poses)
 if k=='scene':
  last[k]=len(m.markers)
  if any(x.header.frame_id!='world' for x in m.markers):errors.append('scene frame')
 if k=='clock':last[k]=m.clock.sec*1000000000+m.clock.nanosec
qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
subs=[]
for k,typ,topic,q in [('image',Image,'/camera/image_raw',100),('imu',Imu,'/imu0',1000),('gt',RosPath,'/vio/ground_truth',qos),('vio',RosPath,'/vio/estimate_aligned',qos),('scene',MarkerArray,'/vio/scene',qos),('clock',Clock,'/clock',1000)]:subs.append(n.create_subscription(typ,topic,lambda m,k=k:cb(k,m),q))
start=time.monotonic()
while time.monotonic()-start<120:
 rclpy.spin_once(n,timeout_sec=.1)
 if counts['image']>=1261 and counts['imu']>=12601 and last.get('vio')==1209:break
report={'received':counts,'last_message_sizes':last,'errors':errors,'unique_imu_timestamps':len(seen_imu),'missing_imu_timestamps':len(set(imu_expected)-seen_imu)}
report['pass']=counts['image']==1261 and counts['imu']==12601 and last.get('gt')==1261 and last.get('vio')==1209 and last.get('scene')==637 and not errors
Path('/mnt/c/Users/starry/Documents/Codex/2026-10-24/du-q/outputs/vio_replay/ros_validation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
n.destroy_node();rclpy.shutdown()
raise SystemExit(0 if report['pass'] else 1)

