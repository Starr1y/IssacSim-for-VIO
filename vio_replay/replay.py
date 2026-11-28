"""Isaac EuRoC replay for ROS 2 Humble: image, IMU, GT, offline-aligned VIO, USD scene."""
import argparse,csv,json,time,array
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from sensor_msgs.msg import Image,Imu,PointCloud2,PointField
from nav_msgs.msg import Path as RosPath
from geometry_msgs.msg import PoseStamped,TransformStamped
from visualization_msgs.msg import Marker,MarkerArray
from rosgraph_msgs.msg import Clock
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster,StaticTransformBroadcaster
from PIL import Image as PILImage

def read_csv(path):
 with open(path,newline='',encoding='utf-8-sig') as f:return list(csv.reader(f))[1:]

def stamp(ns):
 from builtin_interfaces.msg import Time
 s=Time();s.sec=int(ns)//1000000000;s.nanosec=int(ns)%1000000000;return s

def pose(ns,p,q=(0,0,0,1)):
 v=PoseStamped();v.header.frame_id='world';v.header.stamp=stamp(ns)
 v.pose.position.x,v.pose.position.y,v.pose.position.z=map(float,p)
 v.pose.orientation.x,v.pose.orientation.y,v.pose.orientation.z,v.pose.orientation.w=map(float,q);return v

class Replay(Node):
 def __init__(self,a):
  super().__init__('isaac_vio_replay');self.a=a;self.root=Path(a.sequence)
  cfg=json.loads((self.root/'capture_config_used.json').read_text(encoding='utf-8-sig'))
  meta=json.loads((self.root/'manifest.json').read_text());assert meta['status']=='complete'
  self.stereo=cfg['camera']['stereo']
  self.cam=read_csv(self.root/'mav0/cam0/data.csv');self.imu=read_csv(self.root/'mav0/imu0/data.csv');gt=read_csv(self.root/'mav0/state_groundtruth_estimate0/data.csv')
  self.right=read_csv(self.root/'mav0/cam1/data.csv') if self.stereo else []
  if self.stereo:assert self.right==self.cam,'Stereo timestamps/filenames differ'
  self.gt={int(v[0]):v for v in gt};self.origin=int(self.imu[0][0]);self.i=0;self.ii=0;self.ei=0;self.paused=False;self.done=False
  e=np.loadtxt(Path(a.result)/'estimate.tum',ndmin=2);assert e.shape[1]==8 and np.isfinite(e).all()
  times=np.array([(int(v[0])-self.origin)/1e9 for v in gt]);positions=np.array([[float(v) for v in row[1:4]] for row in gt])
  assert e[0,0]>=times[0]-1e-6 and e[-1,0]<=times[-1]+1e-6
  truth=np.column_stack([np.interp(e[:,0],times,positions[:,j]) for j in range(3)])
  x=e[:,1:4];u,s,vt=np.linalg.svd((x-x.mean(0)).T@(truth-truth.mean(0)));d=np.eye(3);d[-1,-1]=np.linalg.det(u@vt)
  aligned=(x-x.mean(0))@u@d@vt+truth.mean(0)
  self.est=[(self.origin+round(float(t)*1e9),p) for t,p in zip(e[:,0],aligned)]
  self.feature_rotation=u@d@vt;self.feature_translation=truth.mean(0)-x.mean(0)@self.feature_rotation
  self.feature_file=Path(a.result)/'features.jsonl';self.feature_index=0
  self.feature_records=[json.loads(v) for v in self.feature_file.read_text().splitlines() if v] if self.feature_file.exists() else []
  self.feature_track_folder=Path(a.result)/'feature_tracks'
  self.feature_clouds=[self.create_publisher(PointCloud2,topic,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)) for topic in ['/live/points_msckf','/live/points_slam']]
  self.feature_image=self.create_publisher(Image,'/live/trackhist',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
  self.feature_counts=[0,0]

  self.gtpath=RosPath();self.gtpath.header.frame_id='world';self.epath=RosPath();self.epath.header.frame_id='world'
  qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
  self.pubgt=self.create_publisher(RosPath,'/vio/ground_truth',qos);self.pubest=self.create_publisher(RosPath,'/vio/estimate_aligned',qos)
  self.pubscene=self.create_publisher(MarkerArray,'/vio/scene',qos);self.pubstatus=self.create_publisher(Marker,'/vio/alignment_notice',qos)
  self.pubim=self.create_publisher(Image,'/camera/image_raw',qos);self.pubright=self.create_publisher(Image,'/camera/right/image_raw',qos);self.pubimu=self.create_publisher(Imu,'/imu0',100)
  self.pubclock=self.create_publisher(Clock,'/clock',10);self.tf=TransformBroadcaster(self);self.static_tf=StaticTransformBroadcaster(self)
  transforms=[]
  for i in range(2 if self.stereo else 1):
   tf=TransformStamped();tf.header.frame_id='sim_body';tf.child_frame_id='camera_optical' if i==0 else 'camera_right_optical'
   offset=cfg['camera']['body_offset_m'];tf.transform.translation.x=float(offset[0])+i*float(cfg['camera']['baseline_m']);tf.transform.translation.y=float(offset[1]);tf.transform.translation.z=float(offset[2]);tf.transform.rotation.x=1.;transforms.append(tf)
  self.static_tf.sendTransform(transforms)
  self.create_service(Trigger,'/vio_replay/toggle_pause',self.toggle)
  self.scene=json.loads(Path(a.scene).read_text());self.publish_scene()
  self.create_timer(2.,self.publish_scene)
  self.timer=self.create_timer(1./(cfg['camera']['rate_hz']*a.speed),self.tick)
  self.get_logger().info('VIO path uses full-trajectory GT-based SE3 position alignment, fixed scale. Visualization only; estimator was run offline without GT. Path orientation placeholders are not orientation estimates.')
  self.image_count=0;self.imu_count=0;self.ready_at=time.monotonic()+2.
 def toggle(self,req,res):
  self.paused=not self.paused;res.success=True;res.message='paused' if self.paused else 'playing';return res
 def publish_scene(self):
  arr=MarkerArray()
  for i,b in enumerate(self.scene['boxes']):
   m=Marker();m.header.frame_id='world';m.ns='usd_scene';m.id=i;m.type=Marker.CUBE;m.action=Marker.ADD
   m.pose=pose(0,b['position'],b['quaternion_xyzw']).pose
   m.scale.x,m.scale.y,m.scale.z=map(float,b['size']);m.color.r,m.color.g,m.color.b=map(float,b['color']);m.color.a=1.;arr.markers.append(m)
  self.pubscene.publish(arr)
  if self.done:
   c=Clock();c.clock=stamp(int(self.cam[-1][0]));self.pubclock.publish(c)
  m=Marker();m.header.frame_id='world';m.ns='notice';m.id=0;m.type=Marker.TEXT_VIEW_FACING;m.pose.position.z=55.;m.pose.orientation.w=1.;m.scale.z=2.;m.color.r=1.;m.color.g=.7;m.color.a=1.
  m.text='GT green | VIO red\nVIO uses offline GT alignment (SE3, scale=1)\nScene is USD geometry, not SLAM reconstruction';self.pubstatus.publish(m)
 def publish_features(self,ns):
  record=None
  while self.feature_index<len(self.feature_records) and self.feature_records[self.feature_index]['timestamp_ns']<=ns:
   record=self.feature_records[self.feature_index];self.feature_index+=1
  if record is None:return
  for i,key in enumerate(['msckf','slam']):
   points=np.asarray(record[key],dtype=float).reshape(-1,3);points=points@self.feature_rotation+self.feature_translation
   msg=PointCloud2();msg.header.stamp=stamp(record['timestamp_ns']);msg.header.frame_id='world';msg.height=1;msg.width=len(points)
   msg.fields=[PointField(name=name,offset=j*4,datatype=PointField.FLOAT32,count=1) for j,name in enumerate(['x','y','z'])]
   msg.is_bigendian=False;msg.point_step=12;msg.row_step=12*len(points);msg.is_dense=True;msg.data=array.array('B',points.astype('<f4').tobytes());self.feature_clouds[i].publish(msg);self.feature_counts[i]+=1
  image=self.feature_track_folder/(str(record['timestamp_ns'])+'.png')
  if image.exists():
   pixels=PILImage.open(image).convert('RGB');msg=Image();msg.header.stamp=stamp(record['timestamp_ns']);msg.header.frame_id='camera_optical';msg.width,msg.height=pixels.size;msg.encoding='rgb8';msg.step=msg.width*3;msg.data=array.array('B',pixels.tobytes());self.feature_image.publish(msg)

 def tick(self):
  if self.paused or self.done or time.monotonic()<self.ready_at:return
  if self.i>=len(self.cam):
   self.done=True;self.get_logger().info(f'REPLAY_COMPLETE images={self.image_count} imu={self.imu_count} gt={len(self.gtpath.poses)} vio={len(self.epath.poses)}')
   # Main loop handles shutdown after the callback returns.
   return
  row=self.cam[self.i];ns=int(row[0])
  while self.ii<len(self.imu) and int(self.imu[self.ii][0])<=ns:
   v=self.imu[self.ii];n=int(v[0]);c=Clock();c.clock=stamp(n);self.pubclock.publish(c)
   msg=Imu();msg.header.stamp=stamp(n);msg.header.frame_id='sim_body';msg.orientation_covariance[0]=-1.
   msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z=map(float,v[1:4]);msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z=map(float,v[4:7]);self.pubimu.publish(msg)
   self.ii+=1;self.imu_count+=1
  gt=self.gt[ns];p=pose(ns,[float(v) for v in gt[1:4]],[float(v) for v in gt[5:8]]+[float(gt[4])]);self.gtpath.poses.append(p);self.gtpath.header.stamp=stamp(ns);self.pubgt.publish(self.gtpath)
  while self.ei<len(self.est) and self.est[self.ei][0]<=ns:
   t,pos=self.est[self.ei];self.epath.poses.append(pose(t,pos));self.ei+=1
  self.epath.header.stamp=stamp(ns);self.pubest.publish(self.epath)
  t=TransformStamped();t.header=p.header;t.child_frame_id='sim_body';t.transform.translation.x=p.pose.position.x;t.transform.translation.y=p.pose.position.y;t.transform.translation.z=p.pose.position.z;t.transform.rotation=p.pose.orientation;self.tf.sendTransform(t)
  pixels=PILImage.open(self.root/'mav0/cam0/data'/row[1]).convert('L');msg=Image();msg.header.stamp=stamp(ns);msg.header.frame_id='camera_optical';msg.width,msg.height=pixels.size;msg.encoding='mono8';msg.step=msg.width;msg.data=array.array('B',pixels.tobytes());self.pubim.publish(msg)
  if self.stereo:
   pixels=PILImage.open(self.root/'mav0/cam1/data'/row[1]).convert('L');right=Image();right.header.stamp=stamp(ns);right.header.frame_id='camera_right_optical';right.width,right.height=pixels.size;right.encoding='mono8';right.step=right.width;right.data=array.array('B',pixels.tobytes());self.pubright.publish(right)
  self.publish_features(ns)
  self.i+=1;self.image_count+=1
  if self.image_count%100==0:self.get_logger().info(f'REPLAY_PROGRESS images={self.image_count} feature_records={self.feature_index}')

def main():
 p=argparse.ArgumentParser();p.add_argument('--sequence',required=True);p.add_argument('--result',required=True);p.add_argument('--scene',required=True);p.add_argument('--speed',type=float,default=1.);p.add_argument('--exit-when-done',action='store_true');a=p.parse_args()
 if not 0<a.speed<=10:raise ValueError('speed must be >0 and <=10')
 rclpy.init();node=Replay(a)
 try:
  while rclpy.ok() and not (a.exit_when_done and node.done):rclpy.spin_once(node,timeout_sec=.1)
 except KeyboardInterrupt:pass
 finally:
  node.destroy_node()
  if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
