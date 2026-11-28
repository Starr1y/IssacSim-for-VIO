"""Receive a live sensor stream and publish local ROS topics. GT is visualization-only."""
import argparse,asyncio,base64,json,struct,threading,time,io,ssl,array,math
from pathlib import Path
import numpy as np
from PIL import Image as PILImage
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile,DurabilityPolicy
from sensor_msgs.msg import Image,Imu
from nav_msgs.msg import Path as RosPath
from std_msgs.msg import Bool
from geometry_msgs.msg import PoseStamped,TransformStamped
from rosgraph_msgs.msg import Clock
from visualization_msgs.msg import Marker,MarkerArray
from tf2_ros import TransformBroadcaster,StaticTransformBroadcaster
from vertical_fusion import VerticalNavigation, SETTINGS as HEIGHT_SENSOR_SETTINGS

def stamp(ns):
 from builtin_interfaces.msg import Time
 s=Time();s.sec=ns//1000000000;s.nanosec=ns%1000000000;return s

def pose(ns,p,q=(0,0,0,1)):
 v=PoseStamped();v.header.stamp=stamp(ns);v.header.frame_id='world';v.pose.position.x,v.pose.position.y,v.pose.position.z=map(float,p);v.pose.orientation.x,v.pose.orientation.y,v.pose.orientation.z,v.pose.orientation.w=map(float,q);return v

def rot(q):
 x,y,z,w=q
 return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
def alignment_quaternion(truth,estimate):
 a=np.asarray(truth,dtype=float);b=np.asarray(estimate,dtype=float);a/=np.linalg.norm(a);b/=np.linalg.norm(b)
 # Hamilton xyzw: q_world_vio = q_world_body * inverse(q_vio_body).
 v=a[3]*(-b[:3])+b[3]*a[:3]+np.cross(a[:3],-b[:3]);w=a[3]*b[3]+np.dot(a[:3],b[:3]);q=np.r_[v,w];return q/np.linalg.norm(q)

class Bridge(Node):
 def __init__(self,a):
  super().__init__('isaac_live_receiver');self.a=a;self.active=False;self.ended=False;self.error=None;self.meta=None;self.started_wall=None;self.counts=dict(frames=0,imu=0,estimates=0,left_images=0,right_images=0);self.last_seq=-1;self.last_imu=-1;self.gt={};self.rotation=None;self.translation=None;self.first_estimate_wall=None;self.gtpath=RosPath();self.gtpath.header.frame_id='world';self.estpath=RosPath();self.estpath.header.frame_id='world';self.aligned_count=0;self.last_display_count=0
  self.report_lock=threading.Lock();self.estimator_initialized=False
  self.imu_origin_ns=None
  self.height_history=[];self.height_latest=None;self.height_written=None
  self.alignment_orientation=None;self.zero_result=None
  self.zero_request=Path(a.report).parent/'station/vio_zero_request.json'
  qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
  self.im=self.create_publisher(Image,'/camera/image_raw',qos);self.imright=self.create_publisher(Image,'/camera/right/image_raw',qos);self.imu=self.create_publisher(Imu,'/imu0',2000);self.clock=self.create_publisher(Clock,'/clock',100)
  self.gtpub=self.create_publisher(RosPath,'/vio/ground_truth',qos);self.estpub=self.create_publisher(RosPath,'/vio/estimate_aligned',qos);self.scene=self.create_publisher(MarkerArray,'/vio/scene',qos);self.notice=self.create_publisher(Marker,'/vio/alignment_notice',qos);self.tf=TransformBroadcaster(self);self.stf=StaticTransformBroadcaster(self)
  st=TransformStamped();st.header.frame_id='sim_body';st.child_frame_id='camera_optical';st.transform.translation.z=-.12;st.transform.rotation.x=1.;right=TransformStamped();right.header.frame_id='sim_body';right.child_frame_id='camera_right_optical';right.transform.translation.x=.2;right.transform.translation.z=-.12;right.transform.rotation.x=1.;self.stf.sendTransform([st,right])
  self.create_subscription(RosPath,'/live/estimate_raw',self.estimate,qos)
  self.create_subscription(Bool,'/live/estimator_initialized',self.initialization,qos)
  self.scene_data=json.loads(Path(a.scene).read_text())
  self.vertical_nav=VerticalNavigation(self.scene_data['boxes'])
  self.last_vertical_save=0.
  self.create_timer(1.,self.static)
  self.create_timer(.2,self.apply_display_zero)
  self.thread=threading.Thread(target=lambda:asyncio.run(self.remote() if self.a.relay_url else self.server()),daemon=True);self.thread.start()
 def static(self):
  self.save_report()
  self.save_height_history()
  arr=MarkerArray()
  for i,b in enumerate(self.scene_data['boxes']):
   m=Marker();m.header.frame_id='world';m.ns='scene';m.id=i;m.type=Marker.CUBE;m.pose=pose(0,b['position'],b['quaternion_xyzw']).pose;m.scale.x,m.scale.y,m.scale.z=map(float,b['size']);m.color.r,m.color.g,m.color.b=map(float,b['color']);m.color.a=1.;arr.markers.append(m)
  self.scene.publish(arr)
  m=Marker();m.header.frame_id='world';m.type=Marker.TEXT_VIEW_FACING;m.pose.position.z=55.;m.pose.orientation.w=1.;m.scale.z=2.;m.color.r=1.;m.color.g=.8;m.color.a=1.
  alignment='Manual XYZ display zero' if self.zero_result else 'First-pose display alignment'
  m.text=('STREAM ERROR' if self.error else 'SESSION ENDED' if self.ended else 'LIVE OpenVINS' if self.meta else 'WAITING FOR STREAM')+' | GT green / VIO red\n'+alignment+'\nEstimator uses image + IMU only'
  self.notice.publish(m)
 def initialization(self,msg):
  previous=self.estimator_initialized;self.estimator_initialized=bool(msg.data)
  if self.estimator_initialized and not previous:self.get_logger().info('ESTIMATOR_INITIALIZED: static initialization complete; first visual path may follow after motion')
  if previous!=self.estimator_initialized:self.save_report()
 def estimate(self,msg):
  if not msg.poses:return
  self.estimator_initialized=True
  ns=msg.poses[0].header.stamp.sec*1000000000+msg.poses[0].header.stamp.nanosec
  if self.rotation is None:
   if ns not in self.gt:return
   p=msg.poses[0].pose;truth=self.gt[ns];q=[p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w]
   self.rotation=rot(truth[3:])@rot(q).T;self.translation=np.array(truth[:3])-self.rotation@np.array([p.position.x,p.position.y,p.position.z])
   self.alignment_orientation=alignment_quaternion(truth[3:],q)
   self.publish_alignment(ns)
   self.first_estimate_wall=time.monotonic();self.get_logger().info('LIVE_ESTIMATE_STARTED: session is still streaming='+str(not self.ended))
  if len(msg.poses)<self.aligned_count:raise ValueError('Estimator path reset inside a session')
  out=self.estpath;out.header=msg.header;out.header.frame_id='world';previous=self.aligned_count
  for v in msg.poses[self.aligned_count:]:
   p=v.pose.position;aligned=self.rotation@np.array([p.x,p.y,p.z])+self.translation
   t=v.header.stamp.sec*1000000000+v.header.stamp.nanosec;out.poses.append(pose(t,aligned))
   self.record_height(t,float(aligned[2]))
  self.aligned_count=len(msg.poses)
  if previous==0 or self.aligned_count-self.last_display_count>=4 or self.ended:self.estpub.publish(out);self.last_display_count=self.aligned_count
  self.counts['estimates']=self.aligned_count
  if self.a.report:self.save_report()
 def publish_alignment(self, ns):
  transform=TransformStamped()
  transform.header.frame_id='world'
  transform.header.stamp=stamp(ns)
  transform.child_frame_id='vio_local'
  transform.transform.translation.x,transform.transform.translation.y,transform.transform.translation.z=map(float,self.translation)
  transform.transform.rotation.x,transform.transform.rotation.y,transform.transform.rotation.z,transform.transform.rotation.w=map(float,self.alignment_orientation)
  self.stf.sendTransform(transform)
 def apply_display_zero(self):
  try:
   request=json.loads(self.zero_request.read_text(encoding='utf-8'))
  except (OSError,ValueError):
   return
  if (self.zero_result and self.zero_result['id']==request['id']) or not self.estpath.poses:
   return
  last=self.estpath.poses[-1]
  ns=last.header.stamp.sec*1000000000+last.header.stamp.nanosec
  truth=self.gt.get(ns)
  if truth is None:
   return
  p=last.pose.position
  delta=np.asarray(truth[:3])-np.array([p.x,p.y,p.z])
  self.translation+=delta
  self.publish_alignment(ns)
  self.estpath.poses=[pose(ns,truth[:3])]
  self.last_display_count=self.aligned_count
  self.estpub.publish(self.estpath)
  self.height_history.clear()
  self.height_latest=self.height_written=None
  self.record_height(ns,truth[2])
  self.save_height_history()
  self.zero_result=dict(id=request['id'],timestamp_ns=str(ns),offset_m=delta.tolist())
  self.get_logger().info('DISPLAY_ZERO '+json.dumps(self.zero_result))
  self.save_report()
 def record_height(self, timestamp_ns, height_m):
  if self.imu_origin_ns is None or not math.isfinite(height_m):return
  sample=[round((timestamp_ns-self.imu_origin_ns)*1e-9,6),round(height_m,6)]
  if sample[0]<0 or (self.height_latest and sample[0]<=self.height_latest[0]):return
  previous=self.height_latest
  self.height_latest=sample
  jump=previous and sample[0]-previous[0]<=.051 and abs(sample[1]-previous[1])>=.35
  if jump and self.height_history[-1][0]<previous[0]:
   self.height_history.append(previous)
  if jump or not self.height_history or sample[0]-self.height_history[-1][0]>=.199999:
   self.height_history.append(sample)
 def save_height_history(self):
  if not self.a.report or self.height_latest is None or self.height_latest==self.height_written:return
  points=self.height_history if self.height_latest==self.height_history[-1] else [*self.height_history,self.height_latest]
  target=Path(self.a.report).with_name('vio_height.json')
  temporary=target.with_suffix('.json.tmp')
  try:
   temporary.write_text(json.dumps(points,separators=(',',':')),encoding='utf-8')
   temporary.replace(target)
  except OSError:
   # Retry at the next timer tick if Windows is reading the snapshot.
   return
  self.height_written=self.height_latest
 def save_report(self):
  d={'counts':self.counts,'camera_count':2,'baseline_m':.2,'ended':self.ended,'error':self.error,'session':self.meta.get('session') if self.meta else None,'first_estimate_before_stream_end':self.first_estimate_wall is not None and (not hasattr(self,'end_wall') or self.first_estimate_wall<self.end_wall),'display_alignment':'manual XYZ zero from same-timestamp GT' if self.zero_result else 'first estimate pose matched to contemporaneous GT pose; fixed scale; no future GT','display_zero':self.zero_result,'transport':'WebSocket relay' if self.a.relay_url else 'local length-prefixed TCP'}
  with self.report_lock:
   d.update(counts=dict(self.counts),ended=self.ended,error=self.error,estimator_initialized=self.estimator_initialized,report_wall_unix=time.time())
   target=Path(self.a.report);temporary=target.with_name(target.name+'.tmp');temporary.write_text(json.dumps(d,indent=2),encoding='utf-8');temporary.replace(target)
 def packet(self,p):
  if p['type']=='start':
   if self.meta:raise ValueError('Receiver/estimator must restart for a new session')
   cfg=p.get('config',{});c=cfg.get('camera',{});im=cfg.get('imu',{})
   if c.get('resolution_wh')!=[752,480] or not c.get('stereo') or c.get('baseline_m')!=.2 or c.get('rate_hz')!=20 or im.get('rate_hz')!=200 or c.get('focal_length_mm')!=4.0 or c.get('horizontal_aperture_mm')!=6.4 or c.get('body_offset_m')!=[0.,0.,-.12]:raise ValueError('Sensor calibration profile mismatch')
   expected={'gyroscope_noise_density':.00016968,'accelerometer_noise_density':.002,'gyroscope_random_walk':.000019393,'accelerometer_random_walk':.003}
   if not im.get('noise_enabled') or any(abs(im.get(k,-1)-v)>1e-12 for k,v in expected.items()):raise ValueError('IMU noise calibration mismatch')
   self.meta=p;self.started_wall=time.monotonic()
   self.vertical_nav.gravity=float(im.get('gravity_m_s2',9.81))
   if self.a.report:
    Path(self.a.report).with_name('height_sensor_profile.json').write_text(json.dumps(HEIGHT_SENSOR_SETTINGS,indent=2),encoding='utf-8')
   self.get_logger().info('STREAM_START '+p['session']);return
  if not self.meta or p['session']!=self.meta['session']:raise ValueError('Session mismatch')
  if p['type']=='end':
   self.ended=True;self.end_wall=time.monotonic();self.gtpub.publish(self.gtpath);self.estpub.publish(self.estpath);self.save_report();self.save_vertical_height();self.get_logger().info('STREAM_END '+json.dumps(self.counts));return
  if p['seq']!=self.last_seq+1:raise ValueError('Missing or duplicate frame packet')
  self.last_seq=p['seq'];ns=int(p['timestamp_ns'])
  for v in p['imu']:
   t=int(v[0])
   if self.imu_origin_ns is None:self.imu_origin_ns=t
   if self.last_imu>=0 and t-self.last_imu!=5000000:raise ValueError('Non-contiguous IMU, restart estimator')
   self.last_imu=t;m=Imu();m.header.stamp=stamp(t);m.header.frame_id='sim_body';m.orientation_covariance[0]=-1.;m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z=map(float,v[1:4]);m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z=map(float,v[4:7]);self.imu.publish(m);c=Clock();c.clock=stamp(t);self.clock.publish(c);self.counts['imu']+=1
  self.gt[ns]=p['gt'];g=pose(ns,p['gt'][:3],p['gt'][3:]);self.gtpath.poses.append(g);self.gtpath.header.stamp=stamp(ns)
  if p['seq']%4==0:self.gtpub.publish(self.gtpath)
  tf=TransformStamped();tf.header=g.header;tf.child_frame_id='sim_body';tf.transform.translation.x=g.pose.position.x;tf.transform.translation.y=g.pose.position.y;tf.transform.translation.z=g.pose.position.z;tf.transform.rotation=g.pose.orientation;self.tf.sendTransform(tf)
  if len(p.get('pngs',[]))!=2:raise ValueError('Expected a synchronized stereo pair')
  stereo_images=[] if self.last_seq%4==0 else None
  for i,encoded in enumerate(p['pngs']):
   data=PILImage.open(io.BytesIO(base64.b64decode(encoded))).convert('L');m=Image();m.header.stamp=stamp(ns);m.header.frame_id='camera_optical' if i==0 else 'camera_right_optical';m.width,m.height=data.size
   if (m.width,m.height)!=(752,480):raise ValueError('Stereo resolution mismatch')
   if stereo_images is not None:stereo_images.append(np.asarray(data))
   m.step=m.width;m.encoding='mono8';m.data=array.array('B',data.tobytes());(self.im if i==0 else self.imright).publish(m);self.counts['left_images' if i==0 else 'right_images']+=1
  if self.imu_origin_ns is not None:
   elapsed=(ns-self.imu_origin_ns)*1e-9
   self.vertical_nav.frame(self.last_seq,elapsed,self.imu_origin_ns,p['imu'],p['gt'][:3],stereo_images)
   if stereo_images is not None and self.a.report and self.vertical_nav.history:
    try:
     with Path(self.a.report).with_name('height_observations.jsonl').open('a',encoding='utf-8') as log:
      log.write(json.dumps(dict(simulation_s=round(elapsed,6),fused_z_m=self.vertical_nav.history[-1][1],**self.vertical_nav.summary))+'\n')
    except OSError as exc:self.get_logger().warning('Height observation log write failed: '+str(exc))
   if time.monotonic()-self.last_vertical_save>=.75:self.save_vertical_height()
  self.counts['frames']+=1

 def save_vertical_height(self):
  if not self.a.report or not self.vertical_nav.history:return
  try:
   self.vertical_nav.save(Path(self.a.report).parent)
   self.last_vertical_save=time.monotonic()
  except OSError as exc:self.get_logger().warning('Height snapshot write failed: '+str(exc))

 async def accept_connection(self,reader,writer):
  if self.active:writer.close();return
  self.active=True
  try:
   while True:
    h=await reader.readexactly(4);n=struct.unpack('!I',h)[0]
    if n>8*1024*1024:raise ValueError('Oversize packet')
    self.packet(json.loads(await reader.readexactly(n)))
    if self.ended:break
  except Exception as e:
   self.error=repr(e);self.get_logger().error(self.error)
  finally:
   self.save_report();writer.close()
 async def remote(self):
  import websockets
  url=self.a.relay_url
  if not url.startswith('wss://') and not url.startswith(('ws://127.0.0.1:','ws://localhost:')):raise ValueError('Remote relay requires wss://')
  try:
   async with websockets.connect(url,max_size=8*1024*1024,ssl=ssl.create_default_context(cafile=self.a.ca_file) if url.startswith('wss://') else None) as ws:
    await ws.send(json.dumps({'role':'subscriber','token':Path(self.a.token_file).read_text().strip(),'stream':self.a.stream}))
    if json.loads(await ws.recv())['type']!='ready':raise ValueError('Relay not ready')
    self.get_logger().info('REMOTE_RECEIVER_READY')
    async for raw in ws:self.packet(json.loads(raw))
    if not self.ended:raise RuntimeError('Connection closed before session end; restart estimator before reconnecting')
  except Exception as e:
   self.error=repr(e);self.get_logger().error(self.error);self.save_report()
 async def server(self):
  server=await asyncio.start_server(self.accept_connection,self.a.host,self.a.port)
  self.get_logger().info(f'RECEIVER_READY {self.a.host}:{self.a.port}')
  async with server:await server.serve_forever()
def main():
 p=argparse.ArgumentParser();p.add_argument('--host',default='127.0.0.1');p.add_argument('--port',type=int,default=18765);p.add_argument('--scene',required=True);p.add_argument('--report',required=True);p.add_argument('--relay-url');p.add_argument('--ca-file');p.add_argument('--token-file');p.add_argument('--stream',default='demo');a=p.parse_args();rclpy.init();n=Bridge(a)
 try:rclpy.spin(n)
 except (KeyboardInterrupt,ExternalShutdownException):pass
 finally:
  n.destroy_node()
  if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()


