"""Kinematic flight commands. World Z up; forward is body +Y."""
import math
class Controller:
 def __init__(self,cfg):
  self.cfg=cfg;self.p=list(cfg['start_position_m']);self.v=[0.,0.,0.];self.yaw=0.;self.yaw_rate=0.
 def step(self,keys,dt):
  c=self.cfg;f=float('W' in keys)-float('S' in keys);r=float('D' in keys)-float('A' in keys);z=float('I' in keys)-float('K' in keys)
  n=max(1.,math.hypot(f,r));f/=n;r/=n;a=math.radians(self.yaw)
  if self.p[2]<c.get('landing',{}).get('ground_body_z_m',-100)+.08:f=r=0.
  target=[c['horizontal_speed_m_s']*(r*math.cos(a)-f*math.sin(a)),c['horizontal_speed_m_s']*(r*math.sin(a)+f*math.cos(a)),z*c['vertical_speed_m_s']]
  if 'X' in keys:target=[0.,0.,0.]
  dv=[(target[i]-self.v[i])*dt/c['velocity_response_s'] for i in range(3)];n=math.sqrt(sum(x*x for x in dv));limit=c['acceleration_limit_m_s2']*dt
  if n>limit:dv=[x*limit/n for x in dv]
  for i in range(3):
   self.v[i]+=dv[i];self.p[i]+=self.v[i]*dt
   lo,hi=c['position_bounds_m'][i]
   if self.p[i]<lo or self.p[i]>hi:self.p[i]=max(lo,min(hi,self.p[i]));self.v[i]=0.
  target_yaw=(float('Q' in keys)-float('E' in keys))*c['yaw_speed_deg_s'];delta=target_yaw-self.yaw_rate;lim=c['yaw_acceleration_deg_s2']*dt
  self.yaw_rate+=max(-lim,min(lim,delta));self.yaw+=self.yaw_rate*dt
  return self.p[:],[math.cos(math.radians(self.yaw)/2),0.,0.,math.sin(math.radians(self.yaw)/2)]
