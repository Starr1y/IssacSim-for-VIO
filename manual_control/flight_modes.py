"""Kinematic demonstration sequencer. Uses simulator state, not VIO feedback."""
import math

class FlightModes:
 def __init__(self,control):
  self.control=control;self.cfg=control.cfg['landing'];self.parts=[];self.elapsed=0.;self.mode='LANDED';self.note='';self.demo_complete=False
 @property
 def automatic(self):return bool(self.parts)
 def _part(self,label,target,duration):
  start=self.parts[-1]['end'][:] if self.parts else self.control.p[:]
  self.parts.append(dict(label=label,start=start,end=list(target),duration=float(duration)))
 def request(self,action):
  c=self.control;l=self.cfg;home=[*l['pad_center_xy_m'],l['ground_body_z_m']];cruise=l['cruise_height_m']
  if self.automatic:self.note='Finish current automatic maneuver, or press X to brake.';return False
  if math.sqrt(sum(x*x for x in c.v))>.08:self.note='Press X, wait for braking, then retry.';return False
  if action=='land' and math.dist(c.p,home)<.12:self.note='Already landed on the pad.';return False
  self.demo_complete=False;self.note='';self.elapsed=0.
  if action in ['demo','takeoff']:
   if math.dist(c.p,home)>.12:self.note='Takeoff/demo starts on the center of the landing pad. Use Return + land first.';return False
   self._part('TAKEOFF',[home[0],home[1],cruise],l['takeoff_duration_s'])
   self._part('HOVER',[home[0],home[1],cruise],2.)
   if action=='demo':
    leg=l['demo_leg_duration_s']
    for target in [[3,0,cruise],[3,3,cruise],[0,3,cruise],[0,0,cruise]]:self._part('DEMO FLIGHT / RETURN',target,leg)
    self._part('HOVER OVER PAD',[0,0,cruise],2.)
    self._part('LANDING',home,l['landing_duration_s'])
    self._part('LANDED',home,l['final_hold_s'])
   self.action=action
  elif action=='land':
   altitude=max(c.p[2],cruise)
   if math.dist(c.p[:2],home[:2])>6:altitude=max(altitude,l.get('return_clearance_height_m',16.))
   if abs(altitude-c.p[2])>.01:self._part('CLIMB FOR RETURN',[c.p[0],c.p[1],altitude],max(4.,abs(altitude-c.p[2])*2.5))
   target=[home[0],home[1],altitude]
   if math.dist(c.p[:2],home[:2])>.01:self._part('RETURN TO PAD',target,max(5.,math.dist(c.p[:2],home[:2])*1.875/c.cfg['horizontal_speed_m_s']))
   self._part('LANDING',home,max(l['landing_duration_s'],(altitude-home[2])*2.5))
   self._part('LANDED',home,l['final_hold_s']);self.action=action
  else:raise ValueError(action)
  self.mode=self.parts[0]['label'];return True
 def cancel(self):
  self.parts=[];self.mode='MANUAL BRAKING';self.demo_complete=False
 def step(self,keys,dt,enabled=True):
  c=self.control
  if 'X' in keys and self.automatic:self.cancel()
  if not self.automatic or not enabled:
   old=c.v[:];c.step(keys if enabled else set(),dt);a=[(c.v[i]-old[i])/dt for i in range(3)]
   self.mode='LANDED' if c.p[2]<=self.cfg['ground_body_z_m']+.015 else 'MANUAL'
  else:
   part=self.parts[0];self.elapsed=min(part['duration'],self.elapsed+dt);u=self.elapsed/part['duration'];T=part['duration']
   h=10*u**3-15*u**4+6*u**5;dh=(30*u*u-60*u**3+30*u**4)/T;ddh=(60*u-180*u*u+120*u**3)/(T*T)
   delta=[part['end'][i]-part['start'][i] for i in range(3)]
   c.p=[part['start'][i]+h*delta[i] for i in range(3)];c.v=[dh*d for d in delta];a=[ddh*d for d in delta];c.yaw_rate=0.;self.mode=part['label']
   if self.elapsed>=T-1e-9:
    c.p=part['end'][:];c.v=[0.,0.,0.];self.parts.pop(0);self.elapsed=0.
    if not self.parts:self.demo_complete=self.action=='demo';self.mode='LANDED' if c.p[2]<=self.cfg['ground_body_z_m']+.015 else 'HOVER'
  q=[math.cos(math.radians(c.yaw)/2),0.,0.,math.sin(math.radians(c.yaw)/2)]
  return c.p[:],q,a
