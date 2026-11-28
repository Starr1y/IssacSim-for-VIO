"""Ideal-state autopilot and separate acceleration-lag plant, SI units.

This is a software controller surrogate, not a rotor/attitude flight controller.
The renderer consumes plant state. Commands never directly assign a trajectory.
"""
import math
import time
from pid_settings import PID_BOUNDS, checked_gains, read_gains


def clip(x, limit):
    return max(-limit, min(limit, x))


def norm(v):
    return math.sqrt(sum(x*x for x in v))


def finite_vector(value, count=3):
    if not isinstance(value, (list, tuple)) or len(value) != count:
        raise ValueError('Expected a vector of length '+str(count))
    result = [float(x) for x in value]
    if not all(math.isfinite(x) for x in result):
        raise ValueError('Coordinates must be finite')
    return result


class Plant:
    def __init__(self, cfg):
        self.cfg = cfg
        self.p = list(map(float, cfg['start_position_m']))
        self.v = [0., 0., 0.]
        self.a = [0., 0., 0.]
        self.actuator = [0., 0., 0.]
        self.yaw = self.yaw_rate = 0.
        self.wind = [0., 0., 0.]
        self.wind_enabled = False
        self.wind_bearing_deg = 0.
        self.wind_strength = 1.
        self.wind_time = 0.
        self.constant_wind = None

    def update_wind(self, dt):
        self.wind_time += dt
        if self.constant_wind is not None:
            self.wind = self.constant_wind[:]
            return
        if not self.wind_enabled:
            self.wind = [0.,0.,0.]
            return
        cfg=self.cfg.get('wind',{})
        height=max(0.,self.p[2]-self.cfg['landing']['ground_body_z_m'])
        scale=self.wind_strength*min(1.35,(height/100.)**.45)
        angle=math.radians(self.wind_bearing_deg)
        gust=cfg.get('gust_at_100m_m_s2',.14)
        phase=self.wind_time
        along=cfg.get('steady_at_100m_m_s2',.3)+gust*math.sin(phase*.63)
        across=gust*.6*math.sin(phase*.91+.5)
        self.wind=[scale*(along*math.cos(angle)-across*math.sin(angle)),
                   scale*(along*math.sin(angle)+across*math.cos(angle)),
                   scale*gust*.25*math.sin(phase*1.21)]

    def step(self, acceleration, yaw_rate, dt):
        self.update_wind(dt)
        old_v = self.v[:]
        ground = self.cfg['landing']['ground_body_z_m']
        settings = self.cfg.get('autopilot', {})
        lag = settings.get('actuator_lag_s', .12)
        drag = settings.get('linear_drag_per_s', .15)
        for i in range(3):
            self.actuator[i] += (acceleration[i]-self.actuator[i])*min(1., dt/lag)
            self.v[i] += (self.actuator[i]+self.wind[i]-drag*self.v[i])*dt
            self.p[i] += (old_v[i]+self.v[i])*.5*dt
            lo, hi = self.cfg['position_bounds_m'][i]
            if self.p[i] < lo or self.p[i] > hi:
                self.p[i] = max(lo, min(hi, self.p[i]))
                if (self.p[i] <= lo and self.v[i] < 0) or (self.p[i] >= hi and self.v[i] > 0):
                    self.v[i] = 0.
        if self.p[2] <= ground:
            self.p[2] = ground
            self.v[2] = max(0., self.v[2])
        self.a = [(self.v[i]-old_v[i])/dt for i in range(3)]
        limit = self.cfg['yaw_acceleration_deg_s2']*dt
        self.yaw_rate += clip(yaw_rate-self.yaw_rate, limit)
        self.yaw += self.yaw_rate*dt
        return self.a[:]


class Autopilot:
    HOVER_MODES = ('HOVER', 'HOLD')

    def __init__(self, cfg):
        self.cfg = cfg
        self.plant = Plant(cfg)
        self.mode = 'LANDED'
        self.note = ''
        self.target = self.p[:]
        self.target_yaw = 0.
        self.integral = [0., 0., 0.]
        self.commanded_accel = [0., 0., 0.]
        self.filtered_accel = [0., 0., 0.]
        self.elapsed = self.stable = self.phase_time = 0.
        self.demo_complete = False
        self.mission = False
        self.velocity = [0., 0., 0.]
        self.velocity_yaw = 0.
        self.velocity_until = 0.
        self.was_manual = False
        self.last_error = [0., 0., 0.]
        self.events = []
        self.route=[];self.route_index=-1;self.route_active=False;self.route_return=True;self.route_dwell=1.
        self.wind_events=[]
        self.default_pid=read_gains(cfg)
        self.pid=self.default_pid.copy()
        self.pid_events=[]
        self.phase_limit=120.
        self.hover_epoch = 0
        self.visual_hover = None

    def observe_visual_hover(self, measurement):
        if measurement is not None and self.mode in self.HOVER_MODES:
            self.visual_hover = dict(measurement, time_s=self.elapsed)

    def hover_measurement(self):
        if self.mode in self.HOVER_MODES and self.visual_hover is not None:
            if self.elapsed - self.visual_hover['time_s'] <= .35:
                return self.visual_hover
        return None

    @property
    def p(self): return self.plant.p
    @property
    def v(self): return self.plant.v
    @property
    def yaw(self): return self.plant.yaw
    @property
    def yaw_rate(self): return self.plant.yaw_rate
    @property
    def automatic(self): return self.mode in ('TAKEOFF','RETURN_CLIMB','ALIGN','DESCEND','GOTO') or self.mission or self.route_active

    def speed_limits(self):
        cfg=self.cfg.get('autopilot',{})
        near,far=cfg.get('speed_transition_m',[3.,20.])
        height=self.p[2]-self.cfg['landing']['ground_body_z_m']
        blend=max(0.,min(1.,(height-near)/(far-near)))
        slew=lambda low,high:low+blend*(high-low)
        horizontal=self.cfg['horizontal_speed_m_s']
        vertical=self.cfg['vertical_speed_m_s']
        return (slew(horizontal,cfg.get('cruise_horizontal_m_s',horizontal)),
                slew(vertical,cfg.get('cruise_vertical_m_s',vertical)),
                slew(.35,cfg.get('cruise_descent_m_s',.35)))

    def transition(self, mode, note=''):
        if mode != self.mode or mode == 'HOLD':
            self.hover_epoch += 1
            self.visual_hover = None
        if self.mode != mode:
            self.events.append({'simulation_s': self.elapsed, 'from': self.mode, 'to': mode, 'note': note})
        self.mode = mode
        self.note = note
        self.stable = self.phase_time = 0.
        if mode in ('TAKEOFF','RETURN_CLIMB','ALIGN','DESCEND','GOTO'):
            delta=[self.target[i]-self.p[i] for i in range(3)]
            self.phase_limit=max(120.,30.+2.*max(norm(delta[:2])/self.cfg['horizontal_speed_m_s'],abs(delta[2])/self.cfg['vertical_speed_m_s']))

    def inside(self, target):
        for x, (lo, hi) in zip(target, self.cfg['position_bounds_m']):
            if not lo <= x <= hi: raise ValueError('Target is outside the flight bounds')

    def cancel(self):
        self.mission = False
        self.route_active=False
        self.velocity_until = 0.
        self.target = self.p[:]
        self.target_yaw = self.yaw
        self.integral = [0., 0., 0.]
        self.transition('HOLD' if self.p[2] > self.cfg['landing']['ground_body_z_m']+.03 else 'LANDED', 'Brake and hold')

    def request(self, action, **data):
        landing = self.cfg['landing']
        ground = landing['ground_body_z_m']
        if action in ('pid_apply','pid_reset'):
            if self.mode!='LANDED' or norm(self.v)>.08 or abs(self.p[2]-ground)>.02:
                raise ValueError('请在着陆静止后应用 PID 参数')
            self.pid=self.default_pid.copy() if action=='pid_reset' else checked_gains(data['gains'])
            self.integral=[0.,0.,0.]
            self.filtered_accel=[0.,0.,0.]
            self.pid_events.append(dict(simulation_s=round(self.elapsed,6),action=action,gains=self.pid.copy()))
            return True
        if action not in ('velocity','wind'): self.was_manual=False
        if action == 'route':
            raw=data.get('waypoints_m')
            if not isinstance(raw,list) or not 1<=len(raw)<=64: raise ValueError('Route needs 1..64 waypoints')
            points=[finite_vector(p) for p in raw]
            for p in points:
                self.inside(p)
                if p[2]<ground+.5: raise ValueError('Waypoint Z must be at least 1.15 m; use automatic landing for touchdown')
            dwell=float(data.get('dwell_s',1.))
            if not math.isfinite(dwell) or not 0.<=dwell<=30.: raise ValueError('Waypoint dwell must be 0..30 s')
            finish=data.get('return_land',True)
            if not isinstance(finish,bool): raise ValueError('return_land must be true or false')
            if self.p[2]<=ground+.08:
                self.request('takeoff',height_m=points[0][2])
                index=-1
            else:
                self.mission=False;self.velocity_until=0.
                self.target=points[0][:];self.transition('GOTO','Route waypoint 1')
                index=0
            self.route=points;self.route_index=index;self.route_active=True;self.route_dwell=dwell;self.route_return=finish;self.demo_complete=False
            return True
        if action in ('takeoff','demo','mission'):
            if self.p[2] > ground+.08 or norm(self.v) > .15:
                raise ValueError('Takeoff requires a stationary drone on the ground')
            height = float(data.get('height_m', landing['cruise_height_m']))
            if not math.isfinite(height) or not ground+.5 <= height <= self.cfg['position_bounds_m'][2][1]:
                raise ValueError('Takeoff body height must be within the flight bounds and 0.5 m above ground')
            self.target = [self.p[0], self.p[1], height]
            self.route_active=False
            self.target_yaw = self.yaw
            self.mission = action in ('demo','mission')
            self.demo_complete = False
            self.integral = [0., 0., 0.]
            self.transition('TAKEOFF', 'Wait for initialization, then climb and settle')
        elif action in ('land','return_land'):
            self.mission = False
            self.route_active=False
            self.velocity_until = 0.
            home = landing['pad_center_xy_m']
            if norm([self.p[i]-home[i] for i in range(2)]) < .15 and self.p[2] <= ground+.03:
                self.transition('LANDED'); return True
            height = max(self.p[2], ground+.5)
            if norm([self.p[i]-home[i] for i in range(2)]) > 6:
                height = min(max(height, landing.get('return_clearance_height_m',16.)),self.cfg['position_bounds_m'][2][1])
                if height-self.p[2]>.15:
                    self.target=[*self.p[:2],height]
                    self.transition('RETURN_CLIMB','Return climb')
                    return True
            self.target = [*home, min(height, self.cfg['position_bounds_m'][2][1])]
            self.transition('ALIGN', 'Climb/return above known pad, then descend')
        elif action == 'goto':
            target = finite_vector(data['position_m']); self.inside(target)
            if self.p[2] <= ground+.08: raise ValueError('Take off before sending a waypoint')
            if target[2] < ground+.5: raise ValueError('Use Land for touchdown')
            self.mission = False; self.velocity_until = 0.
            self.route_active=False
            self.target = target
            self.transition('GOTO')
        elif action == 'velocity':
            velocity = finite_vector(data['velocity_m_s'])
            yaw_rate = float(data.get('yaw_rate_deg_s',0.))
            if not math.isfinite(yaw_rate): raise ValueError('Yaw rate must be finite')
            if norm(velocity[:2]) > self.cfg['horizontal_speed_m_s']+1e-8 or abs(velocity[2]) > self.cfg['vertical_speed_m_s']+1e-8:
                raise ValueError('Velocity exceeds configured limits')
            if abs(yaw_rate) > self.cfg['yaw_speed_deg_s']: raise ValueError('Yaw rate exceeds limit')
            if self.p[2] <= ground+.08: raise ValueError('Take off before velocity control')
            self.mission = False
            self.route_active=False
            self.velocity = velocity; self.velocity_yaw = yaw_rate
            self.velocity_until = time.monotonic()+.8
            if self.mode != 'VELOCITY': self.transition('VELOCITY')
        elif action in ('hold','brake'): self.cancel()
        elif action == 'wind':
            if 'acceleration_m_s2' in data:
                wind=finite_vector(data['acceleration_m_s2'])
                if norm(wind)>1.5:raise ValueError('Wind disturbance limited to 1.5 m/s2')
                self.plant.constant_wind=wind
                self.plant.wind=wind[:]
                self.plant.wind_enabled=bool(norm(wind))
            else:
                enabled=data.get('enabled')
                strength=float(data.get('strength',self.plant.wind_strength))
                bearing=float(data.get('bearing_deg',self.plant.wind_bearing_deg))
                maximum=self.cfg.get('wind',{}).get('max_strength',4.)
                if not isinstance(enabled,bool) or not 0.<=strength<=maximum or not math.isfinite(bearing):
                    raise ValueError(f'风扰需要开关、0–{maximum:g} 倍强度和有效方向')
                self.plant.constant_wind=None
                self.plant.wind_enabled=enabled
                self.plant.wind_strength=strength
                self.plant.wind_bearing_deg=bearing%360.
                self.plant.update_wind(0.)
            self.wind_events.append(dict(simulation_s=round(self.elapsed,6),**self.wind_settings()))
        else: raise ValueError('Unknown flight action: '+action)
        return True

    def step(self, keys, dt, enabled=True):
        self.elapsed += dt
        keys = set(keys)
        if 'X' in keys: self.cancel(); keys.clear()
        if self.mode == 'VELOCITY' and time.monotonic() >= self.velocity_until: self.cancel()
        moving = bool(keys.intersection({'W','A','S','D','I','K','Q','E'})) and enabled
        manual = moving or (self.mode == 'VELOCITY' and time.monotonic() < self.velocity_until and enabled)
        if self.was_manual and not manual: self.cancel()
        self.was_manual = manual
        yaw_rate = 0.
        horizontal_limit, vertical_limit, descent_limit=self.speed_limits()
        if moving:
            if self.automatic: self.cancel()
            self.mission = False
            self.transition('MANUAL') if self.mode != 'MANUAL' else None
            angle = math.radians(self.yaw)
            f = float('W' in keys)-float('S' in keys)
            r = float('D' in keys)-float('A' in keys)
            scale = max(1., math.hypot(f,r)); f/=scale; r/=scale
            speed = self.cfg['horizontal_speed_m_s']
            desired = [speed*(r*math.cos(angle)-f*math.sin(angle)),speed*(r*math.sin(angle)+f*math.cos(angle)),self.cfg['vertical_speed_m_s']*(float('I' in keys)-float('K' in keys))]
            yaw_rate = self.cfg['yaw_speed_deg_s']*(float('Q' in keys)-float('E' in keys))
            self.target = self.p[:]; self.target_yaw = self.yaw
        elif manual:
            desired = self.velocity[:]; yaw_rate = self.velocity_yaw
            self.target = self.p[:]; self.target_yaw = self.yaw
        else:
            delta = [self.target[i]-self.p[i] for i in range(3)]
            kp = self.pid['position_kp']
            desired = [kp*x for x in delta]
            observation = self.hover_measurement()
            if observation:
                dx, dy = observation['offset_body_m']
                angle = math.radians(self.yaw)
                east = dx * math.cos(angle) - dy * math.sin(angle)
                north = dx * math.sin(angle) + dy * math.cos(angle)
                scale = kp / max(1., kp * math.hypot(east, north))
                desired[:2] = [-scale * east, -scale * north]
            h = norm(desired[:2]); limit = horizontal_limit
            if h > limit: desired[:2] = [x*limit/h for x in desired[:2]]
            if self.mode == 'DESCEND':
                height=max(0.,self.p[2]-self.cfg['landing']['ground_body_z_m'])
                if height<=.3:
                    vertical_limit=.15
                elif height<=4.4:
                    vertical_limit=.30+.50*(height/4.4)**2
                else:
                    vertical_limit=descent_limit
            desired[2] = clip(desired[2], vertical_limit)
            yaw_rate = clip(2.*((self.target_yaw-self.yaw+180)%360-180), self.cfg['yaw_speed_deg_s'])
        if not enabled: desired=[0.,0.,0.]; yaw_rate=0.
        ground = self.cfg['landing']['ground_body_z_m']
        if self.p[2] <= ground+.02 and (self.mode == 'LANDED' or not enabled):
            desired=[0.,0.,0.]
        if self.p[2] < ground+.08: desired[:2] = [0.,0.]
        error = [desired[i]-self.v[i] for i in range(3)]
        gains=self.cfg.get('autopilot',{}); limit=self.cfg['acceleration_limit_m_s2']
        command=[]
        for i in range(3):
            self.filtered_accel[i] += min(1.,dt/.08)*(self.plant.a[i]-self.filtered_accel[i])
            integral_limit=2.5 if self.plant.wind_enabled or horizontal_limit>self.cfg['horizontal_speed_m_s'] else .7
            self.integral[i] = clip(self.integral[i]+error[i]*dt,integral_limit) if enabled else 0.
            command.append(self.pid['velocity_kp']*error[i]+self.pid['velocity_ki']*self.integral[i]-self.pid['velocity_kd']*self.filtered_accel[i])
        size=norm(command)
        if size>limit: command=[x*limit/size for x in command]
        jerk=gains.get('jerk_limit_m_s3',6.)
        self.commanded_accel=[self.commanded_accel[i]+clip(command[i]-self.commanded_accel[i],jerk*dt) for i in range(3)]
        acc=self.plant.step(self.commanded_accel,yaw_rate,dt)
        if enabled and not manual:
            self.phase_time+=dt
            delta=[self.target[i]-self.p[i] for i in range(3)]
            tolerance=.25 if self.plant.wind_enabled and self.mode in ('TAKEOFF','GOTO','RETURN_CLIMB','ALIGN') else .08
            settled=norm(delta)<tolerance and norm(self.v)<.08
            if self.mode != 'DESCEND': self.stable=self.stable+dt if settled else 0.
            if self.mode in ('TAKEOFF','GOTO') and self.stable>=.8:
                self.transition('HOVER')
            elif self.mode=='RETURN_CLIMB' and self.stable>=.8:
                self.target=[*self.cfg['landing']['pad_center_xy_m'],self.target[2]]
                self.transition('ALIGN')
            elif self.mode=='HOVER' and self.route_active and self.phase_time>=self.route_dwell:
                self.route_index+=1
                if self.route_index<len(self.route):
                    self.target=self.route[self.route_index][:]
                    self.transition('GOTO','Route waypoint '+str(self.route_index+1))
                else:
                    self.route_active=False
                    if self.route_return:self.request('land')
                    else:self.demo_complete=True;self.note='Route complete; holding final waypoint'
            elif self.mode=='HOVER' and self.mission and self.phase_time>=self.cfg.get('autopilot',{}).get('hover_s',3.):
                self.request('land')
            elif self.mode=='ALIGN' and self.stable>=1.:
                self.target=[*self.cfg['landing']['pad_center_xy_m'],ground-.04]
                self.transition('DESCEND')
            elif self.mode=='DESCEND':
                horizontal=norm([self.p[i]-self.target[i] for i in range(2)])
                if horizontal>.35:
                    self.target=[*self.cfg['landing']['pad_center_xy_m'],max(self.p[2],ground+1.)]
                    self.transition('ALIGN','Landing alignment lost; realign')
                elif self.p[2]<=ground+.005 and norm(self.v)<.05:
                    self.stable+=dt
                    if self.stable>=.8:
                        self.target=[*self.cfg['landing']['pad_center_xy_m'],ground]
                        self.integral=[0.,0.,0.];self.commanded_accel=[0.,0.,0.]
                        self.demo_complete=True;self.transition('LANDED','Automatic landing complete')
                else: self.stable=0.
            if self.mode in ('TAKEOFF','RETURN_CLIMB','GOTO','ALIGN','DESCEND') and self.phase_time>self.phase_limit:
                self.cancel();self.note='Phase timed out; holding position'
        q=[math.cos(math.radians(self.yaw)/2),0.,0.,math.sin(math.radians(self.yaw)/2)]
        return self.p[:],q,acc

    def wind_settings(self):
        return dict(enabled=self.plant.wind_enabled,strength=self.plant.wind_strength,bearing_deg=self.plant.wind_bearing_deg,
                    constant_acceleration_m_s2=self.plant.constant_wind,max_strength=self.cfg.get('wind',{}).get('max_strength',4.))

    def telemetry(self):
        horizontal,vertical,descent=self.speed_limits()
        visual = self.hover_measurement()
        return dict(mode=self.mode,note=self.note,position_m=self.p[:],velocity_m_s=self.v[:],yaw_deg=self.yaw,
                    target_m=self.target[:],wind_m_s2=self.plant.wind[:],wind=self.wind_settings(),
                    pid=dict(gains=self.pid,defaults=self.default_pid,bounds=PID_BOUNDS,editable=self.mode=='LANDED' and norm(self.v)<=.08 and abs(self.p[2]-self.cfg['landing']['ground_body_z_m'])<=.02),
                    flight_limits=dict(bounds_m=self.cfg['position_bounds_m'],min_waypoint_z_m=self.cfg['landing']['ground_body_z_m']+.5,
                                       horizontal_m_s=horizontal,climb_m_s=vertical,descent_m_s=descent),
                    automatic=self.automatic,mission_complete=self.demo_complete,
                    route=dict(active=self.route_active,index=self.route_index,total=len(self.route),waypoints_m=self.route,return_land=self.route_return),
                    visual_hover=dict(active=visual is not None, measurement=visual),
                    feedback_source='stereo_hover_xy' if visual else 'simulator_state',
                    plant_model='PID + acceleration lag and drag (not rotor physics)')
