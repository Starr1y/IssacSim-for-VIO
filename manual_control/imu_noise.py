"""Seeded IMU white noise and bias random walk; nominal calibration stays fixed."""
import math
import random


class ImuNoise:
    def __init__(self, cfg):
        self.cfg=cfg
        self.enabled=bool(cfg.get('noise_enabled',True))
        self.scale=1.
        self.rng=random.Random(cfg.get('seed',42))
        self.bg=[0.,0.,0.];self.ba=[0.,0.,0.]
        self.events=[dict(simulation_s=0.,enabled=self.enabled,scale=self.scale)]

    def configure(self, enabled, scale=1., simulation_s=0.):
        if not isinstance(enabled,bool): raise ValueError('Noise enabled must be true or false')
        scale=float(scale)
        if not math.isfinite(scale) or not 0.<=scale<=10.: raise ValueError('Noise scale must be within 0..10')
        if enabled!=self.enabled or scale!=self.scale:
            self.bg=[0.,0.,0.];self.ba=[0.,0.,0.]
            self.enabled=enabled;self.scale=scale
            event=dict(simulation_s=simulation_s,enabled=enabled,scale=scale,bias_reset=True)
            if self.events[-1]['simulation_s']==simulation_s:self.events[-1]=event
            else:self.events.append(event)

    def apply(self, gyro, accel, dt):
        if not self.enabled or self.scale==0.: return list(gyro),list(accel),[0.,0.,0.],[0.,0.,0.]
        c=self.cfg;s=self.scale;root=math.sqrt(dt)
        for i in range(3):
            self.bg[i]+=self.rng.gauss(0.,1.)*c['gyroscope_random_walk']*root*s
            self.ba[i]+=self.rng.gauss(0.,1.)*c['accelerometer_random_walk']*root*s
        g=[gyro[i]+self.bg[i]+self.rng.gauss(0.,1.)*c['gyroscope_noise_density']/root*s for i in range(3)]
        a=[accel[i]+self.ba[i]+self.rng.gauss(0.,1.)*c['accelerometer_noise_density']/root*s for i in range(3)]
        return g,a,self.bg[:],self.ba[:]

    def telemetry(self):
        return dict(enabled=self.enabled,scale=self.scale,gyro_white_std_rad_s=self.cfg['gyroscope_noise_density']/math.sqrt(.005)*self.scale if self.enabled else 0.,accel_white_std_m_s2=self.cfg['accelerometer_noise_density']/math.sqrt(.005)*self.scale if self.enabled else 0.,estimator_noise_model='nominal fixed; not auto-tuned with UI changes')
