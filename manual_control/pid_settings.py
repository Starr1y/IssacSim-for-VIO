"""Gain limits for the simulated position and velocity controller."""
import math

DEFAULT_PID=dict(position_kp=.8,velocity_kp=2.5,velocity_ki=.4,velocity_kd=.1)
PID_BOUNDS=dict(position_kp=(.2,1.8),velocity_kp=(.6,5.),velocity_ki=(0.,1.5),velocity_kd=(0.,.45))


def checked_gains(data):
    if not isinstance(data,dict) or set(data)!=set(PID_BOUNDS):
        raise ValueError('请提供完整的四项 PID 参数')
    result={}
    for name,(lo,hi) in PID_BOUNDS.items():
        value=data[name]
        if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or not lo<=value<=hi:
            raise ValueError(f'{name} 超出范围 {lo:g}–{hi:g}')
        result[name]=float(value)
    return result


def read_gains(config):
    gains=config.get('autopilot',{})
    return checked_gains({key:gains.get(key,default) for key,default in DEFAULT_PID.items()})
