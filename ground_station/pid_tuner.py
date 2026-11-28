"""Request candidate gains from a configured API and rank them locally."""
import copy
import json
import math
import os
import sys
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit
from urllib.request import Request

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(PROJECT/'manual_control'))
from autopilot import Autopilot
from pid_settings import PID_BOUNDS, checked_gains


def api_settings():
    # Configuration sits outside the project and is never returned by the server.
    path = Path.home()/'.isaac-station-pid-api.json'
    config = json.loads(path.read_text(encoding='utf-8-sig')) if path.is_file() else {}
    return {key:os.environ.get(env,config.get(key,'')) for key,env in
            [('base_url','PID_API_BASE_URL'),('model','PID_API_MODEL'),('api_key','PID_API_KEY')]}


def checked_api_settings(settings):
    names=('base_url','model','api_key')
    if not isinstance(settings,dict) or any(not isinstance(settings.get(k),str) for k in names):
        raise ValueError('请填写 API 地址、模型 ID 和密钥')
    clean={k:settings[k].strip() for k in names}
    if not all(clean.values()) or any(any(ord(c)<32 or ord(c)==127 for c in value) for value in clean.values()):
        raise ValueError('请填写有效的 API 地址、模型 ID 和密钥')
    base=clean['base_url'].rstrip('/')
    parsed=urlsplit(base)
    if parsed.username or parsed.password or parsed.query or parsed.fragment or not parsed.hostname or (
            parsed.scheme!='https' and not (parsed.scheme=='http' and parsed.hostname in ('localhost','127.0.0.1'))):
        raise ValueError('API 地址请使用 HTTPS，或者使用本机 HTTP 网关')
    clean['base_url']=base
    return clean


def request_candidates(settings, baseline, metrics):
    settings=checked_api_settings(settings)
    base=settings['base_url']
    prompt={
        'task':'Propose 3 bounded PID gain sets for a simulated cascaded drone controller. Return only JSON of the form {"candidates":[{...gain keys...}]}.',
        'controller':'Position P outer loop; velocity PID inner loop; acceleration limits, jerk limits, actuator lag and drag.',
        'bounds':PID_BOUNDS,'current_gains':baseline,'current_simulated_metrics':metrics,
        'goal':'Reduce tracking error and settling time across a step response with wind. Avoid excessive overshoot or failure to land.'
    }
    url=base if base.endswith('/chat/completions') else base+'/chat/completions'
    # Do not follow redirects that could pass the Authorization header to another host.
    from urllib.request import build_opener, HTTPRedirectHandler
    class NoRedirect(HTTPRedirectHandler):
        def redirect_request(self,*args,**kwargs):return None
    request=Request(url,data=json.dumps(dict(model=settings['model'],messages=[
        dict(role='system',content='You propose numeric PID gains for software simulation. Respond with the specified JSON object.'),
        dict(role='user',content=json.dumps(prompt))
    ],temperature=.25)).encode(),headers={'Content-Type':'application/json','Authorization':'Bearer '+settings['api_key']})
    try:
        with build_opener(NoRedirect()).open(request,timeout=35) as response:
            body=json.loads(response.read(256_000))
    except HTTPError as exc:
        raise ValueError(f'模型 API 请求失败（HTTP {exc.code}）') from None
    except (URLError,TimeoutError):
        raise ValueError('模型 API 连接失败或超时') from None
    try:
        content=body['choices'][0]['message']['content'].strip()
        if content.startswith('```'):
            content=content.split('\n',1)[1].rsplit('```',1)[0]
        raw=json.loads(content)['candidates']
        if not isinstance(raw,list):raise ValueError
    except (TypeError,KeyError,IndexError,AttributeError,ValueError):
        raise ValueError('模型未返回预期的候选参数 JSON') from None
    candidates=[]
    for candidate in raw[:8]:
        try:checked=checked_gains(candidate)
        except ValueError:continue
        if checked not in candidates and checked!=baseline:candidates.append(checked)
    if not candidates:raise ValueError('模型未提供范围内的新参数')
    return candidates[:4]


def score(config, gains):
    """Fixed flight course with position steps and a repeatable wind disturbance."""
    pilot=Autopilot(copy.deepcopy(config))
    pilot.request('pid_apply',gains=gains)
    pilot.request('takeoff',height_m=6.)
    total_error=0.
    max_overshoot=0.
    moved=False
    return_sent=False
    dt=.01
    for tick in range(4800):
        pos,_,_=pilot.step([],dt)
        max_overshoot=max(max_overshoot,pos[2]-6.)
        if not return_sent:total_error+=math.dist(pos,pilot.target)*dt
        if pilot.mode=='HOVER' and not moved:
            pilot.request('wind',enabled=True,strength=1.5,bearing_deg=35.)
            pilot.request('goto',position_m=[3.,2.,6.])
            moved=True
        elif pilot.mode=='HOVER' and moved and not return_sent:
            pilot.request('land')
            return_sent=True
        if pilot.demo_complete:break
    success=bool(pilot.demo_complete and pilot.mode=='LANDED' and moved)
    landing_error=math.dist(pilot.p[:2],config['landing']['pad_center_xy_m'])
    value=total_error+.35*pilot.elapsed+12*max_overshoot+15*landing_error
    return dict(completed=success,elapsed_s=round(pilot.elapsed,2),tracking_error_m_s=round(total_error,3),
                vertical_overshoot_m=round(max_overshoot,3),landing_error_m=round(landing_error,3),
                score=round(value,3) if success else None)


def tune(config, gains, model_api=False, settings=None):
    baseline=checked_gains(gains)
    if model_api and settings is None:settings=api_settings()
    if settings and not all(settings.values()):
        raise ValueError('请先配置 PID_API_BASE_URL、PID_API_MODEL 和 PID_API_KEY')
    before=score(config,baseline)
    if model_api:
        candidates=request_candidates(settings,baseline,before)
    else:
        candidates=[]
        for key,(lo,hi) in PID_BOUNDS.items():
            for ratio in (.8,1.2):
                candidate=dict(baseline)
                candidate[key]=round(max(lo,min(hi,baseline[key]*ratio)),4)
                if candidate!=baseline and candidate not in candidates:candidates.append(candidate)
    evaluated=[(candidate,score(config,candidate)) for candidate in candidates]
    eligible=[(g,m) for g,m in evaluated if m['completed'] and m['vertical_overshoot_m']<=max(.2,before['vertical_overshoot_m']+.05)
              and m['landing_error_m']<=.15 and (before['score'] is None or m['score']<before['score']-.02)]
    best,after=min(eligible,key=lambda trial:trial[1]['score']) if eligible else (None,None)
    return dict(before=before,after=after,gains=best,evaluated=len(evaluated),method='api' if model_api else 'local')
