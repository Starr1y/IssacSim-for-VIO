"""Local simulated ground station. Standard-library-only Windows application."""
import argparse
import errno
import json
import threading
import time
import uuid
import webbrowser
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
from ipc import atomic_json,read_json
from pid_tuner import api_settings,checked_api_settings,tune

ACTIONS={'mission','takeoff','land','return_land','hold','goto','route','imu_noise','velocity','wind','play','pause','stop','pid_apply','pid_reset'}


def create_server(run, port=18880, *, fallback_port=False, session_file=None):
    initial_run=Path(run);(initial_run/'station/commands').mkdir(parents=True,exist_ok=True)
    assets={
        '/':('index.html','text/html'),
        '/index.html':('index.html','text/html'),
        '/station.css':('station.css','text/css'),
        '/station.js':('station.js','text/javascript'),
    }
    asset_root=Path(__file__).parent
    tuning_lock=threading.Lock()
    session_lock=threading.Lock()

    def active_run():
        if session_file:
            name=read_json(session_file,{}).get('session')
            if name and Path(name).name==name:
                return initial_run.parent/name
        return initial_run

    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args): pass
        def response(self,code,value,kind='application/json; charset=utf-8'):
            data=value if isinstance(value,bytes) else json.dumps(value,ensure_ascii=False,allow_nan=False).encode('utf-8')
            self.send_response(code);self.send_header('Content-Type',kind)
            self.send_header('Content-Length',str(len(data)));self.send_header('Cache-Control','no-store')
            self.send_header('X-Content-Type-Options','nosniff');self.end_headers();self.wfile.write(data)

        def valid_host(self):
            return self.headers.get('Host') in ('127.0.0.1:'+str(self.server.server_port),'localhost:'+str(self.server.server_port))

        def do_GET(self):
            if not self.valid_host(): self.response(403,{'error':'Invalid host'});return
            if self.path in assets:
                filename,mime=assets[self.path]
                self.response(200,(asset_root/filename).read_bytes(),mime+'; charset=utf-8')
            elif self.path=='/api/status':
                run=active_run();root=run/'station'
                status=read_json(root/'telemetry.json',{})
                launcher=read_json(root/'launcher.json',{})
                receiver=read_json(run/'receiver_report.json',{})
                zero=read_json(root/'vio_zero_request.json',{})
                restarting=(run/'restart.request').exists()
                age=time.time()-status.get('wall_unix',0)
                self.response(200,dict(session=run.name,output_dir=str(run),connected=age<3.,age_s=age if status else None,telemetry=status,launcher=launcher,vio_height=read_json(run/'vio_height.json',[]),fused_height=read_json(run/'fused_height.json',{}),
                                       restart_available=bool(session_file) and status.get('lifecycle') in ('ready','complete') and not restarting,
                                       restarting=restarting,zero_available=receiver.get('counts',{}).get('estimates',0)>0 and not receiver.get('error') and not restarting,
                                       zero_requested=zero.get('id'),display_zero=receiver.get('display_zero')))
            elif self.path=='/api/pid/settings':
                try: settings=api_settings()
                except (OSError,ValueError,AttributeError):settings={}
                # Return only suggested values. A configured key is never sent back to the browser.
                self.response(200,dict(base_url=settings.get('base_url',''),model=settings.get('model',''),configured=all(settings.get(k) for k in ('base_url','model','api_key'))))
            else: self.response(404,{'error':'Not found'})

        def do_POST(self):
            expected={'http://127.0.0.1:'+str(self.server.server_port),'http://localhost:'+str(self.server.server_port)}
            if not self.valid_host() or self.headers.get('Origin') not in expected:
                self.response(403,{'error':'Use the local ground station page'});return
            if self.path not in ('/api/command','/api/pid/tune'): self.response(404,{'error':'Not found'});return
            try:
                length=int(self.headers.get('Content-Length','0'))
                if not 0<length<=16384: raise ValueError('Invalid request length')
                if not self.headers.get('Content-Type','').startswith('application/json'): raise ValueError('JSON required')
                data=json.loads(self.rfile.read(length))
                run=active_run();root=run/'station'
                if self.path=='/api/pid/tune':
                    self.tune_pid(data, root)
                    return
                if isinstance(data,dict) and data.get('action') in ('restart','vio_zero'):
                    self.session_command(run, data['action'])
                    return
                if not isinstance(data,dict) or data.get('action') not in ACTIONS: raise ValueError('Unknown command')
                status=read_json(root/'telemetry.json',{})
                if time.time()-status.get('wall_unix',0)>3. or status.get('lifecycle')!='ready' or (run/'restart.request').exists():
                    self.response(409,{'error':'仿真尚未就绪或已经结束，请查看状态栏'});return
                if len(list((root/'commands').glob('*.json')))>30:
                    self.response(429,{'error':'Command queue busy'});return
                command=dict(id=uuid.uuid4().hex,created_unix=time.time(),action=data['action'],data=data.get('data',{}))
                if not isinstance(command['data'],dict): raise ValueError('Command data must be an object')
                atomic_json(root/'commands'/(str(time.time_ns())+'_'+command['id']+'.json'),command)
                self.response(202,{'id':command['id'],'queued':True})
            except (ValueError,TypeError,KeyError) as exc: self.response(400,{'error':str(exc)})
            except OSError: self.response(503,{'error':'指令暂时无法写入，请稍后重试'})

        def session_command(self,run,action):
            root=run/'station'
            request=dict(id=uuid.uuid4().hex,created_unix=time.time(),action=action)
            with session_lock:
                restart=run/'restart.request'
                if restart.exists():
                    self.response(409,{'error':'正在保存并重新开始仿真'});return
                if action=='restart':
                    state=read_json(root/'telemetry.json',{}).get('lifecycle')
                    if not session_file or state not in ('ready','complete'):
                        self.response(409,{'error':'等待仿真就绪后再重新开始'});return
                    atomic_json(restart,request)
                else:
                    receiver=read_json(run/'receiver_report.json',{})
                    if receiver.get('counts',{}).get('estimates',0)==0 or receiver.get('error'):
                        self.response(409,{'error':'等待 OpenVINS 输出位置后再归零'});return
                    atomic_json(root/'vio_zero_request.json',request)
            self.response(202,{'id':request['id'],'queued':True})

        def tune_pid(self,data,root):
            if not isinstance(data,dict) or data.get('method') not in ('local','api'):
                raise ValueError('请选择本地或 API 调参')
            status=read_json(root/'telemetry.json',{})
            if status.get('lifecycle')!='ready' or time.time()-status.get('wall_unix',0)>3. or not status.get('pid'):
                self.response(409,{'error':'等待仿真连接后再试跑'});return
            if not tuning_lock.acquire(blocking=False):
                self.response(429,{'error':'已有一组参数正在试跑'});return
            try:
                config=json.loads((asset_root.parent/'manual_control/control_config.json').read_text(encoding='utf-8-sig'))
                use_api=data['method']=='api'
                settings=checked_api_settings(data['settings']) if use_api and 'settings' in data else None
                result=tune(config,status['pid']['gains'],model_api=use_api,settings=settings)
                self.response(200,result)
            finally:
                tuning_lock.release()

    class LocalServer(ThreadingHTTPServer):
        allow_reuse_address=False
    try:
        return LocalServer(('127.0.0.1',port),Handler)
    except OSError as exc:
        address_in_use = exc.errno in (errno.EADDRINUSE,10048) or getattr(exc,'winerror',None)==10048
        if not fallback_port or not port or not address_in_use:
            raise
        return LocalServer(('127.0.0.1',0),Handler)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--run',required=True,type=Path);p.add_argument('--port',type=int,default=18880);p.add_argument('--no-browser',action='store_true');p.add_argument('--fallback-port',action='store_true');p.add_argument('--session-file',type=Path);a=p.parse_args()
    server=create_server(a.run,a.port,fallback_port=a.fallback_port,session_file=a.session_file)
    url='http://127.0.0.1:'+str(server.server_port)
    if a.port and server.server_port!=a.port:
        print(f'Port {a.port} is unavailable. Using {url}',flush=True)
    atomic_json(a.run/'station/server.json',dict(url=url,session=a.run.name))
    print('GROUND_STATION_READY '+url,flush=True)
    if not a.no_browser: threading.Timer(.5,lambda:webbrowser.open(url)).start()
    try: server.serve_forever(poll_interval=.2)
    except KeyboardInterrupt: pass
    finally: server.server_close()
