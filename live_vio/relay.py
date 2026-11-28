"""Authenticated WebSocket fan-out. Public binds require TLS. No estimator or GT fitting here."""
import argparse,asyncio,json,ssl,hmac
from pathlib import Path
import websockets
class Relay:
 def __init__(self,token):self.token=token;self.streams={}
 async def handle(self,ws,path):
  state=None;role=None;task=None
  try:
   hello=json.loads(await asyncio.wait_for(ws.recv(),10));role=hello.get('role');name=hello.get('stream','default')
   if not hmac.compare_digest(str(hello.get('token','')),self.token):await ws.close(code=1008,reason='authentication failed');return
   state=self.streams.setdefault(name,{'publisher':None,'started':False,'subscribers':{}})
   if role=='subscriber':
    if state['started']:await ws.close(code=1008,reason='join before acquisition; reset estimator for next session');return
    q=asyncio.Queue(maxsize=32);state['subscribers'][ws]=q;await ws.send(json.dumps({'type':'ready','role':role}))
    async def write():
     while True:
      raw=await q.get()
      try:await asyncio.wait_for(ws.send(raw),5)
      finally:q.task_done()
    task=asyncio.create_task(write());await ws.wait_closed()
   elif role=='publisher':
    if state['publisher'] is not None:await ws.close(code=1008,reason='publisher already connected');return
    state['publisher']=ws;await ws.send(json.dumps({'type':'ready','role':role}));ended=False
    async for raw in ws:
     packet=json.loads(raw)
     if packet['type']=='start':state['started']=True
     elif not state['started']:raise ValueError('missing start')
     for client,q in list(state['subscribers'].items()):
      try:q.put_nowait(raw)
      except asyncio.QueueFull:await client.close(code=1013,reason='receiver backlog, restart session')
     if packet['type']=='end':ended=True;break
    for client,q in list(state['subscribers'].items()):
     if ended:
      try:await asyncio.wait_for(q.join(),5)
      except asyncio.TimeoutError:pass
     await client.close(code=1000 if ended else 1011,reason='session complete' if ended else 'publisher disconnected')
   else:await ws.close(code=1008,reason='unknown role')
  except Exception:
   await ws.close(code=1011,reason='transport error')
  finally:
   if task:task.cancel()
   if state:
    state['subscribers'].pop(ws,None)
    if state['publisher'] is ws:state['publisher']=None;state['started']=False
async def main(a):
 token=Path(a.token_file).read_text().strip()
 if len(token)<24:raise ValueError('Use a random token of at least 24 characters')
 tls=None
 if a.cert and a.key:tls=ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER);tls.load_cert_chain(a.cert,a.key)
 elif a.host not in ['127.0.0.1','localhost','::1']:raise ValueError('Public listen requires --cert and --key; do not expose plaintext listener')
 relay=Relay(token)
 async with websockets.serve(relay.handle,a.host,a.port,ssl=tls,max_size=8*1024*1024,ping_interval=20):
  print('RELAY_READY',a.host,a.port,flush=True);await asyncio.Future()
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--host',default='127.0.0.1');p.add_argument('--port',type=int,default=8765);p.add_argument('--token-file',required=True);p.add_argument('--cert');p.add_argument('--key');asyncio.run(main(p.parse_args()))
