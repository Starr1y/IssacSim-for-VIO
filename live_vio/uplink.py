"""Forward local Isaac TCP packets over a persistent authenticated WebSocket."""
import argparse,asyncio,json,struct,ssl
from pathlib import Path
import websockets
async def main(a):
 if not a.url.startswith('wss://') and not a.url.startswith(('ws://127.0.0.1:','ws://localhost:')):raise ValueError('Remote server must use wss:// with a valid certificate')
 async def handle(reader,writer):
  try:
   async with websockets.connect(a.url,max_size=8*1024*1024,ssl=ssl.create_default_context(cafile=a.ca_file) if a.url.startswith('wss://') else None) as ws:
    await ws.send(json.dumps({'role':'publisher','token':Path(a.token_file).read_text().strip(),'stream':a.stream}));assert json.loads(await ws.recv())['type']=='ready'
    while True:
     n=struct.unpack('!I',await reader.readexactly(4))[0]
     if n>8*1024*1024:raise ValueError('Oversize packet')
     raw=await reader.readexactly(n);await ws.send(raw)
     if json.loads(raw)['type']=='end':break
  except Exception as e:print('UPLINK_FAILED',repr(e),flush=True)
  finally:writer.close()
 server=await asyncio.start_server(handle,'127.0.0.1',a.port)
 print('UPLINK_READY',a.port,flush=True)
 async with server:await server.serve_forever()
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--url',required=True);p.add_argument('--ca-file');p.add_argument('--token-file',required=True);p.add_argument('--stream',default='demo');p.add_argument('--port',type=int,default=18765);asyncio.run(main(p.parse_args()))
