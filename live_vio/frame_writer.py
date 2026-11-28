"""Bounded background PNG writer and transport; keeps Kit's UI thread responsive."""
import queue,threading,time,io,base64
from PIL import Image

class FrameWriter:
 def __init__(self,sender,folder):
  self.sender=sender;self.folder=folder;self.queue=queue.Queue(maxsize=2);self.error=None;self.stats=[];self.closed=False
  for i in range(2):(folder/f'cam{i}').mkdir(exist_ok=True)
  self.thread=threading.Thread(target=self._run,daemon=True);self.thread.start()
 def _run(self):
  while True:
   job=self.queue.get()
   try:
    if job is None:return
    packet,frames=job;start=time.perf_counter();filename=str(packet['timestamp_ns'])+'.png';pngs=[]
    for i,pixels in enumerate(frames):
     buffer=io.BytesIO();Image.fromarray(pixels).convert('L').save(buffer,format='PNG',compress_level=1);png=buffer.getvalue();(self.folder/f'cam{i}'/filename).write_bytes(png);pngs.append(base64.b64encode(png).decode())
    encoded=time.perf_counter();packet['pngs']=pngs;self.sender.send(packet);end=time.perf_counter()
    self.stats.append((packet['seq'],(encoded-start)*1000,(end-encoded)*1000))
   except Exception as exc:self.error=exc;return
   finally:self.queue.task_done()
 def check(self):
  if self.error is not None:raise RuntimeError('Frame writer/transport failed') from self.error
 def submit(self,packet,frames,pump=None):
  start=time.perf_counter()
  while True:
   self.check()
   try:self.queue.put((packet,frames),timeout=.005);return (time.perf_counter()-start)*1000
   except queue.Full:
    if pump:pump()
 def finish(self,pump=None):
  if self.closed:return
  while self.queue.unfinished_tasks:
   self.check()
   if pump:pump()
   time.sleep(.002)
  self.check();self.queue.put(None);self.thread.join(timeout=11)
  if self.thread.is_alive():raise TimeoutError('Frame writer did not finish')
  self.closed=True
