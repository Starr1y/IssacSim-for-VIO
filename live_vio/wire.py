"""Length-prefixed JSON packets; nanosecond timestamps are decimal strings."""
import json,socket,struct
MAX_PACKET=8*1024*1024
class Sender:
 def __init__(self,host,port):
  self.sock=socket.create_connection((host,port),timeout=10);self.sock.settimeout(10)
 def send(self,data):
  raw=json.dumps(data,separators=(',',':')).encode();assert len(raw)<=MAX_PACKET
  self.sock.sendall(struct.pack('!I',len(raw))+raw)
 def close(self):self.sock.close()
