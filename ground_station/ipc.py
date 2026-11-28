"""Session-scoped, atomic command and telemetry exchange; no executable payloads."""
import json
import os
import time
import uuid
import hashlib
from contextlib import contextmanager
from pathlib import Path


@contextmanager
def json_guard(path):
    if os.name != 'nt':
        yield;return
    import ctypes
    from ctypes import wintypes
    kernel=ctypes.WinDLL('kernel32',use_last_error=True)
    kernel.CreateMutexW.argtypes=[ctypes.c_void_p,wintypes.BOOL,wintypes.LPCWSTR]
    kernel.CreateMutexW.restype=wintypes.HANDLE
    kernel.WaitForSingleObject.argtypes=[wintypes.HANDLE,wintypes.DWORD]
    kernel.ReleaseMutex.argtypes=[wintypes.HANDLE]
    kernel.CloseHandle.argtypes=[wintypes.HANDLE]
    name='Local\\IsaacStationJson_'+hashlib.sha256(str(Path(path).resolve()).lower().encode('utf-8')).hexdigest()
    handle=kernel.CreateMutexW(None,False,name)
    if not handle: raise OSError('Cannot create telemetry file mutex')
    acquired=False
    try:
        outcome=kernel.WaitForSingleObject(handle,200)
        if outcome not in (0,0x80): raise OSError('Telemetry file is busy')
        acquired=True
        yield
    finally:
        if acquired: kernel.ReleaseMutex(handle)
        kernel.CloseHandle(handle)


def atomic_json(path, value):
    with json_guard(path): _atomic_json(path,value)


def _atomic_json(path, value):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    temporary=path.with_name(path.name+'.'+uuid.uuid4().hex+'.tmp')
    temporary.write_text(json.dumps(value,ensure_ascii=False,allow_nan=False),encoding='utf-8')
    try:
        for attempt in range(6):
            try:
                os.replace(temporary,path)
                return
            except PermissionError:
                if attempt == 5: raise
                time.sleep(.005*(attempt+1))
    finally:
        try: temporary.unlink(missing_ok=True)
        except OSError: pass


def read_json(path, default=None):
    try:
        with json_guard(path): return _read_json(path,default)
    except OSError: return default


def _read_json(path, default=None):
    try:
        # Windows readers must allow an atomic rename while this handle is open.
        if os.name == 'nt':
            import ctypes
            from ctypes import wintypes
            kernel=ctypes.WinDLL('kernel32',use_last_error=True)
            kernel.CreateFileW.argtypes=[wintypes.LPCWSTR,wintypes.DWORD,wintypes.DWORD,ctypes.c_void_p,wintypes.DWORD,wintypes.DWORD,wintypes.HANDLE]
            kernel.CreateFileW.restype=wintypes.HANDLE
            kernel.CloseHandle.argtypes=[wintypes.HANDLE]
            handle=kernel.CreateFileW(str(Path(path).resolve()),0x80000000,0x1|0x2|0x4,None,3,0x80,None)
            if handle == wintypes.HANDLE(-1).value: return default
            import msvcrt
            try: fd=msvcrt.open_osfhandle(handle,os.O_RDONLY|os.O_BINARY)
            except OSError:
                kernel.CloseHandle(handle);raise
            with os.fdopen(fd,'r',encoding='utf-8') as stream: return json.load(stream)
        return json.loads(Path(path).read_text(encoding='utf-8'))
    except (OSError,ValueError): return default


class SimulationLink:
    def __init__(self, session):
        self.root=Path(session)/'station'
        (self.root/'commands').mkdir(parents=True,exist_ok=True)
        self.events=[];self.track=[];self.history=[];self.last_publish=0.;self.telemetry_write_failures=0
        self.log=(self.root/'commands.jsonl').open('a',encoding='utf-8',buffering=1)

    def poll(self):
        for path in sorted((self.root/'commands').glob('*.json')):
            command=read_json(path)
            try: path.unlink(missing_ok=True)
            except OSError: continue
            if not isinstance(command,dict): continue
            if time.time()-command.get('created_unix',0)>3.:
                self.ack(command,False,'Command expired; send again')
            else: yield command

    def ack(self, command, ok, message):
        event=dict(id=command.get('id'),action=command.get('action'),ok=ok,message=str(message),wall_unix=time.time())
        self.events.append(event);self.events=self.events[-15:]
        self.log.write(json.dumps(event,ensure_ascii=False)+'\n')

    def publish(self, status, force=False):
        now=time.monotonic()
        if not force and now-self.last_publish<.2: return
        self.last_publish=now
        p=status.get('position_m')
        if p and (not self.track or sum((p[i]-self.track[-1][i])**2 for i in range(3))>.01):
            self.track.append(p[:]);self.track=self.track[-1000:]
        elapsed=status.get('simulation_s',0.)
        if p and (not self.history or elapsed>self.history[-1][0]):
            self.history.append([elapsed,p[2],status.get('target_m',p)[2]])
            self.history=self.history[-2000:]
        status.update(wall_unix=time.time(),events=self.events,track=self.track,height_history=self.history)
        status['telemetry_write_failures']=self.telemetry_write_failures
        try: atomic_json(self.root/'telemetry.json',status)
        except OSError as exc:
            # Telemetry is expendable; a temporary reader/AV lock must not kill flight.
            self.telemetry_write_failures+=1
            if self.telemetry_write_failures==1 or self.telemetry_write_failures%50==0:
                print('TELEMETRY_WRITE_RETRY: '+str(exc),flush=True)

    def close(self): self.log.close()
