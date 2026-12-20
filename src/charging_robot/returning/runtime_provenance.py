"""Read-only process provenance. Used to invalidate a prepared motion lease."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import os
import select
import time


def boot_id():
    return Path('/proc/sys/kernel/random/boot_id').read_text().strip()


def _identity(pid):
    path=Path('/proc',str(pid))
    stat=(path/'stat').read_text()
    tail=stat[stat.rfind(')')+2:].split()
    return dict(pid=pid,start_ticks=tail[19],executable=os.readlink(path/'exe'))


def process_identities():
    drivers=[];localizers=[]
    with os.scandir('/proc') as entries:
        for p in entries:
            if not p.name.isdigit():continue
            try:
                with open(p.path+'/cmdline','rb',buffering=0) as f:cmd=f.read()
            except OSError:continue
            if b'ychd_robot_node' not in cmd and b'component_container' not in cmd:continue
            args=[x.decode(errors='replace') for x in cmd.split(b'\0') if x]
            name=Path(args[0]).name
            if name=='ychd_robot_node':found=drivers
            elif name.startswith('component_container') and any('nav2_container' in x for x in args):found=localizers
            else:continue
            # Never silently ignore an unreadable second matching process.
            found.append(_identity(int(p.name)))
    return (drivers[0] if len(drivers)==1 else None,
            localizers[0] if len(localizers)==1 else None)


class ProcessSample:
    """Constructed off the ROS thread. PID handles detect exit between full scans."""
    def __init__(self, started, endpoints):
        self.started,self.endpoints=started,endpoints
        self.boot=boot_id()
        self.driver,self.localizer=process_identities()
        if not self.driver or not self.boot:
            raise ValueError('driver process identity missing or ambiguous')
        self.handles=[]
        self.exits=select.poll()
        try:
            for identity in (self.driver,self.localizer):
                if not identity:continue
                pid=identity['pid']
                fd=os.pidfd_open(pid)
                self.handles.append(fd)
                self.exits.register(fd,select.POLLIN)
                if _identity(pid)!=identity:raise ValueError('process changed during scan')
            self.finished=time.monotonic()
        except Exception:
            self.close()
            raise

    def alive(self):
        for fd,_ in self.exits.poll(0):
            if fd==self.handles[0]:return False
            self.localizer=None
        return True

    def close(self):
        for fd in self.handles:os.close(fd)
        self.handles.clear()


class ProcessMonitor:
    """One in-flight scan, no backlog. Only the ROS thread owns the current sample."""
    PERIOD=.5
    TIMEOUT=.25
    MAX_AGE=.75

    def __init__(self):
        self.pool=ThreadPoolExecutor(max_workers=1,thread_name_prefix='arbiter-proc')
        self.future=self.sample=None
        self.error='process verification pending'
        self.elapsed=0.

    def start(self,endpoints):
        if self.future is not None or self.pool is None:return
        self.started=time.monotonic()
        self.requested=endpoints
        self.future=self.pool.submit(ProcessSample,self.started,endpoints)

    def discard(self,reason):
        if self.sample is not None:self.sample.close()
        self.sample=None
        self.error=reason

    def invalidate(self,reason):
        self.requested=None
        self.discard(reason)

    def read(self,endpoints):
        if self.future is not None and self.requested!=endpoints:
            self.invalidate('driver endpoints changed during scan')
        if self.future is not None and self.future.done():
            future,self.future=self.future,None
            self.discard(None)
            try:
                self.sample=future.result()
                self.elapsed=self.sample.finished-self.sample.started
                if not 0<=self.elapsed<=self.TIMEOUT:self.discard('process scan timed out')
                elif self.requested is None:self.discard('process scan invalidated')
            except Exception as error:
                self.discard('process scan failed: '+str(error))
        now=time.monotonic()
        if self.future is not None and not 0<=now-self.started<=self.TIMEOUT:
            self.invalidate('process scan timed out')
        s=self.sample
        if s is not None:
            if s.endpoints!=endpoints:self.discard('driver endpoints changed during scan')
            elif not 0<=now-s.started<=self.MAX_AGE:self.discard('process identity expired')
            elif not s.alive():self.discard('driver process exited')
        return self.sample

    def close(self):
        self.discard('process monitor closed')
        if self.future is not None:
            def dispose(future):
                if not future.cancelled() and future.exception() is None:future.result().close()
            self.future.add_done_callback(dispose)
            self.future=None
        if self.pool is not None:
            self.pool.shutdown(wait=False,cancel_futures=True)
            self.pool=None


def panel_identity(epoch,arbiter_status):
    return dict(boot_id=boot_id(),panel_epoch=epoch,
                arbiter_instance=arbiter_status.get('instance_id'),
                driver_identity=arbiter_status.get('driver_identity'),
                localizer_identity=arbiter_status.get('localizer_identity'))
