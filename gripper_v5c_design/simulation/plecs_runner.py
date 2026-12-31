"""Bounded PLECS 4.8 local XML-RPC runner for offline fixtures only.
A uniquely named copy is loaded per fixture. No changes to user settings or other models.
"""
import os,sys,time,json,socket,shutil,subprocess,uuid,xmlrpc.client
from pathlib import Path
import numpy as np
import psutil
from make_models import ROOT,RESULTS,bus,bridge,buck
from reference import reference,initial_bus,buck_exact
DEFAULT=Path(r'C:\Plexim Plecs 4.8.2\PLECS 4.8 (64 bit)\PLECS.exe')
def port_open():
    try:
        with socket.create_connection(('127.0.0.1',1080),timeout=.4):return True
    except OSError:return False
class Bench:
    def __init__(self):
        self.proc=None;self.names={};self.children=[];self.timeout=socket.getdefaulttimeout()
    def __enter__(self):
        if not port_open():
            si=subprocess.STARTUPINFO()
            si.dwFlags |= subprocess.STARTF_USESHOWWINDOW
            si.wShowWindow = subprocess.SW_HIDE
            self.proc=subprocess.Popen([os.environ.get('PLECS_EXE',str(DEFAULT)),'-server'],startupinfo=si,creationflags=subprocess.CREATE_NO_WINDOW)
            print('Started isolated PLECS server PID',self.proc.pid,flush=True)
            for _ in range(180):
                if port_open():break
                if self.proc.poll() is not None and self.proc.returncode:
                    self.stop();raise RuntimeError('PLECS startup failed '+str(self.proc.returncode))
                time.sleep(.25)
            self.children=self.spawned_servers()
            if not port_open():
                self.stop()
                raise RuntimeError('PLECS server did not become ready in 45 s.')
        try:
            socket.setdefaulttimeout(55)
            self.rpc=xmlrpc.client.ServerProxy('http://127.0.0.1:1080/RPC2',allow_none=True)
            methods=self.rpc.system.listMethods()
            assert 'plecs.simulate' in methods and 'plecs.load' in methods
            return self
        except Exception:self.stop();raise
    def spawned_servers(self):
        if self.proc is None:return []
        servers=[]
        for candidate in psutil.process_iter(['pid','name','ppid']):
            if candidate.info['ppid']!=self.proc.pid or (candidate.info['name'] or '').lower()!='plecs.exe':continue
            try:
                if Path(candidate.exe()).resolve()==Path(self.proc.args[0]).resolve() and '-server'in candidate.cmdline():
                    servers.append(candidate)
            except (psutil.NoSuchProcess,psutil.AccessDenied):pass
        return servers
    def stop(self):
        socket.setdefaulttimeout(self.timeout)
        # On Windows the crash handler is the parent. Only end the exact child
        # started by this run, never another UI instance or a pre-existing listener.
        for child in self.children:
            try:
                if child.is_running() and child.ppid()==self.proc.pid and '-server'in child.cmdline():
                    child.terminate();child.wait(10)
            except psutil.NoSuchProcess:pass
        if self.proc and self.proc.poll() is None:
            self.proc.terminate();self.proc.wait(12)
    def __exit__(self,*a):
        try:
            for model in self.names.values():
                try:self.rpc.plecs.close(model)
                except xmlrpc.client.Fault:pass
        finally:self.stop()
    def sim(self,model,variables,span=None,dt=None):
        if model.name not in self.names:
            f=ROOT/(model.name+'.plecs')
            directory=ROOT.parent/'work'/'power_check'/'RPC'
            directory.mkdir(parents=True,exist_ok=True)
            shadow=directory/(model.name+'_'+uuid.uuid4().hex[:9]+'.plecs')
            shutil.copyfile(f,shadow)
            self.rpc.plecs.load(shadow.as_posix());self.names[model.name]=shadow.stem
            try:self.rpc.plecs.getModelTree(shadow.as_posix())
            except xmlrpc.client.Fault as e:print('Tree readback:',str(e)[:280],flush=True)
        name=self.names[model.name]
        assert set(variables)<=set(model.params)
        opts={'ModelVars':{k:float(x)for k,x in variables.items()},'SolverOpts':dict(TimeSpan=float(span or model.span),MaxStep=float(dt or model.dt))}
        res=self.rpc.plecs.simulate(name,opts)
        t=np.array(res['Time']);a=np.array(res['Values'])
        assert a.shape==(len(model.channels),len(t))and len(t)>9 and np.all(np.isfinite(a)),(name,len(t),a.shape)
        assert abs(t[-1]-opts['SolverOpts']['TimeSpan'])<1e-8 and (np.diff(t)>=0).all()
        return t,a
def smoke():
    reference()
    samples={}
    with Bench()as sim:
        for m,end in [(bus(),0.0002),(bridge(),.00035),(buck(),5e-6)]:
            v=m.params.copy()
            if m.name=='J6_Bus': v.update(initial_bus(v))
            if m.name=='Buck_5V':
                z=buck_exact(v);v.update({k:z[k]for k in ['Iinit','Vinit']})
            print('SMOKE',m.name,flush=True)
            t,a=sim.sim(m,v,end)
            samples[m.name]=dict(duration_s=end,points=len(t),outputs=m.channels,final=a[:,-1].tolist(),minimum=a.min(axis=1).tolist(),maximum=a.max(axis=1).tolist())
            print(len(t),a[:,-1],a.min(axis=1),a.max(axis=1),flush=True)
    (RESULTS/'smoke.json').write_text(json.dumps(samples,indent=2),'utf8')
if __name__=='__main__':smoke()
