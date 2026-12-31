"""Independent acceptance checks. Only synthetic ROS acknowledgements and the offline model."""
import json
import sys
import queue
import time
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"native_ref"))
import host
from paced import PacedSupervisor
from twin import Model
from dummy_driver.ref_motion import run, Plan, Cancelled, RefError

PLAN=Plan.from_dict(json.loads((Path(host.__file__).parent/'native_motion.json').read_text()))


class Peer:
    def __init__(self, fault=None,rtt=.025):
        self.fault=fault
        self.inbox=queue.Queue()
        self.pending=None
        self.rtt=rtt
        self.sent=[]
        self.dead=False

    def send(self,**msg):
        assert self.pending is None
        self.sent.append(msg["index"])
        now=time.perf_counter()
        self.pending=(now+(self.rtt if msg["index"] else .003),msg["index"])

    def recv(self,seconds):
        if self.pending is None:
            time.sleep(seconds)
            raise TimeoutError
        when,index=self.pending
        lag=when-time.perf_counter()
        if lag>seconds:
            time.sleep(seconds)
            raise TimeoutError
        time.sleep(max(0.,lag))
        self.pending=None
        if index==3:
            if self.fault=="cancel":
                self.dead=True
                return dict(kind="cancel",index=index)
            if self.fault=="disconnect":
                self.dead=True
                raise EOFError("injected")
            if self.fault=="wrong-index":
                self.dead=True
                return dict(kind="next",index=index-1)
        if index==1 and self.fault=="bool":
            self.dead=True
            return dict(kind="next",index=True)
        return dict(kind="next",index=index)

    def ack(self,i,t,s,q):
        self.send(index=i)
        assert self.recv(.120)==dict(kind="next",index=i)


def case(paced,fault=None):
    peer=Peer(fault,.002 if fault else .035)
    model=Model(realtime=True)
    unit=model.device()
    supervisor=PacedSupervisor(peer) if paced else None
    bad=[]
    original=unit.step
    def checked(frame,position):
        if peer.dead:
            bad.append(unit.sent)
        return original(frame,position)
    unit.step=checked
    try:
        try:
            if paced:
                with supervisor as sup:
                    result=run(unit,PLAN,sup.ack,before_step=sup.check_active)
                    sup.finalize()
                    result.update(sup.metrics())
            else:
                result=run(unit,PLAN,peer.ack)
            assert fault is None
            assert result['stream_idle']
            if paced:
                assert result['last_acked_step']==unit.sent
        except (RefError,EOFError,Cancelled) as exc:
            assert fault and peer.dead,(fault,exc)
            assert not bad, bad
            assert isinstance(exc,dict(cancel=Cancelled,disconnect=EOFError).get(fault,RefError))
            result=dict(fault=fault,stopped=unit.stop_confirmed,after_fault=bad)
        assert unit.stop_confirmed
        if paced:assert not supervisor.worker_alive
        return result
    finally:
        model.close()

if __name__=='__main__':
    output={name:case(True,name) for name in ['cancel','wrong-index','disconnect','bool']}
    for name in ['--inspect','--execute-reviewed','--preview']:
        with patch.object(host,'usb_device',side_effect=AssertionError('device opened')),patch.object(sys,'argv',['host.py','--paced',name]+([] if name=='--inspect' else ['test.json'])):
            try:host.main()
            except SystemExit as e:assert e.code==2
            else:raise AssertionError('unexpected hardware or preview branch')
    output['sync_35ms'] = case(False)
    output['paced_35ms'] = case(True)
    assert output['paced_35ms']['commands']>output['sync_35ms']['commands']
    print(json.dumps(output,ensure_ascii=False,indent=2))
