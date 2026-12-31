"""只使用时间戳、内存 JPEG 和伪造串口，不启动相机或实体关节。"""
import io
import time
import numpy as np
import pytest
from PIL import Image
from types import SimpleNamespace
from tools.imitation.cameras import CameraFrame, DualCameraHub
from tools.imitation.pairing import Clock, pair_latest, pair_skew_ms, age_ms, latest_jpeg
from tools.imitation import dataset_io as data


def frame(sent, received, seq=1):
    return CameraFrame("sample", b"x", 0.,0.,seq,0,round(received*1e6),
                       None if sent is None else round(sent*1e6))


def test_closest_causal_pair_and_no_stale():
    history=[frame(100,105,1),frame(133,136,2),frame(166,169,3)]
    wrist=frame(129,180)
    top,w=pair_latest(history,wrist,now_ns=183000000)
    assert top.seq==2 and w is wrist and pair_skew_ms(top,w)==4.
    assert age_ms(wrist,183000000)==54.
    assert pair_latest(history,wrist,now_ns=170000000)==(None,None)
    assert pair_latest(history,wrist,now_ns=399000000)==(None,None)
    assert pair_latest([history[-1]],wrist,now_ns=183000000)==(None,None)
    assert pair_latest(history,None)==(None,None)


def test_no_silent_mixing_of_clocks():
    t,w=frame(110,150),frame(None,156)
    assert pair_latest([t],w,now_ns=170000000)==(None,None)
    a,b=pair_latest([t],w,clocked=False,now_ns=170000000)
    assert a is t and b is w and pair_skew_ms(a,b) is None


def test_clock_wrap_rejection_and_error_budget():
    c=Clock.from_probes([(30,27,50),(100,2**30-5,103)])
    assert c.error_ms==2.5
    assert c.sent_ns(3,115000000)==109500000
    assert c.sent_ns(3,118000000) is None
    assert c.sent_ns(1,123000000) is None
    assert c.sent_ns(35,153000000)==141500000
    with pytest.raises(ValueError):Clock.from_probes([])
    with pytest.raises(ValueError):Clock.from_probes([(0,5,79)])


@pytest.mark.parametrize("ppm",[-40,35])
def test_half_hour_clock_drift_and_queued_packets(ppm):
    c=Clock(0,0.,2.)
    errors=[]
    for n in range(1,31001):
        tick=67*n
        elapsed=tick*(1+ppm/1e6)
        delay=4.+(n*7%17)*.25 + (90 if n%251==0 else 0)
        mapped=c.sent_ns(tick,round((elapsed+delay)*1e6))
        assert mapped is not None
        errors.append(abs(mapped/1e6-elapsed))
    assert max(errors)<2.0


def test_complete_jpegs_and_coalescing():
    def jpg(c):
        b=io.BytesIO()
        Image.new("RGB",(24,24),color=c).save(b,"JPEG")
        return b.getvalue()
    a=jpg("red")
    b=jpg("blue")
    assert latest_jpeg(a)==(a,0)
    assert latest_jpeg(a+a+b)==(b,2)
    assert latest_jpeg(a+b[:-1])==(None,0)
    assert latest_jpeg(b"corrupt")==(None,0)


def test_hub_does_not_return_unmatched_packets():
    hub=DualCameraHub(top_data_port='fake',top_ctrl_port='fake',wrist_repl_port='fake')
    assert hub.snapshot_pair()==(None,None)
    now=time.perf_counter_ns()/1e6
    top=frame(now-35,now-30)
    wrist=frame(now-39,now-10)
    hub.top_client=SimpleNamespace(history=lambda:(top,))
    hub.wrist_client=SimpleNamespace(latest=lambda:wrist)
    assert hub.snapshot_pair()==(top,wrist)
    assert hub.fresh_pair((top.seq,wrist.seq),timeout_ms=0)==(None,None)
    assert hub.fresh_pair((top.seq-1,wrist.seq),timeout_ms=0)==(None,None)
    assert hub.fresh_pair((top.seq-1,wrist.seq-1),timeout_ms=0)==(top,wrist)
    hub.wrist_client.latest=lambda:frame(now-250,now)
    assert hub.snapshot_pair()==(None,None)


def test_recording_metadata_without_changing_old_episodes(tmp_path):
    frames=[]
    for i in range(5):
        frames.append(data.RecordedStep(i*.06667,np.zeros(7),np.zeros(7),{'cam_top':b'1','cam_wrist':b'2'},
                     {'cam_top':30,'cam_wrist':29},{'cam_top':2*i,'cam_wrist':i//2},
                     {'cam_top':100000000*i+2600000,'cam_wrist':100000000*i}))
    p=data.save_episode(tmp_path,'test',frames)
    d=data.load_episode_arrays(p)
    assert np.allclose(d['pair_skew_ms'],2.6)
    assert d['cam_wrist_seq'].tolist()==[0,0,1,1,2]
    import json
    meta=json.loads((p/'info.json').read_text('utf8'))
    assert meta['repeated_steps']=={'cam_top':0,'cam_wrist':2}
    assert meta['camera_age_basis']=='estimated_board_send'


def test_closed_loop_configuration_is_separate(tmp_path):
    from tools.imitation import record
    from workbench import leader
    cfg=record.recording_leader_config(leader,SimpleNamespace(gripper_gain=4.5,gripper_offset_deg=2.))
    assert cfg.gripper_open(2.)==0. and cfg.gripper_open(22.)==1.
    assert leader.LeaderConfig().gripper_open(2.)>0.
    with pytest.raises(ValueError):
        record.recording_leader_config(leader,SimpleNamespace(gripper_gain=float('nan')))
    assert DualCameraHub(top_data_port='f',top_ctrl_port='g',wrist_repl_port='h').wrist_skip==1


def test_client_uses_hardware_and_clock_by_default(monkeypatch):
    from tools.imitation import cameras
    options={}
    def fake_top(*args,**kw):
        options.update(kw)
        return SimpleNamespace(start=lambda:None, stop=lambda:None)
    monkeypatch.setattr(cameras,'CamTopClient',fake_top)
    h=DualCameraHub(top_data_port='t',top_ctrl_port='c',enable_wrist=False)
    h.start()
    h.stop()
    assert options['legacy_jpeg'] and options['sync_clock'] and options['skip']==1

