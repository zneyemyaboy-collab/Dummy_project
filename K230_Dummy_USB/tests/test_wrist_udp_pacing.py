"""Session-bound camera checks. No devices are opened."""
from types import SimpleNamespace as NS
import struct
import pytest
from test_wrist_stream import board, OWNER, PEER, ws
from tools.imitation.cameras import CamWristUdpClient

def test_incomplete_metrics_do_not_count_duplicates():
    client=CamWristUdpClient("127.0.0.1",1)
    def frame(fid):
        return struct.pack('>4sIIII',b'JUDP',fid,27,1450,0)+bytes(1400)
    active={}
    for fid in (1,1,2):
        assert client._reassemble(frame(fid),0,active,None)==(None,None)
    client._prune_inflight(active,.25)
    assert client.udp_incomplete==client.udp_one_short==2
    assert client.udp_partial_bytes==2800 and client.udp_bytes==4260
    assert client.udp_datagrams==3 and not active

@pytest.mark.parametrize('mode,attempts', [('temporary',3), ('busy',3), ('short',1), ('deadline',1), ('permanent',1)])
def test_retry_bounds_and_no_duplicate_chunk(board,mode,attempts):
    board.modules['socket'].SOCK_DGRAM=2
    frame=b'\xff\xd8\xff'+b'Q'*8100+b'\xff\xd9'
    board.modules['uctypes'].bytes_at=lambda *_:frame
    board.modules['media.vencoder'].StreamData=lambda:NS(pack_cnt=1,data_size=[len(frame)],data=[0])
    ws.start(board,OWNER,udp=True)
    req=[(OWNER.encode(),(PEER,43210))]
    def receive(size):
        if req:return req.pop()
        raise OSError(11)
    calls=[]
    def send(data,peer):
        magic,fid,ts,size,offset=struct.unpack('>4sIIII',bytes(data[:20]))
        if fid==1:
            calls.append((offset,board.t))
            if offset==0:
                if mode=='temporary' and len(calls)<3:raise OSError(11)
                if mode=='busy':return 0
                if mode=='short':return len(data)-1
                if mode=='deadline':
                    board.t+=25
                    raise OSError(105)
                if mode=='permanent':raise OSError(104)
        return len(data)
    board.srv.recvfrom.side_effect=receive
    board.srv.sendto.side_effect=send
    board.worker()
    assert len([p for p,t in calls if p==0])==attempts
    if mode=='temporary':
        assert [p for p,t in calls]==[0,0,0,1400,2800,4200,5600,7000]
        assert calls[-1][1]==calls[2][1] and calls[2][1]-calls[0][1]==2
    else:assert len(calls)==attempts
    assert board.globals['_CW_STATE'] is None
