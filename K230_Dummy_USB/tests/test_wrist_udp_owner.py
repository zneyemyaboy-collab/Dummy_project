"""Independent board simulation. Uses the project's fake CanMV and virtual clock."""
import struct
from types import SimpleNamespace as NS
from test_wrist_stream import board, OWNER, OTHER, HOST, PEER, ws

def test_udp_owner_binding_latest_and_heartbeat_expiry(board):
    board.modules["socket"].SOCK_DGRAM=2
    frame=b'\xff\xd8\xff'+b'Q'*3011+b'\xff\xd9'
    payload=b'\xff\xd8\xffOLD\xff\xd9'+frame
    board.modules["uctypes"].bytes_at=lambda *_:payload
    board.modules["media.vencoder"].StreamData=lambda:NS(pack_cnt=1,data_size=[len(payload)],data=[0])
    ws.start(board,OWNER,udp=True)
    addr=(PEER,3333)
    req=[(OWNER.encode(),(HOST,4444)),(OTHER.encode(),addr),(OWNER.encode(),addr),(OWNER.encode(),(PEER,4444))]
    def recv(_):
        if req:return req.pop(0)
        raise OSError(11)
    packets=[]
    def send(data,peer):
        packets.append((bytes(data),peer,board.t))
        return len(data)
    board.srv.recvfrom.side_effect=recv
    board.srv.sendto.side_effect=send
    board.worker()
    assert packets and all(p==addr and 15<=t<=2015 for b,p,t in packets)
    for i,(b,_,_) in enumerate(packets[:3]):
        magic,fid,ts,size,off=struct.unpack(">4sIIII",b[:20])
        assert (magic,fid,size,off)==(b'JUDP',1,len(frame),i*1400)
        assert b[20:]==frame[off:off+1400]
    assert 8000<=board.t<8100
    assert board.globals['_CW_STATE'] is None
    board.media.deinit.assert_called_once()

def test_udp_no_owner_no_image(board):
    board.modules["socket"].SOCK_DGRAM=2
    ws.start(board,OWNER,udp=True)
    board.srv.recvfrom.return_value=(OTHER.encode(),(PEER,3210))
    board.worker()
    board.srv.sendto.assert_not_called()
    assert 20000<=board.t<20100
    assert board.globals['_CW_STATE'] is None
