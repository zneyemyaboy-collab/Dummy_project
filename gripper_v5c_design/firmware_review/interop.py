"""Check numeric interpretation against published example values; public files stay inert."""
from regression import *
if __name__=='__main__':
    src=json.loads(read(D/'public_clients.json'))
    assert len({x['project']for x in src})==6
    req={'servo.py':['data[:4]','0x31'],'mks.c':['readRealTimeLocation(uint8_t slaveAddr)','txBuffer[0] = 0x31'],
      'response.rs':['r.i48()', 'millivolts: r.u16()', 'milliamps: r.u16()','40 14 01 00 06'],
      'protocol.rs':['0x38, 0x5D, 0xC0, 0x01, 0xF4','millivolts: 24000','milliamps: 500','0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0'],
      'hardware.md':['SERVO57D_CAN','1.0.6 does not answer']}
    use={}
    for name,words in req.items():
        r=next(i for i in src if i['path'].split('/')[-1]==name)
        f=next(W.parent.glob('external_*_'+r['git_blob']+'.txt'))
        blob=f.read_bytes();assert hashlib.sha1(b'blob '+str(len(blob)).encode()+b'\0'+blob).hexdigest()==r['git_blob']
        assert all(k.encode() in blob for k in words),name
        use[name]=r['url']
    out=compile_run(D/'interop.cpp',P/'firmware',W/'interop.exe',[]).splitlines()
    assert sha(P/'firmware/bcan_wire.hpp')==sha(W/'guarded-source/bcan_wire.hpp')
    values=[list(map(int,z.split(',')))for z in out[:-1]]
    for expected,decoded,truncated in values:
        assert expected==decoded and int.from_bytes(expected.to_bytes(6,'big',signed=True)[:4],'big',signed=True)==truncated
    assert values[0]==[16384,16384,0] and values[1]==[-16,-16,-1]
    q=dict(host_only=True,external_code_executed=False,live_data=False,clients=len(set(t['project']for t in src)),files=len(src),source_urls=use,
           position_columns=['expected','local_C++','first_four_big_endian_bytes_only'],positions=values,tests=out[-1],
           community_vector={'mV':24000,'mA':500,'source':'MKSCanTester protocol.rs 713-719, simulator vector, not measured'},
           hardware_note='57D CAN V1.0.6 only. No evidence of 28D delivery firmware.')
    write(D/'interop.json',json.dumps(q,ensure_ascii=False,indent=2)+'\n')
    print(values,out[-1],len(src))
