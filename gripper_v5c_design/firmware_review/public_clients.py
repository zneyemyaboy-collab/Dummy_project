"""Read only specified public text files. No import, build or execution of community projects."""
from pathlib import Path
from urllib.parse import quote
import requests,json,re,hashlib
D=Path(__file__).resolve().parent
c=D.parent/'work/source_audit'
refs=[('UrOyou/mks_stepmotor_stm32f4','main'),('codeloop-io/mks-servo-can','main'),('Nebensound/servoxxd-esphome','develop'),('UrOyou/DCONSrobo','main'),('mlogaj/MKSCanTester','main'),('projectsbytj/mks-driver','main')]
extra=['mksf4nofreertos/user_code/device/mks.c','mksf4nofreertos/user_code/device/mks.h','mks_servo_can/servo.py',
 'components/servoxxd/stepper/servoxxd_commands.h','components/servoxxd/stepper/servoxxd_command_decoder.cpp',
 'crates/mks-protocol/src/code.rs','crates/mks-protocol/src/codec.rs','crates/mks-protocol/src/command.rs','crates/mks-protocol/src/response.rs','mks_driver/frame.py','mks_driver/motor.py','mks_driver/bus.py']
extra+=['crates/mks-protocol/src/frame.rs','crates/mks-protocol/tests/protocol.rs','docs/hardware.md','crates/mks-protocol/src/types.rs']
def main():
    out=[];session=requests.Session()
    for i,(name,branch)in enumerate(refs):
        tree=c/f'3p_tree{i}.json'
        if not tree.exists():
            commit=next(x['commit']for x in json.loads((D/'public_clients.json').read_text('utf8'))if x['project']==name)
            r=session.get('https://api.github.com/repos/'+name+'/git/trees/'+commit+'?recursive=1',timeout=23);r.raise_for_status()
            tree.write_text(json.dumps(r.json(),ensure_ascii=False),'utf8')
        data=json.loads(tree.read_text('utf8'));commit=data['sha'];assert not data.get('truncated',False)
        for obj in data['tree']:
            path=obj['path']
            if path not in extra and path.lower()!='readme.md':continue
            assert obj['size']<512000
            file=c/f"external_{i}_{obj['sha']}.txt"
            if not file.is_file():
                src='https://raw.githubusercontent.com/'+name+'/'+commit+'/'+quote(path)
                r=session.get(src,timeout=16)
                if not r.ok:print(i,path,r.status_code,flush=True);continue
                blob=r.content
            else:blob=file.read_bytes()
            assert hashlib.sha1(b'blob '+str(len(blob)).encode()+b'\0'+blob).hexdigest()==obj['sha']
            if not file.exists():file.write_bytes(blob)
            try:text=blob.decode('utf-8-sig')
            except UnicodeDecodeError:text=blob.decode('gb18030','replace')
            rows=text.splitlines()
            finds={word:[k+1 for k,line in enumerate(rows) if word.lower() in line.lower()] for word in ('28D','0x31','0x38','0x40','0x83','0x98','0xf4','1.0.9','voltage','电压')}
            out.append(dict(project=name,commit=commit,path=path,git_blob=obj['sha'],url='https://github.com/'+name+'/blob/'+commit+'/'+quote(path),lines=finds))
            print(i,path.split('/')[-1],{k:t[:4] for k,t in finds.items()if t},flush=True)
    (D/'public_clients.json').write_text(json.dumps(out,ensure_ascii=False,indent=2)+'\n','utf8')
if __name__=='__main__':main()
