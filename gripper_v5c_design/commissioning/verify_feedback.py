"""Run with python verify_feedback.py. Two published current payloads + synthetic angle values.
No device libraries are opened. No USB, CAN, motion, flash or user settings are touched.
"""
from pathlib import Path
import hashlib,json,sys,subprocess
D=Path(__file__).resolve().parent
R=D.parent
W=R/'work/feedback'
W.mkdir(parents=True,exist_ok=True)
sys.path.insert(0,str(R/'ref'))
import host
def check():
    binfile=W/'feedback_check.exe'
    cmd=['g++','-std=c++17','-O2','-static','-I'+str(R/'firmware'),'-Wall','-Wextra','-Werror',str(D/'feedback_check.cpp'),'-o',str(binfile)]
    subprocess.run(cmd,cwd=W,check=True,timeout=90)
    run=subprocess.check_output([str(binfile)],text=True,cwd=W,timeout=20).strip()
    assert run.startswith('PASS ')
    raw=(W/'feedback_replay.bin').read_bytes()
    assert len(raw)==60
    vectors=[]
    for k,(mv,ma) in enumerate([(22403,10),(22365,397)]):
        a=host.decode(raw[k*30:k*30+30],0)
        assert a.encoder==0x3ff0 and a.drive_ma==ma and a.voltage_mv==mv and a.limit_ma==600
        assert a.gap_mm is None and not a.write_allowed and not a.driver_enabled
        vectors.append(dict(input_signed_angle=(-16,0x7ff0)[k],raw_tick=a.encoder,calibrated_gap_mm=a.gap_mm,
                            reported_mA=a.drive_ma,configured_mA=a.limit_ma,reported_mV=a.voltage_mv))
    table=(R/'output/接口/CAN-只读联调表.csv')
    import csv
    with table.open(encoding='utf-8-sig',newline='')as f:
        log=list(csv.reader(f))
    assert len(log)==16 and '现场' in log[0][-1]
    model={'evidence':'Makerbase CAN v1.0.9 p.40 payloads with checksum adjusted in memory to the test address; angle and profile simulated.',
        'hardware_tested':False,'force_calibrated':False,'real_response_rows':sum(bool(row[-1].strip())for row in log[1:]),
        'summary':run,'samples':vectors,'mode':'READY, 5 ms service, immediate replies, 6000 ms; observation mode only runs one explicit probe.',
        'sha256':{str(f.relative_to(R)):hashlib.sha256(f.read_bytes()).hexdigest()for f in (R/'firmware/bcan_wire.hpp',R/'firmware/bcan_controller.hpp',R/'ref/host.py',D/'feedback_check.cpp',R/'work/supplier/canbook.pdf',R/'work/supplier/can28.pdf')}}
    print(run,'Host decode verified:',vectors)
    (D/'feedback_check.json').write_text(json.dumps(model,ensure_ascii=False,indent=2)+'\n','utf8')
if __name__=='__main__':check()
