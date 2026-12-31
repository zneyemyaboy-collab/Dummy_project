"""Temperature log for one already sleeping Dummy rig. No motion or power control."""
from pathlib import Path
from datetime import datetime,timezone,timedelta
from collections import deque
import ast,json,math,time,uuid,os,subprocess,base64
import serial
from serial.tools import list_ports
from tools.imitation.config import ROOT,detect_hardware_ports,CAM_TOP_OTG_VID_PID
from workbench import wrist_stream as ws

OUT=ROOT/'build'/'standby_temperature'
CN=timezone(timedelta(hours=8))
LIMIT={'ref':60.,'wrist':60.,'top':65.}
NAMES={'ref':'主控','wrist':'腕部 K230','top':'俯视 K230'}
SOURCE="""def _sleep_temp(wrist):
    import time,sys,machine
    from mpp import pm
    power=sys.modules.get('standby_power')
    saved=getattr(power,'_profiles',None)
    low=saved is not None and saved.confirmed()
    values=(time.ticks_ms(),pm.cpu.get_freq(),pm.kpu.get_freq(),low)
    if not low or globals().get('_CW_STATE') is not None:
        return ('left_sleep',values)
    if not wrist:
        return ('ok',values,machine.temperature())
    import dummy_controller as dc,dummy_interface as di,dummy_stream as ds
    c=dc.get_controller()
    if c.state!='READY' or not c.protocol.descriptor_verified or c.protocol.profile not in ('stream_power','stream_power_rgb'):
        return ('not_ready',values,machine.temperature())
    a=c.authorization_status(False)
    s=ds.read_state(dc.robot())
    if a['motion_armed'] or a['maintenance_armed'] or s.flags&511 or s.state or s.fault:
        return ('not_idle',values)
    obj=dc.robot()
    status=obj._run(di.RISK_READ,'POWER_QUERY',lambda:obj.protocol.call(di.EP_STANDBY_POWER,b'',1)[0])
    return ('ok' if status==1 else 'ref_awake',values,machine.temperature(),dc.controller_temperature(),status,s.flags,s.reply_age_ms)
"""


def probe(wrist):
    ports=list(list_ports.comports())
    hw=detect_hardware_ports(ports)
    if (hw.cam_wrist_repl,hw.cam_wrist_ctrl,hw.cam_top_otg,hw.cam_top_ctrl)!=('COM11','COM9','COM15','COM10') or sum((x.vid,x.pid)==CAM_TOP_OTG_VID_PID for x in ports)!=1:
        raise RuntimeError('identity')
    with serial.Serial(port=None,baudrate=115200,timeout=.08,write_timeout=1.5) as stream:
        stream.dtr=stream.rts=False
        stream.port=hw.cam_wrist_repl if wrist else hw.cam_top_otg
        stream.open()
        time.sleep(.15)
        if stream.in_waiting:
            raise RuntimeError("busy")
        with ws._borrowed(stream,uuid.uuid4().hex) as r:
            return ast.literal_eval(ws._call(r,SOURCE,"repr(_sleep_temp(%r))"%wrist))


def read():
    w=probe(True)
    if w[0]!='ok':return {'status':w[0],'board':'wrist'}
    t=probe(False)
    if t[0]!='ok':return {'status':t[0],'board':'top'}
    c={'ref':w[3],'wrist':w[2],'top':t[2]}
    if not all(math.isfinite(x) and -30<x<150 for x in c.values()):
        raise ValueError('invalid')
    return dict(status='ok',c=c,ref_power=w[4],flags=w[5],reply_ms=w[6],wrist=w[1],top=t[1])


def alert(row,prev):
    if row['status']!='ok':return []
    warnings=[]
    for k,x in row['c'].items():
        old=[v['c'][k] for v in prev if v['status']=='ok' and 30<=row['epoch']-v['epoch']<=310]
        delta=x-min(old) if old else 0
        if x>=LIMIT[k] or delta>=8:
            warnings.append(f"{NAMES[k]} {x:.1f}°C"+(f"（近5分钟升高 {delta:.1f}°C）" if delta>=8 else ''))
    return warnings


def write(row,filename):
    with (OUT/filename).open('a',encoding='utf-8') as fp:
        fp.write(json.dumps(row,ensure_ascii=False)+'\n')


def notify(msg):
    # Windows desktop notification, no online service.
    script="""Add-Type -AssemblyName System.Windows.Forms
Add-Type -AssemblyName System.Drawing
$n = New-Object System.Windows.Forms.NotifyIcon
$n.Icon = [System.Drawing.SystemIcons]::Warning
$n.Visible = $true
$n.ShowBalloonTip(12000,'Dummy 三机温度提醒','"""+msg.replace("'","''")+"""',[System.Windows.Forms.ToolTipIcon]::Warning)
Start-Sleep -Seconds 15
$n.Dispose()"""
    subprocess.Popen(['powershell.exe','-NoProfile','-NonInteractive','-EncodedCommand',
                      base64.b64encode(script.encode('utf-16le')).decode('ascii')],
                      creationflags=subprocess.CREATE_NO_WINDOW)


def main():
    import msvcrt
    OUT.mkdir(parents=True,exist_ok=True)
    lock=(OUT/'monitor.lock').open('a+b')
    lock.seek(0)
    msvcrt.locking(lock.fileno(),msvcrt.LK_NBLCK,1)
    prev=deque(maxlen=8)
    failed=0
    last_event=0.
    last_peak=0.
    sid=uuid.uuid4().hex[:10]
    while True:
        start=time.monotonic()
        if (OUT/'stop.flag').exists():break
        try:
            row=read()
        except Exception as exc:
            row={'status':'unavailable','error':type(exc).__name__}
        row.update(epoch=time.time(),time=datetime.now(CN).isoformat(timespec='seconds'),pid=os.getpid(),session=sid)
        status=row['status']
        failed=failed+1 if status in ('not_ready','unavailable') else 0
        stop=failed>=3 or status in ('left_sleep','not_idle','ref_awake')
        warnings=alert(row,prev)
        row.update(warnings=warnings,stopped=stop)
        write(row,'readings.jsonl')
        tmp=OUT/'latest.tmp'
        tmp.write_text(json.dumps(row,ensure_ascii=False,indent=2),encoding='utf8')
        tmp.replace(OUT/'latest.json')
        peak=max(row.get('c',{'x':0}).values())
        if stop or (warnings and (row['epoch']-last_event>=600 or peak>=last_peak+3)):
            last_event=row['epoch']
            last_peak=peak
            write(row,'alerts.jsonl')
            try:notify('；'.join(warnings) if warnings else '设备退出休眠或连续无法读取，已停止本轮测温。')
            except OSError:pass
        if stop:break
        prev.append(row)
        time.sleep(max(1,60-(time.monotonic()-start)))


if __name__=='__main__':main()

