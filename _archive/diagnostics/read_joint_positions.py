"""仅对 REF USB CDC 主控执行 #GETJPOS，不使能、不复位、不写参数。"""
import json
import serial
from serial.tools import list_ports

ports = list(list_ports.comports())
print(json.dumps([dict(port=p.device, description=p.description, vid=p.vid, pid=p.pid)
                  for p in ports], ensure_ascii=False, indent=2))
targets = [p for p in ports if p.vid == 0x1209 and p.pid == 0x0D32]
if len(targets) != 1:
    raise SystemExit(f"需要恰好一个 VID_1209&PID_0D32 串口，当前找到 {len(targets)} 个；未发送指令。")
port = serial.Serial(port=None, baudrate=115200, timeout=1, write_timeout=1)
port.dtr = False
port.rts = False
port.port = targets[0].device
try:
    port.open()
    port.reset_input_buffer()
    port.write(b"#GETJPOS\n")
    port.flush()
    reply = port.read_until(b"\n", 512)
    print("主控原始响应：", repr(reply))
    if not reply:
        raise SystemExit("串口已打开，但没有收到查询响应。")
finally:
    port.close()
