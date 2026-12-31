"""专用于 Studio 的 REF 观察通道。无动作、切电源、设置参数或向电机查询的接口。"""
from contextlib import contextmanager
import hashlib
import json
import math
import struct
import time

# 与 stream_power_rgb 的已核验目录完全一致。固件变更后须复核传感器和快照语义。
DESC_SIZE = 23574
DESC_DIGEST = "1375ecf6760d1b7dbfe346d44575fadd16464add0cf0b88c8ad12fe8d0bc1c1d"
CRC = 0x4C7E
SERIAL = 0x315934803433
# 2 是主控 ADC 温度的无参 getter，3 只读结果。关节温度 getter 会发 CAN 请求，故不使用。
LENGTHS = {1:8, 2:0, 3:4, 343:30, 349:4, 350:4, 351:1}


class ReadError(RuntimeError):
    pass


def check_packet(packet):
    if not isinstance(packet,bytes) or len(packet) not in (8,12):
        raise ReadError("只读数据包长度不符")
    seq,field,size=struct.unpack_from("<HHH",packet)
    address=field&0x7fff
    if not (0<seq<32768 and field&0x8000):
        raise ReadError("只读数据包头不符")
    if packet[-2:]!=struct.pack("<H",CRC if address else 1):
        raise ReadError("REF 目录版本不符")
    if address==0 and len(packet)==12:
        offset,=struct.unpack_from("<I",packet,6)
        if 1<=size<=30 and (offset+size<=DESC_SIZE or (offset==DESC_SIZE and size==1)):
            return
    if address in LENGTHS and len(packet)==8 and size==LENGTHS[address]:
        return
    raise ReadError("请求超出只读端点范围")


class Sensor:
    def __init__(self,exchange,decoder):
        self._exchange=exchange
        self._decoder=decoder
        self._sequence=0
        self.verified=False
        self.broken=False
        self.rtt_ms=0.
        self._adc=False
        self.counts={}

    def _read(self,ep,offset=None):
        if self.broken:
            raise ReadError("只读连接已经中断")
        if ep and (ep not in LENGTHS or offset is not None or (ep!=1 and not self.verified)):
            raise ReadError("缺失校验或只读端点无效")
        if (ep==3)!=self._adc:
            raise ReadError("温度读数与采样不同步")
        if ep:
            size=LENGTHS[ep]
            request=b""
        else:
            if type(offset) is not int or not 0<=offset<=DESC_SIZE:
                raise ReadError("目录偏移无效")
            size=min(30,DESC_SIZE-offset) or 1
            request=struct.pack("<I",offset)
        self._sequence=(self._sequence+1)&0x7fff
        seq=self._sequence|0x80
        packet=struct.pack("<HHH",seq,ep|0x8000,size)+request+struct.pack("<H",CRC if ep else 1)
        check_packet(packet)
        try:
            t0=time.perf_counter_ns()
            data=self._exchange(packet)
            self.rtt_ms=(time.perf_counter_ns()-t0)/1e6
            required=0 if ep==0 and offset==DESC_SIZE else size
            if len(data)!=required+2 or data[:2]!=struct.pack("<H",seq|0x8000):
                raise ReadError("REF 应答长度或序号错误")
            if ep and self.rtt_ms>=100:
                raise ReadError("REF 读取超时")
            self.counts[ep]=self.counts.get(ep,0)+1
            self._adc=(ep==2)
            return data[2:]
        except BaseException:
            self.broken=True
            raise

    def verify(self):
        self.verified=False
        raw=b"".join(self._read(0,i) for i in range(0,DESC_SIZE,30))
        self._read(0,DESC_SIZE)
        if hashlib.sha256(raw).hexdigest()!=DESC_DIGEST:
            raise ReadError("固件接口目录与当前机型不一致")
        temperature=json.loads(raw)[2]
        if not (temperature["id"]==2 and temperature["name"]=="get_temperature"
                and temperature["inputs"]==[] and temperature["outputs"][0]["id"]==3
                and temperature["outputs"][0]["type"]=="float"):
            raise ReadError("主控温度接口不匹配")
        if int.from_bytes(self._read(1),"little")!=SERIAL:
            raise ReadError("主控身份与本机不符")
        self.verified=True

    def power(self):
        value=self._read(351)[0]
        if value not in (0,1):
            raise ReadError("主控处于过渡状态")
        return value

    def snapshot(self):
        return self._decoder(self._read(343))

    def counters(self):
        return tuple(int.from_bytes(self._read(e),"little") for e in (349,350))

    def temperature(self):
        self._read(2)
        value,=struct.unpack("<f",self._read(3))
        return round(value,2) if math.isfinite(value) and -30<value<150 else None


@contextmanager
def open_sensor():
    import usb.core
    import usb.util
    from dummy_driver import ref_native as ref

    if (ref.SERIAL,ref.CRC,ref.SIZE,ref.SHA256)!=(SERIAL,CRC,DESC_SIZE,DESC_DIGEST):
        raise ReadError("REF 协议定义已变更，请先复核")
    query=dict(find_all=True,idVendor=0x1209,idProduct=0x0D32)
    try:
        found=list(usb.core.find(**query))
    except usb.core.NoBackendError:
        import libusb_package
        found=list(usb.core.find(backend=libusb_package.get_libusb1_backend(),**query))
    if len(found)!=1:
        raise ReadError("未找到唯一的 REF 原生 USB 设备")
    device=found[0]
    claimed=False
    try:
        if device.serial_number!=f"{SERIAL:012X}":
            raise ReadError("REF USB 序列号不匹配")
        it=device.get_active_configuration()[(2,0)]
        ep={e.bEndpointAddress:e for e in it}
        if ((it.bInterfaceClass,it.bInterfaceSubClass)!=(0,1) or set(ep)!={3,131} or
            any(usb.util.endpoint_type(e.bmAttributes)!=2 or e.wMaxPacketSize!=64 for e in ep.values())):
            raise ReadError("REF 原生只读接口信息异常")
        usb.util.claim_interface(device,2)
        claimed=True
        def exchange(packet):
            check_packet(packet)
            timeout=150 if (int.from_bytes(packet[2:4],"little")&0x7fff)==0 else 60
            if ep[3].write(packet,timeout=timeout)!=len(packet):
                raise ReadError("USB 读取请求不完整")
            return bytes(ep[131].read(64,timeout=timeout))
        channel=Sensor(exchange,ref.decode)
        channel.verify()
        yield channel
    finally:
        try:
            if claimed:usb.util.release_interface(device,2)
        finally:
            usb.util.dispose_resources(device)
