"""离线模拟的 K230 串口：按 ``cli_rpc`` 的 @@DCLI 协议应答，模拟关节运动。

只用于离线测试和 ``python -m workbench --sim`` 演示界面，永远不访问硬件。
它复现的是**上位机能观察到的行为**（授权、限位、关节按速度插补、夹爪/视觉
状态），不是固件的完整语义；抓取任务使用原始 REPL 交互，模拟器不支持。
"""

from __future__ import annotations

import ast
import json
import re
import threading
import time

from canmv.dummy_interface import JOINT_LIMITS_DEG


RESTING = (0.0, -75.0, 180.0, 0.0, 0.0, 0.0)
HOMING = (0.0, 0.0, 90.0, 0.0, 0.0, 0.0)
_CALL_RE = re.compile(r"_dcli\.run\((\d+), ('(?:[^'\\]|\\.)*'|\"(?:[^\"\\]|\\.)*\"), "
                      r"lambda: \((.*)\)\)\s*$")
_NUMBERS_RE = re.compile(r"[-+]?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?")


class SimulatedK230Serial:
    """pyserial 风格的对象：``write`` 接收命令，``read`` 返回应答字节。"""

    def __init__(self, port=None, baudrate=115200, timeout=0.1, write_timeout=1.0,
                 clock=time.monotonic, stuck_repl=False, **_):
        self.port = port
        # stuck_repl：模拟 REPL 停在半截输入，收到 Ctrl+C 之前对任何命令都不回应。
        self._stuck = stuck_repl
        self.is_open = True
        self.timeout = timeout
        self.clock = clock
        self._lock = threading.Lock()
        self._rx = bytearray()
        self._tx = bytearray()
        self._joints = list(RESTING)
        self._target = list(RESTING)
        self._speed = 10.0
        self._last_step = clock()
        self._armed_until = None
        self._enabled = True
        self._gripper = "pulse=2000us"
        self._vision = "STOPPED"
        self._ring = dict(brightness=30, mode=0, enabled=True, power=0)
        self.commands = []

    # ---------------------------------------------------------------- pyserial
    @property
    def in_waiting(self):
        with self._lock:
            return len(self._rx)

    def _require_open(self, operation):
        # 与 pyserial 相同：句柄关闭后读写直接抛异常（实机报“句柄无效”）。
        if not self.is_open:
            import serial
            raise serial.SerialException("%s failed (端口已关闭)" % operation)

    def write(self, data):
        self._require_open("WriteFile")
        with self._lock:
            self._tx.extend(data)
            while b"\r" in self._tx:
                line, _, rest = bytes(self._tx).partition(b"\r")
                self._tx = bytearray(rest)
                self._handle(line.decode("utf-8", "replace"))
            if b"\x03" in self._tx:
                self._tx = self._tx.replace(b"\x03", b"").replace(b"\x02", b"")
                self._stuck = False
                self._emit_raw("KeyboardInterrupt:")
        return len(data)

    def read(self, count=1):
        self._require_open("ReadFile")
        deadline = self.clock() + (self.timeout or 0)
        while True:
            with self._lock:
                self._advance()
                if self._rx:
                    chunk = bytes(self._rx[:count])
                    del self._rx[:count]
                    return chunk
            if self.clock() >= deadline:
                return b""
            time.sleep(0.005)

    def flush(self):
        pass

    def close(self):
        self.is_open = False

    # ---------------------------------------------------------------- 模拟
    def _advance(self):
        now = self.clock()
        dt, self._last_step = now - self._last_step, now
        if not self._enabled:
            return
        deltas = [t - j for t, j in zip(self._target, self._joints)]
        largest = max(abs(d) for d in deltas)
        if largest < 1e-6:
            return
        fraction = min(1.0, self._speed * dt / largest)  # 同步插补，最大轴按速度运动
        self._joints = [j + d * fraction for j, d in zip(self._joints, deltas)]

    def _armed(self):
        return self._armed_until is not None and self.clock() < self._armed_until

    def _emit_raw(self, text):
        self._rx.extend((text + "\r\n").encode("utf-8"))

    def _frame(self, phase, request_id=None, label=None, **fields):
        payload = {"version": 1, "phase": phase}
        if request_id is not None:
            payload["id"] = request_id
        if label is not None:
            payload["label"] = label
        payload.update({key: str(value) for key, value in fields.items()})
        self._emit_raw("@@DCLI " + json.dumps(payload))

    def _handle(self, line):
        line = line.strip()
        if not line:
            return
        self.commands.append(line)
        if self._stuck:
            return
        if "cli_rpc" in line and "hello()" in line:
            self._frame("HELLO", capabilities="request_id,started,returned,error")
            return
        match = _CALL_RE.search(line)
        if match is None:
            self._emit_raw("SyntaxError: invalid syntax")
            return
        request_id = int(match.group(1))
        label = ast.literal_eval(match.group(2))
        expression = match.group(3)
        self._frame("STARTED", request_id, label)
        try:
            result = self._evaluate(expression)
        except Exception as error:
            self._frame("ERROR", request_id, label, error_type=type(error).__name__,
                        message=str(error))
            return
        self._frame("RETURNED", request_id, label, result=repr(result))

    def _require_armed(self):
        if not self._armed():
            raise PermissionError("运动授权未解锁；请先 motion unlock")

    def _evaluate(self, expression):
        numbers = [float(value) for value in _NUMBERS_RE.findall(expression)]
        if expression.startswith("dc.rgb_enable("):
            self._ring["enabled"] = "True" in expression
            return True
        if expression.startswith("dc.rgb_mode("):
            mode = int(numbers[-1])
            if mode != 6:
                self._ring["mode"] = mode
            if mode in (6, 7):
                self._ring["enabled"] = mode == 7
            return True
        if expression.startswith("dc.rgb_brightness("):
            if numbers:
                self._ring["brightness"] = int(numbers[-1])
            return dict(self._ring)
        if "dc.joint_angles()" in expression and "authorization_status" in expression:
            return (tuple(round(v, 6) for v in self._joints), self._armed())
        if expression.startswith("dc.joint_angles("):
            return tuple(round(v, 6) for v in self._joints)
        if "grip.status()['state']" in expression:
            return (self._gripper, self._vision)
        if expression.startswith("dc.move_j("):
            self._require_armed()
            values = numbers[-6:]
            for index, (value, (lower, upper)) in enumerate(zip(values, JOINT_LIMITS_DEG)):
                if not lower <= value <= upper:
                    raise ValueError("j%d 超出限位" % (index + 1))
            self._target = values
            return True
        if expression.startswith("dc.set_joint_speed("):
            self._require_armed()
            self._speed = max(0.001, numbers[-1])
            return True
        if expression.startswith("dc.arm_motion("):
            seconds = numbers[-1] if len(numbers) >= 1 else 120.0
            self._armed_until = self.clock() + seconds
            return True
        if expression.startswith("dc.disarm("):
            self._armed_until = None
            return True
        if expression.startswith(("dc.emergency_stop(", "dc.robot_enable(False")):
            self._enabled = False
            self._armed_until = None
            self._target = list(self._joints)
            return True
        if expression.startswith("dc.robot_enable(True"):
            self._require_armed()
            self._enabled = True
            self._target = list(RESTING)
            return True
        if expression.startswith(("dc.resting(", "dc.homing(")):
            self._require_armed()
            self._target = list(RESTING if "resting" in expression else HOMING)
            return True
        if expression.startswith("grip.set_pulse_us("):
            self._gripper = "pulse=%dus" % int(numbers[-1])
            return {"last_cli_pulse_us": int(numbers[-1])}
        if expression.startswith("grip.open("):
            self._gripper = "pulse=2000us"
            return {"last_cli_pulse_us": 2000}
        if expression.startswith("grip.status("):
            return {"state": self._gripper, "pwm_active": True}
        if expression.startswith("vs.start("):
            self._vision = "RUNNING"
            return True
        if expression.startswith("vs.stop("):
            self._vision = "STOPPED"
            return True
        if expression.startswith("vs.status("):
            return {"state": self._vision, "frames": 0, "target": None}
        if expression.startswith("dc.authorization_status("):
            return {"motion_armed": self._armed(), "maintenance_armed": False}
        if expression.startswith("dc.status("):
            return {"state": "READY", "dummy_online": True, "motion_armed": self._armed()}
        return None
