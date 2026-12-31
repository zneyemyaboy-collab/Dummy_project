"""隔离的只读显示节点。回放按 MCU 时间戳，实时输入只接收 REF 的 JSON 行。"""
import json
import math
import sys
import time
from pathlib import Path

from .checks import NAMES, six, in_range


def recordings(path):
    status, count, data = json.loads(Path(path).read_text(encoding="utf8"))
    if status != 'ACK' or count != len(data) or not data:
        raise ValueError('轨迹记录不完整')
    elapsed, last = 0, None
    for _, tick, flags, state, fault, age, q in data:
        if last is not None:
            dt = (tick - last) & 0xffffffff
            if not 0 < dt < 1000000:
                raise ValueError("回放时间异常")
            elapsed += dt
        last = tick
        yield elapsed/1e6, dict(tick_us=tick, raw_deg=six(q), flags=flags,
            state=state, fault=fault, oldest_ms=age, enabled=bool(flags&1))


def display_sample(row, previous=None):
    q = six(row['raw_deg'])
    tick = row['tick_us']
    if type(tick) is not int or not 0 <= tick < 2**32:
        raise ValueError('时间戳越界')
    if previous is not None and not (0 < ((tick - previous) & 0xffffffff) < 1000000):
        raise ValueError("样本重复、乱序或断流")
    rtt = row.get("rtt_ms",0)
    age = row['oldest_ms']
    if not (0 <= age < 25 and 0 <= rtt and rtt + age < 25):
        raise ValueError('过期帧已丢弃')
    if row['fault'] or row['state'] or row['flags'] & 0x81fe:
        raise ValueError("控制器忙或故障")
    return [math.radians(v) for v in q], ('' if in_range(q) else 'LIMIT')


def live_rows():
    # 一次请求只允许返回一次读数。接收端以单调时钟计算整个往返，避免跨主机墙钟偏差。
    for seq in range(1201):
        start = time.monotonic_ns()
        print("SAMPLE",seq,flush=True)
        line = sys.stdin.readline()
        if not line:
            return
        row = json.loads(line)
        if row.get("request") != seq:
            raise ValueError("转发序号错误")
        row["round_trip_ms"] = (time.monotonic_ns()-start)/1e6
        yield None,row


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    rclpy.init(args=args)
    node = Node('dummy_observe')
    filename = node.declare_parameter('record', '').value
    rate = node.declare_parameter('speed',1.).value
    repeat = node.declare_parameter('loop',False).value
    prefix = '/dummy_replay' if filename else '/dummy_observe'
    pub = node.create_publisher(JointState, prefix + '/joint_states', 10)
    info = node.create_publisher(String, prefix+'/status',10)
    try:
        if filename and not 0.05 <= rate <= 4:
            raise ValueError("回放倍率无效")
        if filename:
            # 仅回放等待订阅者，直播不预存旧姿态。
            deadline = time.monotonic()+2.
            while pub.get_subscription_count()==0 and time.monotonic()<deadline:
                time.sleep(.04)
        count, skipped, warning = 0, 0, 0
        while rclpy.ok():
            last = None
            source = recordings(filename) if filename else live_rows()
            start = time.monotonic()
            for t,row in source:
                if not rclpy.ok():
                    break
                if filename:
                    time.sleep(max(0.,start + t/rate - time.monotonic()))
                try:
                    if not filename and (row['enabled'] or row['flags']&1):
                        raise ValueError('失能观察已结束')
                    if not filename and row['round_trip_ms'] > 250:
                        raise ValueError('只读转发响应过期')
                    rad,flag = display_sample(row,last)
                except ValueError as exc:
                    skipped += 1
                    info.publish(String(data=json.dumps(dict(status="BLOCKED",reason=str(exc)))))
                    last = None
                    if not filename and (row['enabled'] or row['state'] or row['fault']):
                        break
                    continue
                last=row['tick_us']
                if flag:
                    warning+=1
                msg = JointState()
                msg.name=list(NAMES)
                msg.position=rad
                msg.header.stamp=node.get_clock().now().to_msg()
                pub.publish(msg)
                info.publish(String(data=json.dumps(dict(row,source=prefix,status=flag or 'OK',
                                                        execution_allowed=False))))
                count+=1
            if not filename or not repeat:
                break
            time.sleep(1.)
        node.get_logger().info(f"{prefix} published={count} limit={warning} skipped={skipped}")
        if not count:
            raise RuntimeError("没有收到可显示数据")
        time.sleep(.25)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
