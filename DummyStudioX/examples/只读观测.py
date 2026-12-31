"""双击桌面 Dummy Studio X 后运行。默认读取主控，只有 --cameras 才会打开双相机。"""
import argparse
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from dummy_studio import Dummy, StudioError


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--cameras", action="store_true", help="读取已唤醒的双 K230，内存接收 JPEG")
    parser.add_argument("--aligned", action="store_true", help="等待包围图像发送时刻的两帧关节数据")
    parser.add_argument("--port", default=8792, type=int)
    args = parser.parse_args()
    if args.aligned and not args.cameras:
        parser.error("--aligned 需要 --cameras")
    with Dummy(mode="observe", port=args.port) as arm:
        arm.connect(cameras=args.cameras)
        s = arm.get_state()["sample"]
        print("采样类型", "休眠快照" if s["power"] else "主控反馈")
        print("六轴角度（度）", s["q"])
        print("法兰位姿", s["pose"]["tcp"])
        print("夹爪中心位姿", s["pose"]["gripper_center"])
        print("主控温度（℃）", s["temperature_c"] if s["temperature_c"] is not None else "未知")
        print("超出模型行程的轴号", s["limit_axes"])
        print("超出收纳起始角窗口的轴号", s["start_axes"])
        if args.cameras:
            duo=arm.get_cameras(synchronized=args.aligned)
            print("俯视、腕部 JPEG 长度",len(duo["top"]),len(duo["wrist"]))
            print("两路软件发送时间差（ms）",duo["pair"]["skew_ms"])
            print("图对时刻的插值角度",duo["pair"]["q"])

if __name__ == "__main__":
    try:
        main()
    except StudioError as ex:
        print(str(ex))
        raise SystemExit(1)
