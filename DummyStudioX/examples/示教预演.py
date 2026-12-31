"""先打开 Dummy Studio X。脚本可从项目内的任意路径运行，只向本机仿真窗口发送点位。"""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from dummy_studio import Dummy


def demo(port=8792):
    arm=Dummy(mode="simulation",port=port,speed=18)
    arm.move_j([0,-22,98,-15,63,68],name="工作位")
    arm.move_j([-24,-20,106,-4,66,54],name="左侧观察")
    arm.gripper.open()
    arm.move_j([16,-14,109,8,70,75],name="右侧观察")
    arm.gripper.set_gap(25)
    arm.move_j([0,-22,98,-15,63,68],name="返回")
    return arm.preview()


if __name__=="__main__":
    print(demo())
