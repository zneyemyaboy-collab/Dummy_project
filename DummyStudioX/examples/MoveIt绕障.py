"""先打开 Dummy Studio X。该示例会按需启动已有 ROS 2 后台，仅读取规划结果。"""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from dummy_studio import Dummy


def demo(port=8792):
    arm=Dummy(mode="simulation",engine="moveit",port=port,speed=15)
    arm.move_j([-30,-20,108,-5,66,52],name="左侧观察")
    arm.move_j([16,-14,109,8,70,75],name="右侧观察")
    arm.add_box(center=[177,-17,72],size=[40,40,144],name="挡块")
    return arm.preview()


if __name__=="__main__":
    print(demo())
