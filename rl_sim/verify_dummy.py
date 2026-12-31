"""Dummy V2B + K230 静态加载检查。仅连接本进程的 PyBullet，不推进仿真。"""

import argparse
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import time
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "ros2_ws" / "src" / "dummy_description"
MODEL = PACKAGE / "urdf" / "dummy_v2b_k230.urdf"
PREFIX = "package://dummy_description/"
POSE_DEG = {"j1": 0, "j2": 0, "j3": 90, "j4": 0, "j5": 0, "j6": 0}
PHYSICAL = ("base", "link1", "link2", "link3", "link4", "link5", "link6")
FRAMES = (
    "tcp", "gripper_center", "gripper_center_measured",
    "finger_pad_minus_y", "finger_pad_plus_y", "wrist_before_j6",
    "k230_camera_optical",
)


def require(condition, message):
    if not condition:
        raise ValueError(message)


def prepare_copy(destination):
    tree = ET.parse(MODEL)
    root = tree.getroot()
    require(root.get("name") == "dummy_v2b_k230", "模型名称不匹配")
    meshes = root.findall(".//mesh")
    for mesh in meshes:
        uri = mesh.get("filename", "")
        require(uri.startswith(PREFIX), f"无法识别的网格路径 {uri}")
        path = (PACKAGE / uri[len(PREFIX):]).resolve()
        require(path.is_relative_to((PACKAGE / "meshes").resolve()), f"网格超出目录 {uri}")
        require(path.is_file() and path.stat().st_size > 0, f"网格缺失或为空 {path}")
        mesh.set("filename", path.as_posix())
    require(meshes, "没有找到网格引用")
    print(f"源模型 {MODEL}\n已在临时副本中解析 {len(meshes)} 个网格引用")
    tree.write(destination, encoding="utf-8", xml_declaration=True)
    return root


def check_joints(p, body, root):
    joints = {j.attrib["name"]: j for j in root.findall("joint")}
    count = p.getNumJoints(body)
    require(count == len(joints) == len(POSE_DEG) + len(FRAMES), f"关节数量异常 {count}")
    indices = {p.getBodyInfo(body)[0].decode(): -1}
    require("base" in indices, "根连杆不是 base")
    infos = [p.getJointInfo(body, i) for i in range(count)]
    for info in infos:
        indices[info[12].decode()] = info[0]
    require(set(indices) == set(PHYSICAL + FRAMES), "加载后的连杆集合与 V2B 不符")
    require({info[1].decode() for info in infos} == set(joints), "关节名称与源文件不符")
    require({n for n, j in joints.items() if j.get("type") == "revolute"} == set(POSE_DEG),
            "可动关节与初始姿态不匹配")

    print("\n关节编号 / 名称 / 父子连杆 / 限位与初始值（度）")
    for info in infos:
        i, name, kind = info[0], info[1].decode(), info[2]
        joint = joints[name]
        parent = joint.find("parent").attrib["link"]
        child = joint.find("child").attrib["link"]
        require(info[16] == indices[parent] and i == indices[child], f"{name} 连接关系不符")
        label = f"{i:2d} {name}  {parent} -> {child}"
        if name not in POSE_DEG:
            require(joint.get("type") == "fixed" and kind == p.JOINT_FIXED and child in FRAMES,
                    f"{name} 应为固定关节")
            print(label, "固定")
            continue
        require(kind == p.JOINT_REVOLUTE, f"{name} 应为旋转关节")
        limit = joint.find("limit")
        require(limit is not None, f"{name} 缺少限位")
        for key, actual in zip(("lower", "upper", "effort", "velocity"), info[8:12]):
            expected = float(limit.attrib[key])
            require(math.isfinite(expected) and math.isclose(actual, expected, abs_tol=1e-6),
                    f"{name} 的 {key} 与源文件不符")
        lower, upper, effort, speed = info[8:12]
        angle = math.radians(POSE_DEG[name])
        require(lower <= angle <= upper and effort > 0 and speed > 0, f"{name} 初值或限位异常")
        p.resetJointState(body, i, angle, targetVelocity=0)
        actual = p.getJointState(body, i)[0]
        require(math.isclose(actual, angle, abs_tol=1e-7), f"{name} 初值回读失败")
        print(f"{label}  [{math.degrees(lower):g}, {math.degrees(upper):g}]"
              f"  初始 {math.degrees(actual):g}°  {effort:g} N·m  {speed:g} rad/s")
    return indices


def check_masses(p, body, root, indices):
    print("\n质量（kg）  URDF / PyBullet")
    total = extra = 0.0
    for name in PHYSICAL + FRAMES:
        link = root.find(f"link[@name='{name}']")
        require(link is not None, f"缺少连杆 {name}")
        mass = link.find("inertial/mass")
        actual = p.getDynamicsInfo(body, indices[name])[0]
        require(math.isfinite(actual) and actual >= 0, f"{name} 加载质量异常")
        if name in FRAMES:
            declared = "未定义" if mass is None else mass.attrib["value"]
            print(f"{name}  {declared} / {actual:.6f}", "  警告：有额外质量" if actual else "")
            extra += actual
            continue
        require(mass is not None, f"{name} 无质量定义")
        expected = float(mass.attrib["value"])
        require(math.isfinite(expected) and expected > 0, f"{name} 质量异常")
        total += expected
        fixed = name == "base"
        print(f"{name}  {expected:.6f} / {actual:.6f}", "（固定底座）" if fixed else "")
        require(math.isclose(actual, 0 if fixed else expected, abs_tol=1e-7),
                f"{name} 加载质量与预期不符")
    print(f"源文件实体总质量（含底座） {total:.6f} kg，辅助坐标系加载质量合计 {extra:.6f} kg")
    if extra > 0:
        print("警告：辅助坐标系带有质量，会影响动力学。本次保留加载原值，仅作静态检查。")
    return extra


def check_frames(p, body, root, indices):
    # getLinkState 的 [0:2] 是质心位姿，[4:6] 才是 URDF 连杆坐标系的世界位姿。
    poses = {}
    for name, i in indices.items():
        if i >= 0:
            poses[name] = p.getLinkState(body, i, computeForwardKinematics=True)[4:6]
    print("\n辅助坐标系  世界位置 XYZ（mm） / 世界姿态四元数 XYZW")
    fixed = {j.find("child").attrib["link"]: j for j in root.findall("joint[@type='fixed']")}
    for name in FRAMES:
        joint = fixed[name]
        parent = joint.find("parent").attrib["link"]
        origin = joint.find("origin")
        xyz = [float(v) for v in origin.attrib["xyz"].split()]
        rpy = [float(v) for v in origin.attrib["rpy"].split()]
        expected_pos, expected_q = p.multiplyTransforms(*poses[parent], xyz, p.getQuaternionFromEuler(rpy))
        pos, q = poses[name]
        # q 和 -q 表示相同旋转。比较两种符号中较小的误差。
        q_error = min(math.dist(q, expected_q), math.dist(q, [-v for v in expected_q]))
        require(math.dist(pos, expected_pos) <= 1e-5 and q_error <= 1e-5,
                f"{name} 相对 {parent} 的固定变换与源文件不符")
        print(f"{name}  {tuple(round(v * 1000, 3) for v in pos)} / {tuple(round(v, 6) for v in q)}")
    return poses


def show_frames(p, poses):
    p.resetDebugVisualizerCamera(0.86, 38, -24, [0.18, 0, 0.18])
    for name in ("tcp", "gripper_center", "k230_camera_optical"):
        pos, q = poses[name]
        for axis, color in enumerate(((1, 0, 0), (0, 1, 0), (0, 0, 1))):
            offset = [0.0, 0.0, 0.0]
            offset[axis] = 0.045
            end, _ = p.multiplyTransforms(pos, q, offset, [0, 0, 0, 1])
            p.addUserDebugLine(pos, end, color, lineWidth=3)
        p.addUserDebugText(name, [pos[0], pos[1], pos[2] + 0.035], [0.1, 0.1, 0.1], 1.1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--direct", action="store_true", help="无窗口检查，输出后立即退出")
    args = parser.parse_args()
    try:
        import pybullet as p
    except ImportError as exc:
        print(f"当前解释器 {sys.executable} 无法导入 PyBullet，已停止。\n{exc}", file=sys.stderr)
        return 1

    with TemporaryDirectory(prefix="dummy_v2b_") as folder:
        copy = Path(folder) / MODEL.name
        root = prepare_copy(copy)
        client = p.connect(p.DIRECT if args.direct else p.GUI)
        require(client >= 0, "无法创建本地 PyBullet 实例")
        try:
            if not args.direct:
                p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 0)
                p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)
            p.setRealTimeSimulation(0)
            body = p.loadURDF(copy.as_posix(), useFixedBase=True, flags=p.URDF_USE_INERTIA_FROM_FILE)
            require(body >= 0, "模型加载失败")
            indices = check_joints(p, body, root)
            extra = check_masses(p, body, root, indices)
            poses = check_frames(p, body, root, indices)
            print("\n静态加载检查完成" + ("，有辅助质量警告。" if extra else "。"), flush=True)
            if not args.direct:
                show_frames(p, poses)
                p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 1)
                print("关闭窗口或在终端按 Ctrl+C 退出。", flush=True)
                while p.isConnected(client):
                    time.sleep(0.05)
        finally:
            if p.isConnected(client):
                p.disconnect(client)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
    except Exception as exc:
        print(f"检查失败 {type(exc).__name__}  {exc}", file=sys.stderr)
        sys.exit(1)
