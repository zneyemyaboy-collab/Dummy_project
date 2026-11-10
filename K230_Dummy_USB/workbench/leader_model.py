"""Star Arm 102-LD 主动臂的 3D 外观：官方 LD URDF 的连杆网格，按 LD URDF 自己的运动链摆放。

网格来自官方仓库 servodevelop/Star-Arm-102 的 ``hardware/102-ld/urdf/stararm102-ld-hd-description``
（9 个 STL，单位米，各连杆视觉原点为零）。仓库 LICENSE.md 写明硬件文件还没有统一的授权，所以网格**不入库**：
放在 ``workbench/assets/star_arm_102ld/``（.gitignore 已忽略 workbench/assets/，打包时整个目录随安装包），本机自用。
没有网格时工作台照旧只画骨架。取网格：``python -m workbench.leader_model --fetch``（只下载这 9 个文件）。

运动链取 LD URDF 的关节原点（网格就画在这些连杆系里）。它与 ``leader.LEADER_CHAIN``（官方 ROS 版 URDF）的大臂、
前臂偏置各差约 8 mm，末端（link6 原点）在关节范围内最多差 18 mm、姿态差 < 0.01°（tests/test_leader_model.py）。
关节同步映射只用关节角，不受影响；显示模型时骨架也按这条链画（``points_mm``），线不会戳出模型。
LD URDF 把 joint5 写成 fixed，这里与 LEADER_CHAIN 一致按转动轴 (0, 0, −1)。手柄两片扳机（joint7）按 0 画。
"""

from __future__ import annotations

import argparse
import hashlib
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
MESH_DIR = ROOT / "workbench" / "assets" / "star_arm_102ld"
SOURCE = ("https://raw.githubusercontent.com/servodevelop/Star-Arm-102/main/hardware/102-ld/urdf/"
          "stararm102-ld-hd-description/meshes/")
# LD URDF（stararm102_ld_hd_description.urdf）joint1～joint6：父连杆系下的 xyz（米）、rpy（弧度），轴都是 (0, 0, −1)
LD_CHAIN = (
    ((0.0, 0.0, 0.03135), (0.0, 0.0, 0.0)),
    ((0.0, 0.0, 0.061025), (-1.5708, 0.0, 3.1416)),
    ((0.12162, -0.002, 0.0), (0.0, 0.0, -1.5708)),
    ((0.024219, -0.10865, 0.0), (0.0, 0.0, -1.5708)),
    ((0.035, -0.00203, 0.0), (-1.5708, 0.0, 0.0)),
    ((0.1186, 0.0, 0.005875), (-1.5708, 0.0, -1.5708)),
)
AXIS = (0.0, 0.0, -1.0)
# 手柄扳机（link6 系下，按 0 画）
HANDLE_ORIGINS = ((0.0032934, -0.0014419, -0.0031), (-0.016371, -0.0022579, -0.002))
# 网格文件 → 挂在 frames_m() 的第几个坐标系（0 = Base，1～6 = link1～6，7、8 = 手柄两片）
MESH_FILES = ("base_link.STL", "link1.STL", "link2.STL", "link3.STL", "link4.STL", "link5.STL", "link6.STL",
              "link7_left.STL", "link7_right.STL")
# 官方仓库 11-06 的文件大小（字节，git tree 记录），下载后核对
MESH_SIZES = (392584, 717484, 750084, 984084, 197284, 980584, 751184, 199384, 168084)
# 外观：官方 URDF 是纯白。实物是白色外壳 + 黑色舵机，统一画成暖白哑光
RGBA = (0.86, 0.87, 0.88, 1.0)
METALLIC, ROUGHNESS = 0.05, 0.55


def _origin(xyz, rpy):
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
    matrix[:3, 3] = xyz
    return matrix


_ORIGINS = tuple(_origin(xyz, rpy) for xyz, rpy in LD_CHAIN)


def frames_m(joints_deg):
    """[Base, link1, …, link6, 扳机左, 扳机右] 在主动臂 Base 下的位姿（米）。joints_deg：URDF 关节角（度）。"""
    frames, current = [np.eye(4)], np.eye(4)
    for origin, value in zip(_ORIGINS, joints_deg):
        turn = np.eye(4)
        turn[:3, :3] = Rotation.from_rotvec(np.asarray(AXIS) * math.radians(float(value))).as_matrix()
        current = current @ origin @ turn
        frames.append(current.copy())
    for xyz in HANDLE_ORIGINS:
        frames.append(current @ _origin(xyz, (0.0, 0.0, 0.0)))
    return frames


def points_mm(joints_deg, tip_mm=(0.0, 0.0, 0.0)):
    """与 leader.leader_points_mm 同样的骨架折线（Base → 各关节 → 末端，mm），按 LD 链算，和模型对得上。"""
    frames = frames_m(joints_deg)[:7]
    tip = frames[-1] @ np.r_[np.asarray(tip_mm, float) / 1000.0, 1.0]
    return [frame[:3, 3] * 1000.0 for frame in frames] + [tip[:3] * 1000.0]


def available(mesh_dir=None) -> bool:
    mesh_dir = Path(MESH_DIR if mesh_dir is None else mesh_dir)
    return all((mesh_dir / name).is_file() for name in MESH_FILES)


def load_meshes(mesh_dir=None):
    """[(坐标系序号, trimesh)]；缺文件返回 []。合并重复顶点（STL 每个三角形都带自己的三个顶点）。"""
    mesh_dir = Path(MESH_DIR if mesh_dir is None else mesh_dir)
    if not available(mesh_dir):
        return []
    import trimesh

    out = []
    for index, name in enumerate(MESH_FILES):
        mesh = trimesh.load(Path(mesh_dir) / name, force="mesh")
        mesh.merge_vertices()
        out.append((index, mesh))
    return out


def fetch(mesh_dir=None, opener=None):
    """从官方仓库下载 9 个网格（约 5.1 MB），大小与 MESH_SIZES 一致才落盘。返回下载的文件名。"""
    import urllib.request

    opener = opener or (lambda url: urllib.request.urlopen(url, timeout=60).read())
    mesh_dir = Path(MESH_DIR if mesh_dir is None else mesh_dir)
    mesh_dir.mkdir(parents=True, exist_ok=True)
    done = []
    for name, size in zip(MESH_FILES, MESH_SIZES):
        target = mesh_dir / name
        if target.is_file() and target.stat().st_size == size:
            continue
        data = opener(SOURCE + name)
        if len(data) != size:
            raise RuntimeError("%s 大小 %d 字节，与官方仓库记录 %d 不符，未保存" % (name, len(data), size))
        target.with_suffix(".part").write_bytes(data)
        target.with_suffix(".part").replace(target)
        done.append(name)
    (mesh_dir / "SOURCE.txt").write_text(
        "Star Arm 102-LD 连杆网格，来自 %s\n仓库 LICENSE.md：硬件文件尚无统一授权，仅本机自用，不入库、不外传。\n%s\n" % (
            SOURCE, "\n".join("%s  sha256=%s" % (name, hashlib.sha256((mesh_dir / name).read_bytes()).hexdigest())
                              for name in MESH_FILES)), encoding="utf-8")
    return done


def main(argv=None):
    parser = argparse.ArgumentParser(description="Star Arm 102-LD 主动臂网格")
    parser.add_argument("--fetch", action="store_true", help="从官方仓库下载 9 个连杆网格（约 5.1 MB）")
    args = parser.parse_args(argv)
    if args.fetch:
        names = fetch()
        print("已下载 %d 个文件到 %s" % (len(names), MESH_DIR) if names else "网格已齐，不用下载")
    meshes = load_meshes()
    print("网格 %s：%s" % ("齐" if meshes else "缺", MESH_DIR))
    for index, mesh in meshes:
        print("  %-16s %6d 面" % (MESH_FILES[index], len(mesh.faces)))


if __name__ == "__main__":
    main()
