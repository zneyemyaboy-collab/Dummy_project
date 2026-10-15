"""把完整装配体 STEP 转成挂在固件运动链上的分连杆网格（含电机、减速器、带轮等）。

ROS 描述包的 7 个 STL 只有外壳件，电机、谐波减速器这些外购件不在里面。这里直接
读取仓库里的完整装配体 STEP，按 STEP 自带的子装配体（Base / Joint1 / ... / Joint6）
把零件分配到连杆，换算到固件 Base 坐标系、再换算到各连杆坐标系，按颜色合并并减面。

两套设计在运动学上都与固件一致（J2 肩高 109 mm、上臂 146、肘偏 52、前臂 115、
腕到 TCP 72 mm），只是外观与传动件不同；``tests/test_workbench_model.py`` 校验
各减速器中心落在固件关节轴上。

用法：python -m workbench.cad_build [--design dummy_v2b|dummy_v164|all] [--force]
需要 cascadio（OpenCASCADE）与 fast-simplification；生成结果缓存在 workbench/assets/。
"""

from __future__ import annotations

import argparse
import collections
import hashlib
import json
import math
import re
import shutil
import tempfile
from pathlib import Path

import numpy as np

from workbench import robot_model


ROOT = Path(__file__).resolve().parents[1]
PROJECT = ROOT.parent
ASSETS = Path(__file__).resolve().parent / "assets"
SCHEMA_VERSION = 4   # 4：细分 0.2 rad、顶点聚类后减面、PBR 材质分类、幽灵臂低精度网格
SMOOTH_ANGLE_DEG = 30.0

DESIGNS = {
    "dummy_v2b": {
        "title": "V2 视频款（Dummy-B）",
        # 用户 2026-10-14 要求：V2 视频款采用稚晖君原版的外观配色。
        "palette": "zhihui",
        "step": PROJECT / "1.Dummy V2任同学整理" / "1.Dummy V2任同学整理" / "4.Model" /
                "Dummy V2 版本 视频款" / "Dummy-B v2装配体.step",
        # 装配体处于 resting：J1 轴在装配 (x=-565, y=35)，手臂朝装配 -Y 伸出。
        "assembly_joints_deg": (0.0, -75.0, 180.0, 0.0, 0.0, 0.0),
        "rotation_z_deg": 90.0,
        "translation_mm": (35.0, 565.0, -1.0),
        "groups": {"BASE": 0, "J1": 1, "J2&J3": 2, "J4": 3, "J5": 4, "J6": 5},
        # J6 电机直驱，STEP 中没有独立的输出法兰件。
        "flange_split_mm": None,
    },
    "dummy_v164": {
        "title": "稚晖君原版（Dummy v164）",
        "step": PROJECT / "稚晖君版本" / "Dummy-Robot-main" / "4.Model" / "Dummy v164.step",
        # 装配体处于 (0,0,90,0,0,0)：上臂竖直、前臂沿装配 +Y 水平，J1 轴在原点。
        "assembly_joints_deg": (0.0, 0.0, 90.0, 0.0, 0.0, 0.0),
        "rotation_z_deg": -90.0,
        "translation_mm": (0.0, 0.0, 0.0),
        # “=>[0:1:1:496]” 是贴着前臂的长条件（J5 同步带一侧），随前臂运动。
        "groups": {"Base": 0, "底板": 0, "控制器": 0, "Joint1": 1, "Joint2 & Joint3": 2,
                   "Joint4": 3, "Joint5": 4, "Joint6": 5, "=>[0:1:1:496]": 4},
        # PK513 输出法兰圆盘位于腕心沿工具轴约 70 mm 处。
        "flange_split_mm": 69.7,
    },
}
FASTENER_RE = re.compile(r"(螺钉|螺丝|螺母|垫片|垫圈|弹垫|平垫|\bnuts?\b|washer|screw|"
                         r"\bM[2-5]\s*[x×\-]\s*\d+|\bM[2-5]-N\b)", re.IGNORECASE)
CATEGORY_RULES = (
    ("reducer", re.compile(r"(CSF|减速|minif|min8|harmonic)", re.IGNORECASE)),
    ("motor", re.compile(r"(motor|电机|nema|PK513|CRK543|步进)", re.IGNORECASE)),
    ("pulley", re.compile(r"(pulley|同步|GT2|2GT|GT-|belt|MXL)", re.IGNORECASE)),
    ("electronics", re.compile(r"(PCB|JACK|button|SH03|SHXX|switch|LED)", re.IGNORECASE)),
)
MIN_PART_EXTENT_MM = 3.0
FACE_BUDGET = 260_000         # 实际臂（高精度）
GHOST_FACE_BUDGET = 60_000    # 幽灵臂（按连杆合并的单色半透明网格）
# STEP 曲面细分：弦高 0.05 mm、角度 0.2 rad（约 11°）。原 0.5 rad 时圆柱面只有十几个面，
# 电机、减速器的圆周明显有棱。细分后再按预算减面，曲面上的面数比平面多。
TESSELLATION_LINEAR_MM = 0.05
TESSELLATION_ANGULAR_RAD = 0.2
CLUSTER_CELL_M = 0.0003        # 实际臂：0.3 mm 顶点聚类（显示尺度下不可见）
GHOST_CLUSTER_CELL_M = 0.0006  # 幽灵臂：0.6 mm
# PBR 材质（metallic, roughness）。颜色仍来自 STEP 或配色方案，这里只决定质感。
MATERIALS = {
    "metal": (0.85, 0.30),         # 谐波减速器、带轮、金属轴/板
    "motor": (0.55, 0.42),         # 步进电机外壳（喷涂/阳极氧化）
    "pcb": (0.05, 0.60),
    "plastic": (0.00, 0.52),       # 3D 打印/注塑外壳
    "plastic_dark": (0.00, 0.62),  # 黑色侧盖
}


def material_of(category, rgba):
    if category in ("reducer", "pulley"):
        return "metal"
    if category == "motor":
        return "motor"
    if category == "electronics":
        return "pcb"
    red, green, blue = rgba[:3]
    if max(red, green, blue) < 40:
        return "plastic_dark"
    # 结构件里的中性灰（STEP 中 90/122 灰）是铝件或金属轴，其余是打印外壳。
    if abs(red - green) < 12 and abs(green - blue) < 12 and 70 <= red <= 170:
        return "metal"
    return "plastic"


def repair_name(name):
    """STEP 里的 GBK 名称被当作 Latin-1 读入，这里还原成中文。"""
    for codec in ("latin-1", "cp1252"):
        try:
            return name.encode(codec).decode("gbk")
        except (UnicodeEncodeError, UnicodeDecodeError):
            continue
    return name


def category_of(name):
    for category, pattern in CATEGORY_RULES:
        if pattern.search(name):
            return category
    return "structure"


def _rz(degrees):
    c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def _color(mesh):
    visual = mesh.visual
    material = getattr(visual, "material", None)
    for attribute in ("baseColorFactor", "main_color"):
        value = getattr(material, attribute, None)
        if value is not None:
            return tuple(int(v) for v in np.asarray(value)[:4]) + (255,) * (4 - len(value[:4]))
    try:
        return tuple(int(v) for v in visual.face_colors[0][:4])
    except Exception:
        return (200, 200, 200, 255)


def _step_to_scene(step_path):
    """OpenCASCADE 不认非 ASCII 路径：先复制到临时 ASCII 路径再转换。"""
    import cascadio
    import trimesh

    with tempfile.TemporaryDirectory(prefix="dummy_cad_") as folder:
        source = Path(folder) / "assembly.step"
        target = Path(folder) / "assembly.glb"
        shutil.copyfile(step_path, source)
        code = cascadio.step_to_glb(str(source), str(target),
                                    tol_linear=TESSELLATION_LINEAR_MM,
                                    tol_angular=TESSELLATION_ANGULAR_RAD,
                                    merge_primitives=True, use_parallel=True)
        if code != 0 or not target.is_file():
            raise RuntimeError("STEP 转换失败：%s" % step_path)
        return trimesh.load(str(target))


def collect_parts(design):
    """返回 [(连杆号, 零件名, 类别, rgba, Base 下顶点 mm, 面)]，以及被丢弃的统计。"""
    import trimesh

    scene = _step_to_scene(design["step"])
    parents = scene.graph.transforms.parents
    children = collections.defaultdict(list)
    for child, parent in parents.items():
        children[parent].append(child)
    geometry_nodes = set(scene.graph.nodes_geometry)
    (root,) = children[scene.graph.base_frame]
    rotation = _rz(design["rotation_z_deg"])
    translation = np.asarray(design["translation_mm"], float)

    def leaves(node):
        found = [node] if node in geometry_nodes else []
        for child in children[node]:
            found += leaves(child)
        return found

    groups = {}
    for top in children[root]:
        # 去掉 STEP 实例后缀 “:1”；“=>[0:1:1:496]” 这类名称本身含冒号，不能直接 split。
        label = re.sub(r":\d+$", "", repair_name(top)).strip()
        link = next((index for key, index in design["groups"].items()
                     if label == key or label.startswith(key + "-") or label.startswith(key)),
                    None)
        groups[top] = (label, link)

    parts, dropped = [], collections.Counter()
    for top, (label, link) in groups.items():
        for node in leaves(top):
            name = repair_name(node)
            if link is None:
                dropped["未映射子装配体:" + label] += 1
                continue
            if FASTENER_RE.search(name) or FASTENER_RE.search(label):
                dropped["紧固件"] += 1
                continue
            transform, geometry = scene.graph[node]
            mesh = scene.geometry[geometry]
            vertices = trimesh.transform_points(mesh.vertices, transform) * 1000.0
            extent = vertices.max(0) - vertices.min(0)
            if extent.max() < MIN_PART_EXTENT_MM:
                dropped["微小零件"] += 1
                continue
            base = vertices @ rotation.T + translation
            parts.append({"link": link, "name": name, "group": label,
                          "category": category_of(name + " " + label),
                          "rgba": _color(mesh), "vertices": base,
                          "faces": np.asarray(mesh.faces)})
    return parts, dropped


# 稚晖君原版（Dummy v164 STEP）里各类零件的颜色。
ZHIHUI_COLORS = {
    "shell": (159, 5, 5, 255),        # 红色主体外壳
    "trim": (8, 8, 8, 255),           # 黑色 3D 打印侧盖/端盖
    "base": (122, 122, 122, 255),     # 灰色底座
    "reducer": (152, 152, 152, 255),  # CSF 谐波减速器
    "pulley": (108, 104, 104, 255),   # MXL 同步带轮
}


def zhihui_color(part):
    """按零件类别与原色映射到稚晖君原版配色；电机和电子件保留原色。"""
    category, rgba = part["category"], part["rgba"]
    if category in ("reducer", "pulley"):
        return ZHIHUI_COLORS[category]
    if category in ("motor", "electronics"):
        return rgba
    red, green, blue = rgba[:3]
    dark = max(red, green, blue) < 60
    if part["link"] == 0:
        return rgba if dark else ZHIHUI_COLORS["base"]
    if red > 150 and blue < 90 and red - blue > 80:      # 橙色主体外壳
        return ZHIHUI_COLORS["shell"]
    if min(red, green, blue) > 190:                       # 白色侧盖、端盖
        return ZHIHUI_COLORS["trim"]
    return rgba


PALETTES = {"cad": lambda part: part["rgba"], "zhihui": zhihui_color}


def _quantize(rgba, step=40):
    """合并相近颜色（主控板上几十种元件色），减少每台机械臂的网格节点数。"""
    return tuple(min(255, int(round(c / float(step)) * step)) for c in rgba[:3]) + (255,)


def _split_flange(parts, design, frames):
    split = design["flange_split_mm"]
    if split is None:
        return
    wrist = frames[4][:3, 3]                      # 腕心（J5 轴与 J6 轴交点）
    axis = frames[6][:3, 3] - wrist
    axis /= np.linalg.norm(axis)
    for part in parts:
        if part["link"] == 5:
            centroid = part["vertices"].mean(0)
            if float(np.dot(centroid - wrist, axis)) >= split:
                part["link"] = 6


def _simplify(vertices, faces, target_faces):
    if len(faces) <= target_faces:
        return vertices, faces
    import fast_simplification

    reduction = 1.0 - target_faces / float(len(faces))
    points, triangles = fast_simplification.simplify(
        vertices.astype(np.float32), faces.astype(np.int32), target_reduction=reduction)
    return np.asarray(points, float), np.asarray(triangles, np.int64)


def _vertex_cluster(vertices, faces, cell):
    """栅格顶点聚类：同一 ``cell`` 立方格内的顶点合并为其均值，删去退化/重复三角形。

    减速器和带轮的齿形、端盖细节在 STEP 细分后有上千条未焊合的开放边，二次误差
    减面（fast-simplification / pyfqmr）在这些地方会停在预算的 2～5 倍。先按亚毫米
    栅格聚类消除这些微小特征，再减面就能准确达到预算。
    """
    keys = np.floor(vertices / cell).astype(np.int64)
    unique, inverse = np.unique(keys, axis=0, return_inverse=True)
    inverse = inverse.ravel()
    counts = np.bincount(inverse, minlength=len(unique)).astype(float)
    centers = np.stack([np.bincount(inverse, weights=vertices[:, axis], minlength=len(unique))
                        for axis in range(3)], axis=1) / counts[:, None]
    mapped = inverse[faces]
    keep = ((mapped[:, 0] != mapped[:, 1]) & (mapped[:, 1] != mapped[:, 2]) &
            (mapped[:, 0] != mapped[:, 2]))
    mapped = mapped[keep]
    _, first = np.unique(np.sort(mapped, axis=1), axis=0, return_index=True)
    return centers, mapped[np.sort(first)]


def _link_mesh(members, link, frames, budget, total_faces, cell_m=CLUSTER_CELL_M):
    """把同一连杆的若干零件合并到连杆坐标系（米），按预算减面并按折角平滑着色。"""
    import trimesh

    inverse = np.eye(4) if link == 0 else np.linalg.inv(frames[link - 1])
    vertex_blocks, face_blocks, offset = [], [], 0
    for part in members:
        local = trimesh.transform_points(part["vertices"], inverse)
        vertex_blocks.append(local)
        face_blocks.append(part["faces"] + offset)
        offset += len(local)
    vertices, faces = _vertex_cluster(np.vstack(vertex_blocks) / 1000.0,
                                      np.vstack(face_blocks), cell_m)
    merged = trimesh.Trimesh(vertices, faces, process=True)
    merged.update_faces(merged.nondegenerate_faces())
    # 按各组原始面数分配预算（聚类已削掉一部分面，用聚类后的面数会整体低估）。
    raw_faces = sum(len(part["faces"]) for part in members)
    share = max(200, int(budget * raw_faces / float(total_faces)))
    vertices, faces = _simplify(merged.vertices, merged.faces, share)
    mesh = trimesh.Trimesh(vertices, faces, process=True)
    mesh.update_faces(mesh.nondegenerate_faces())
    # 按折角拆开锐边处的顶点：平面保持平整、圆柱面保持光滑，避免法线被平均
    # 后出现的暗色杂纹；导出时带上法线，加载时这些顶点就不会再被合并。
    return trimesh.graph.smooth_shade(mesh, angle=np.radians(SMOOTH_ANGLE_DEG))


def reducer_axis_errors(parts, design):
    """各减速器零件中心到最近固件关节轴的线距（mm），用于验收配准。"""
    frames = robot_model.link_frames_mm(design["assembly_joints_deg"])
    # 关节 i+1 绕 frames[i] 的 z 轴转动，轴线过 frames[i] 原点。
    axes = [frames[index][:3, 3] for index in range(6)]
    directions = [frames[index][:3, 2] for index in range(6)]
    rows = []
    for part in parts:
        if part["category"] != "reducer":
            continue
        center = (part["vertices"].min(0) + part["vertices"].max(0)) / 2.0
        best = min(range(6), key=lambda i: _line_distance(center, axes[i], directions[i]))
        rows.append({"part": part["name"][:40], "joint": best + 1,
                     "line_distance_mm": round(_line_distance(center, axes[best],
                                                              directions[best]), 2)})
    return rows


def _line_distance(point, origin, direction):
    offset = point - origin
    return float(np.linalg.norm(offset - np.dot(offset, direction) * direction))


def build(key, *, force=False, budget=FACE_BUDGET):
    import trimesh

    design = DESIGNS[key]
    out_dir = ASSETS / key
    manifest_path = out_dir / "manifest.json"
    step_hash = _sha256(design["step"])
    palette = design.get("palette", "cad")
    if manifest_path.is_file() and not force:
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        if (manifest.get("step_sha256") == step_hash and
                manifest.get("schema_version") == SCHEMA_VERSION and
                manifest.get("palette", "cad") == palette):
            return manifest
    parts, dropped = collect_parts(design)
    frames = robot_model.link_frames_mm(design["assembly_joints_deg"])
    _split_flange(parts, design, frames)
    reducer_rows = reducer_axis_errors(parts, design)

    buckets = collections.defaultdict(list)
    for part in parts:
        color = _quantize(PALETTES[palette](part))
        buckets[(part["link"], color, material_of(part["category"], color))].append(part)
    total_faces = sum(len(part["faces"]) for part in parts)
    if out_dir.exists():
        shutil.rmtree(out_dir)
    out_dir.mkdir(parents=True)
    visuals = []
    for index, ((link, rgba, material), members) in enumerate(sorted(buckets.items())):
        mesh = _link_mesh(members, link, frames, budget, total_faces)
        filename = "link%d_%02d.ply" % (link, index)
        mesh.export(out_dir / filename, vertex_normal=True)
        metallic, roughness = MATERIALS[material]
        categories = collections.Counter(part["category"] for part in members)
        visuals.append({"link": link, "file": filename,
                        "rgba": [round(c / 255.0, 4) for c in rgba],
                        "material": material, "metallic": metallic, "roughness": roughness,
                        "faces": int(len(mesh.faces)), "parts": len(members),
                        "categories": dict(categories)})
    # 幽灵臂：每根连杆一个单色网格，低面数，半透明显示时不需要分色。
    ghost_visuals = []
    for link in sorted({part["link"] for part in parts}):
        members = [part for part in parts if part["link"] == link]
        mesh = _link_mesh(members, link, frames, GHOST_FACE_BUDGET, total_faces,
                          cell_m=GHOST_CLUSTER_CELL_M)
        filename = "ghost_link%d.ply" % link
        mesh.export(out_dir / filename, vertex_normal=True)
        ghost_visuals.append({"link": link, "file": filename, "faces": int(len(mesh.faces))})
    manifest = {
        "schema_version": SCHEMA_VERSION,
        "design": key, "title": design["title"] + (" · 稚晖君配色" if palette == "zhihui" else ""),
        "palette": palette,
        "step": str(design["step"].relative_to(PROJECT)), "step_sha256": step_hash,
        "assembly_joints_deg": list(design["assembly_joints_deg"]),
        "rotation_z_deg": design["rotation_z_deg"],
        "translation_mm": list(design["translation_mm"]),
        "parts_kept": len(parts), "parts_dropped": dict(dropped),
        "faces_before": int(total_faces),
        "faces_after": int(sum(v["faces"] for v in visuals)),
        "tessellation": {"linear_mm": TESSELLATION_LINEAR_MM,
                         "angular_rad": TESSELLATION_ANGULAR_RAD,
                         "smooth_angle_deg": SMOOTH_ANGLE_DEG},
        "reducer_axis_check": reducer_rows,
        "visuals": visuals,
        "ghost_visuals": ghost_visuals,
        "ghost_faces": int(sum(v["faces"] for v in ghost_visuals)),
    }
    manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=1),
                             encoding="utf-8")
    return manifest


def available_designs():
    """已生成资产的外观（键 → 标题）。"""
    result = {}
    for key, design in DESIGNS.items():
        if (ASSETS / key / "manifest.json").is_file():
            result[key] = design["title"]
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description="由装配体 STEP 生成工作台网格")
    parser.add_argument("--design", default="all", choices=("all",) + tuple(DESIGNS))
    parser.add_argument("--force", action="store_true")
    args = parser.parse_args(argv)
    keys = tuple(DESIGNS) if args.design == "all" else (args.design,)
    for key in keys:
        manifest = build(key, force=args.force)
        worst = max((row["line_distance_mm"] for row in manifest["reducer_axis_check"]),
                    default=float("nan"))
        print("%s：保留零件 %d，丢弃 %s，三角面 %d → %d，减速器离轴最大 %.2f mm" % (
            manifest["title"], manifest["parts_kept"], manifest["parts_dropped"],
            manifest["faces_before"], manifest["faces_after"], worst))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
