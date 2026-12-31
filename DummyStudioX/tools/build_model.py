"""将 Dummy V2B 的本地 CAD、URDF 及 SRDF 导出为 Studio 的只读资源。"""
from pathlib import Path
import os
os.environ["OPENBLAS_NUM_THREADS"] = "1"
import gzip
import hashlib
import json
import math
import sys
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation
import trimesh

PROJECT = Path(__file__).resolve().parents[1]
ROOT = PROJECT.parent
CAD = ROOT / "K230_Dummy_USB/workbench/assets/dummy_v2b"
DESCRIPTION = ROOT / "ros2_ws/src/dummy_description"
URDF = DESCRIPTION / "urdf/dummy_v2b_k230.urdf"
SRDF = ROOT / "ros2_ws/src/dummy_moveit_config/config/dummy_v2_k230.srdf"
OUT = PROJECT / "dummy_studio/assets"
sys.path.insert(0, str(ROOT / "K230_Dummy_USB/workbench"))
import gripper_model as grip

def vec(s):
    return np.array([float(v) for v in s.split()])

def transform(node):
    m = np.eye(4)
    t = node.find("origin")
    if t is not None:
        m[:3, :3] = Rotation.from_euler("xyz", vec(t.get("rpy", "0 0 0"))).as_matrix()
        m[:3, 3] = vec(t.get("xyz", "0 0 0")) * 1000.
    return m

def digest(path):
    return hashlib.sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest()

def main():
    OUT.mkdir(parents=True, exist_ok=True)
    xml = ET.parse(URDF)
    srdf = ET.parse(SRDF)
    cad = json.loads((CAD / "manifest.json").read_text("utf-8"))
    model = dict(name="Dummy V2B", units="mm", urdf=digest(URDF), srdf=digest(SRDF),
                 joints=[], limits=[], presets={}, parts=[], collisions=[], skip=[])
    for j in xml.findall("joint"):
        name = j.get("name")
        active = j.get("type") == "revolute"
        if active:
            assert j.find("axis").get("xyz") == "0 0 1"
            assert name == f"j{1+len(model['limits'])}"
            model["limits"].append([round(math.degrees(float(j.find("limit").get(field))), 4)
                                    for field in ("lower", "upper")])
        model["joints"].append(dict(name=name, index=int(name[1:])-1 if active else -1,
                                    parent=j.find("parent").get("link"), child=j.find("child").get("link"),
                                    origin=transform(j).round(12).reshape(-1).tolist()))
    for item in srdf.findall("group_state"):
        model["presets"][item.get("name")] = [round(math.degrees(float(item.find(f"joint[@name='j{i}']").get("value"))), 5) for i in range(1,7)]
    model["skip"] = [[d.get("link1"),d.get("link2")] for d in srdf.findall("disable_collisions")]
    packed = bytearray()
    hulls = {}
    def part(mesh, link, shade, name, matrix=None, motion="", side=0):
        if matrix is None:
            matrix = np.eye(4)
        xyz = (np.asarray(mesh.vertices) * 1000.) @ matrix[:3,:3].T + matrix[:3,3]
        normals = np.asarray(mesh.vertex_normals) @ matrix[:3,:3].T
        assert np.isfinite(xyz).all() and np.isfinite(normals).all() and np.max(abs(xyz)) < 327.66
        coord = np.rint(xyz * 100.).astype("<i2")
        normal = np.rint(np.clip(normals,-1.,1.)*127).astype("i1")
        face = np.asarray(mesh.faces, dtype="<u2" if len(xyz) < 65536 else "<u4")
        assert int(np.max(mesh.faces)) < len(xyz)
        def payload(buf):
            while len(packed) % 4:
                packed.append(0)
            offset = len(packed)
            packed.extend(buf.tobytes())
            return offset
        model["parts"].append(dict(link=link, name=name, shade=shade, v=len(xyz), faces=len(face),
                                   xyz=payload(coord), normal=payload(normal), index=payload(face),
                                   motion=motion, side=side))
    for visual in cad["visuals"]:
        f = CAD / visual["file"]
        mesh = trimesh.load_mesh(f, process=False)
        idx = visual["link"]
        shade = visual["material"]
        if shade == "plastic":
            shade = "red"
        if shade == "metal" and "reducer" in visual["categories"]:
            shade = "silver"
        if shade == "motor" and visual["rgba"][0] > .8:
            shade = "white"
        part(mesh, f"link{idx}" if idx else "base", shade, f.stem)
        # 拖动与播放使用单独的轻量网格。静止时自动恢复带原始法线的 CAD。
        if len(mesh.faces)>2600:
            ref=model["parts"][-1]
            compact=trimesh.Trimesh(vertices=mesh.vertices.copy(),faces=mesh.faces.copy(),process=False)
            compact.merge_vertices(merge_norm=True)
            compact=compact.simplify_quadric_decimation(face_count=max(1100,int(len(mesh.faces)*.115)))
            compact=trimesh.graph.smooth_shade(compact,angle=math.radians(38))
            part(compact, ref["link"], shade, f.stem)
            ref["lod"]=model["parts"].pop()
    for link in xml.findall("link"):
        name = link.get("name")
        for vis in link.findall("visual"):
            geo = list(vis.find("geometry"))[0]
            if geo.tag == "mesh":
                fn = geo.get("filename").split("package://dummy_description/")[1]
                if "camera/" not in fn:
                    continue
                mesh = trimesh.load_mesh(DESCRIPTION/fn)
                mesh = trimesh.graph.smooth_shade(mesh, angle=math.radians(30))
                shade = Path(fn).stem.removeprefix("camera_")
                part(mesh, name, shade, Path(fn).stem, transform(vis))
            elif geo.tag == "cylinder":
                part(trimesh.creation.cylinder(radius=float(geo.get("radius")),height=float(geo.get("length")),sections=48),
                     name,"gold","flange",transform(vis))
        for i,coll in enumerate(link.findall("collision")):
            geom = list(coll.find("geometry"))[0]
            if geom.tag == "mesh":
                path = DESCRIPTION / geom.get("filename").split("package://dummy_description/")[1]
                corners = trimesh.load_mesh(path).vertices * vec(geom.get("scale","1 1 1")) * 1000.
                corners = corners[ConvexHull(corners).vertices]
            else:
                assert geom.tag == "box"
                corners = trimesh.creation.box(extents=vec(geom.get("size"))*1000.).vertices
            t = transform(coll)
            key = f"{name}_{i}"
            hulls[key] = (corners @ t[:3,:3].T + t[:3,3]).round(6)
            model["collisions"].append(dict(key=key,link=name))
    for name,mesh,shade in grip.static_parts():
        part(mesh, "tcp", shade, name)
    for side in (-1,1):
        for i in range(2):
            part(grip.link_part(i), "tcp", "pla", f"bar_{side}_{i}", motion=f"bar{i}",side=side)
        for name,mesh,shade in grip.finger_parts(side):
            part(mesh, "tcp", shade, f"{name}_{side}", motion="finger",side=side)
    model["bytes"] = len(packed)
    model["grip"] = dict(pivots=grip.PIVOTS_MM, length=grip.LINK_LENGTH_MM, standard=2*grip.CLOSED_HALF_GAP_MM)
    (OUT/"arm.bin.gz").write_bytes(gzip.compress(bytes(packed), compresslevel=6, mtime=0))
    np.savez_compressed(OUT/"hulls.npz", **hulls)
    (OUT/"model.json").write_text(json.dumps(model, ensure_ascii=False, separators=(",",":")), encoding="utf8")
    print("visual parts",len(model["parts"]),"faces",sum(p["faces"] for p in model["parts"]),
          "hulls",len(hulls),"vertices",sum(len(a) for a in hulls.values()),"MiB",round((OUT/"arm.bin.gz").stat().st_size/2**20,2))
    print(model["limits"],model["presets"])
if __name__ == "__main__":
    main()
