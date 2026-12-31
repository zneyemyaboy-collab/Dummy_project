"""STEP 探查工具：读装配树（保留零件名和位姿）、列包围盒、找圆柱面（孔 / 轴）。

用法：
    python tools/step_probe.py tree  <file.step> [--depth N] [--grep 关键字]
    python tools/step_probe.py cyl   <file.step> [--grep 关键字] [--rmin a --rmax b]
"""
from __future__ import annotations

import argparse
import math
import sys

from OCP.Bnd import Bnd_Box
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBndLib import BRepBndLib
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool

sys.stdout.reconfigure(encoding="utf-8")


def load_xcaf(path: str):
    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    reader.SetColorMode(True)
    if reader.ReadFile(path) != IFSelect_RetDone:
        raise RuntimeError(f"读不了 {path}")
    reader.Transfer(doc)
    return doc, XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())


def label_name(label: TDF_Label) -> str:
    attr = TDataStd_Name()
    if label.FindAttribute(TDataStd_Name.GetID_s(), attr):
        return attr.Get().ToExtString()
    return ""


def bbox(shape):
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, box, False, False)
    if box.IsVoid():
        return None
    return box.Get()  # xmin,ymin,zmin,xmax,ymax,zmax


def count(shape, kind) -> int:
    n = 0
    exp = TopExp_Explorer(shape, kind)
    while exp.More():
        n += 1
        exp.Next()
    return n


def walk(tool, label, loc: TopLoc_Location, path, depth, out):
    """深度优先遍历，out 收集 (path, depth, 全局位姿下的 shape, is_leaf)。"""
    name = label_name(label)
    ref = TDF_Label()
    target = label
    if tool.IsReference_s(label):
        tool.GetReferredShape_s(label, ref)
        loc = loc.Multiplied(tool.GetLocation_s(label))
        target = ref
        name = name or label_name(ref)
        ref_name = label_name(ref)
        if ref_name and ref_name != name:
            name = f"{name}<{ref_name}>"
    here = path + [name or "?"]
    comps = TDF_LabelSequence()
    is_asm = tool.IsAssembly_s(target)
    if is_asm:
        tool.GetComponents_s(target, comps, False)
    shape = tool.GetShape_s(target).Moved(loc)
    out.append((here, depth, shape, not is_asm))
    for i in range(1, comps.Length() + 1):
        walk(tool, comps.Value(i), loc, here, depth + 1, out)


def tree(path, max_depth, grep):
    doc, tool = load_xcaf(path)
    roots = TDF_LabelSequence()
    tool.GetFreeShapes(roots)
    items = []
    for i in range(1, roots.Length() + 1):
        walk(tool, roots.Value(i), TopLoc_Location(), [], 0, items)
    for here, depth, shape, leaf in items:
        if depth > max_depth:
            continue
        full = "/".join(here)
        if grep and grep.lower() not in full.lower():
            continue
        b = bbox(shape)
        if b is None:
            continue
        size = (b[3] - b[0], b[4] - b[1], b[5] - b[2])
        ctr = ((b[3] + b[0]) / 2, (b[4] + b[1]) / 2, (b[5] + b[2]) / 2)
        print(
            f"{'  ' * depth}{here[-1]}  [{'零件' if leaf else '装配'} 实体{count(shape, TopAbs_SOLID)}]"
            f"  中心({ctr[0]:.1f},{ctr[1]:.1f},{ctr[2]:.1f}) 尺寸({size[0]:.1f},{size[1]:.1f},{size[2]:.1f})"
        )
    return items


def cylinders(shape, rmin=0.0, rmax=1e9):
    """返回 [(半径, 轴上一点, 轴方向, 面积, 轴向范围长度)]。"""
    found = []
    exp = TopExp_Explorer(shape, TopAbs_FACE)
    while exp.More():
        face = TopoDS.Face_s(exp.Current())
        surf = BRepAdaptor_Surface(face, True)
        if surf.GetType() == GeomAbs_Cylinder:
            cyl = surf.Cylinder()
            r = cyl.Radius()
            if rmin <= r <= rmax:
                ax = cyl.Axis()
                p, d = ax.Location(), ax.Direction()
                v0, v1 = surf.FirstVParameter(), surf.LastVParameter()
                u0, u1 = surf.FirstUParameter(), surf.LastUParameter()
                found.append(
                    dict(
                        r=r,
                        p=(p.X(), p.Y(), p.Z()),
                        d=(d.X(), d.Y(), d.Z()),
                        v=(v0, v1),
                        sweep=math.degrees(u1 - u0),
                    )
                )
        exp.Next()
    return found


def planes(shape):
    found = []
    exp = TopExp_Explorer(shape, TopAbs_FACE)
    while exp.More():
        face = TopoDS.Face_s(exp.Current())
        surf = BRepAdaptor_Surface(face, True)
        if surf.GetType() == GeomAbs_Plane:
            pl = surf.Plane()
            p, d = pl.Location(), pl.Axis().Direction()
            b = bbox(face)
            found.append(dict(p=(p.X(), p.Y(), p.Z()), n=(d.X(), d.Y(), d.Z()), bbox=b))
        exp.Next()
    return found


def cyl_cmd(path, grep, rmin, rmax):
    doc, tool = load_xcaf(path)
    roots = TDF_LabelSequence()
    tool.GetFreeShapes(roots)
    items = []
    for i in range(1, roots.Length() + 1):
        walk(tool, roots.Value(i), TopLoc_Location(), [], 0, items)
    for here, depth, shape, leaf in items:
        full = "/".join(here)
        if not leaf or (grep and grep.lower() not in full.lower()):
            continue
        print("==", full)
        seen = {}
        for c in cylinders(shape, rmin, rmax):
            # 轴上一点投影到与轴垂直的平面后做聚类键
            key = (round(c["r"], 3), tuple(round(abs(x), 3) for x in c["d"]))
            seen.setdefault(key, []).append(c)
        for (r, d), lst in sorted(seen.items()):
            print(f"  r={r:.3f} 轴向≈{d} 共 {len(lst)} 个面")
            for c in lst[:40]:
                print(
                    f"     点({c['p'][0]:.3f},{c['p'][1]:.3f},{c['p'][2]:.3f}) v[{c['v'][0]:.2f},{c['v'][1]:.2f}] 扫角{c['sweep']:.0f}°"
                )


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["tree", "cyl"])
    ap.add_argument("file")
    ap.add_argument("--depth", type=int, default=3)
    ap.add_argument("--grep", default="")
    ap.add_argument("--rmin", type=float, default=0.0)
    ap.add_argument("--rmax", type=float, default=1e9)
    a = ap.parse_args()
    if a.cmd == "tree":
        tree(a.file, a.depth, a.grep)
    else:
        cyl_cmd(a.file, a.grep, a.rmin, a.rmax)
