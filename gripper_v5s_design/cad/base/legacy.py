"""Selected geometric primitives from the local GV3 project. No build side effects."""
from pathlib import Path
import cadquery as cq, math, numpy as np
from OCP.BRep import BRep_Builder
from OCP.BRepTools import BRepTools
from OCP.TopoDS import TopoDS_Shape
BASE=Path(__file__).resolve().parent
DUMMY_STEP=str(next(BASE.parents[2].glob("1.Dummy*/*/4.Model/Dummy V2*/*v2装配体.step")))
class P:
    WRIST_CENTER=(-565.67,16.52,168.48)
    MINI8_OUT_Z6=90.
    J6_TILT_DEG=15.
    RAIL_HOLES_X=(-52.5,-37.5,-22.5,-7.5,7.5,22.5,37.5,52.5)
    RAIL_L,RAIL_W,RAIL_H=120.,7.,4.8
    BLOCK_GAP,BLOCK_L,BLOCK_W,BLOCK_HOLE_X,BLOCK_HOLE_Y=1.5,22.5,17.,8.,12.
    Z_RAIL0,Z_BLOCK_TOP=71.,79.
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def cyl(r, z0, z1, x=0.0, y=0.0):
    return cq.Workplane("XY").circle(r).extrude(z1 - z0).translate((x, y, z0))


def cyl_y(r, y0, y1, x, z):
    """沿 y 轴的圆柱。"""
    return cq.Workplane("XZ").circle(r).extrude(-(y1 - y0)).translate((x, y0, z))


def cone(r_bottom, r_top, z0, z1, x=0.0, y=0.0):
    s = cq.Solid.makeCone(r_bottom, r_top, z1 - z0, cq.Vector(x, y, z0), cq.Vector(0, 0, 1))
    return cq.Workplane("XY").add(s)


def polar(r, deg):
    a = math.radians(deg)
    return r * math.cos(a), r * math.sin(a)


def load_brep(path):
    s = TopoDS_Shape()
    BRepTools.Read_s(s, path, BRep_Builder())
    return cq.Shape.cast(s)


def xform(shape, rows):
    """刚体变换，rows = 3×4。直接用 gp_Trsf（cq.Matrix 对带舍入误差的旋转会报非正交）。"""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
    from OCP.gp import gp_Trsf

    t = gp_Trsf()
    m = [[float(v) for v in r] for r in rows]
    t.SetValues(m[0][0], m[0][1], m[0][2], m[0][3],
                m[1][0], m[1][1], m[1][2], m[1][3],
                m[2][0], m[2][1], m[2][2], m[2][3])
    return cq.Shape.cast(BRepBuilderAPI_Transform(shape.wrapped, t, True).Shape())


def frame_g_in_dummy():
    """G 系 → Dummy 装配体坐标：返回 3×4 矩阵行。"""
    c, s = math.cos(math.radians(P.J6_TILT_DEG)), math.sin(math.radians(P.J6_TILT_DEG))
    z6 = np.array([0.0, -c, -s])
    x6 = np.array([1.0, 0.0, 0.0])
    y6 = np.cross(z6, x6)
    origin = np.array(P.WRIST_CENTER) + P.MINI8_OUT_Z6 * z6
    rot = np.column_stack([x6, y6, z6])
    return [list(rot[i]) + [origin[i]] for i in range(3)]


def invert(rows):
    m = np.array(rows)
    r, t = m[:, :3], m[:, 3]
    ri = r.T
    ti = -ri @ t
    return [list(ri[i]) + [ti[i]] for i in range(3)]


T_DUMMY_G=frame_g_in_dummy()
T_G_DUMMY=invert(T_DUMMY_G)
def rail():
    r = box(-P.RAIL_L / 2, P.RAIL_L / 2, -P.RAIL_W / 2, P.RAIL_W / 2, P.Z_RAIL0, P.Z_RAIL0 + P.RAIL_H)
    for x in P.RAIL_HOLES_X:
        r = r.cut(cyl(1.2, P.Z_RAIL0, P.Z_RAIL0 + P.RAIL_H, x))
        r = r.cut(cyl(2.1, P.Z_RAIL0 + P.RAIL_H - 2.3, P.Z_RAIL0 + P.RAIL_H, x))
    return r


def block(c):
    z0 = P.Z_RAIL0 + P.BLOCK_GAP
    b = box(c - P.BLOCK_L / 2, c + P.BLOCK_L / 2, -P.BLOCK_W / 2, P.BLOCK_W / 2, z0, P.Z_BLOCK_TOP)
    b = b.cut(box(c - P.BLOCK_L / 2, c + P.BLOCK_L / 2, -P.RAIL_W / 2 - 0.2, P.RAIL_W / 2 + 0.2,
                  z0, P.Z_RAIL0 + P.RAIL_H + 0.3))
    for dx in (-P.BLOCK_HOLE_X / 2, P.BLOCK_HOLE_X / 2):
        for dy in (-P.BLOCK_HOLE_Y / 2, P.BLOCK_HOLE_Y / 2):
            b = b.cut(cyl(0.8, P.Z_BLOCK_TOP - 2.5, P.Z_BLOCK_TOP, c + dx, dy))
    return b


# ------------------------------------------------------------------ 自制件
def datum_piece(name):
    return xform(load_brep(str(BASE/(name+'.brep'))),T_G_DUMMY)
