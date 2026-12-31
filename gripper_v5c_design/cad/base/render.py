"""离屏渲染：把若干 (形体, 颜色) 画成 PNG，用来目检装配关系。

    from render import render
    render([(shape, (0.8, 0.8, 0.85)), ...], "out.png", views=["iso", "front"])
"""
from __future__ import annotations

import math

import vtk
from cadquery import Shape
from OCP.TopoDS import TopoDS_Shape

VIEWS = {
    # 名称: (相机方向(从目标指向相机), 上方向)
    "iso": ((1.0, -1.2, 0.8), (0, 0, 1)),
    "iso2": ((-1.0, -1.2, 0.8), (0, 0, 1)),
    "iso3": ((1.0, 1.2, 0.8), (0, 0, 1)),
    "iso4": ((-1.0, 1.2, 0.6), (0, 0, 1)),
    "+x": ((1, 0, 0), (0, 0, 1)),
    "-x": ((-1, 0, 0), (0, 0, 1)),
    "+y": ((0, 1, 0), (0, 0, 1)),
    "-y": ((0, -1, 0), (0, 0, 1)),
    "+z": ((0, 0, 1), (0, 1, 0)),
    "-z": ((0, 0, -1), (0, 1, 0)),
}


def _polydata(shape, tol=0.05, ang=0.3):
    if isinstance(shape, TopoDS_Shape):
        shape = Shape.cast(shape)
    elif hasattr(shape, "val") and not isinstance(shape, Shape):  # Workplane
        shape = shape.val()
    return shape.toVtkPolyData(tol, ang)


def render(items, out, views=("iso",), size=(1100, 850), bg=(1, 1, 1), edges=True, zoom=1.0,
           custom_views=None, focus=None, parallel=True):
    """items: [(shape, (r,g,b)) 或 (shape, (r,g,b), opacity)]。多视图横向拼接成一张图。"""
    ren_win = vtk.vtkRenderWindow()
    ren_win.SetOffScreenRendering(1)
    n = len(views)
    ren_win.SetSize(size[0] * n, size[1])
    datas = []
    for it in items:
        shape, color = it[0], it[1]
        opacity = it[2] if len(it) > 2 else 1.0
        datas.append((_polydata(shape), color, opacity))
    for i, view in enumerate(views):
        ren = vtk.vtkRenderer()
        ren.SetBackground(*bg)
        ren.SetViewport(i / n, 0, (i + 1) / n, 1)
        for pd, color, opacity in datas:
            # 面
            mapper = vtk.vtkPolyDataMapper()
            tri = vtk.vtkTriangleFilter()
            tri.SetInputData(pd)
            tri.PassLinesOff()
            tri.PassVertsOff()
            tri.Update()
            norm = vtk.vtkPolyDataNormals()
            norm.SetInputConnection(tri.GetOutputPort())
            norm.SetFeatureAngle(40)
            norm.Update()
            mapper.SetInputConnection(norm.GetOutputPort())
            mapper.ScalarVisibilityOff()
            actor = vtk.vtkActor()
            actor.SetMapper(mapper)
            actor.GetProperty().SetColor(*color)
            actor.GetProperty().SetOpacity(opacity)
            actor.GetProperty().SetAmbient(0.25)
            actor.GetProperty().SetDiffuse(0.75)
            ren.AddActor(actor)
            if edges:
                ext = vtk.vtkExtractCellsByType()
                ext.SetInputData(pd)
                ext.AddCellType(vtk.VTK_LINE)
                ext.AddCellType(vtk.VTK_POLY_LINE)
                ext.Update()
                em = vtk.vtkDataSetMapper()
                em.SetInputConnection(ext.GetOutputPort())
                em.ScalarVisibilityOff()
                ea = vtk.vtkActor()
                ea.SetMapper(em)
                ea.GetProperty().SetColor(0.1, 0.1, 0.1)
                ea.GetProperty().SetLineWidth(1.0)
                ea.GetProperty().SetOpacity(min(1.0, opacity + 0.3))
                ren.AddActor(ea)
        d, up = (custom_views or {}).get(view) or VIEWS[view]
        cam = ren.GetActiveCamera()
        ren.ResetCamera()
        fp = focus or cam.GetFocalPoint()
        dist = cam.GetDistance()
        ln = math.sqrt(sum(x * x for x in d))
        cam.SetFocalPoint(*fp)
        cam.SetPosition(*(fp[k] + d[k] / ln * dist for k in range(3)))
        cam.SetViewUp(*up)
        if parallel:
            cam.ParallelProjectionOn()
        ren.ResetCamera()
        if focus:
            cam.SetFocalPoint(*focus)
        cam.Zoom(zoom)
        ren.ResetCameraClippingRange()
        ren_win.AddRenderer(ren)
    ren_win.Render()
    w2i = vtk.vtkWindowToImageFilter()
    w2i.SetInput(ren_win)
    w2i.Update()
    writer = vtk.vtkPNGWriter()
    writer.SetFileName(out)
    writer.SetInputConnection(w2i.GetOutputPort())
    writer.Write()
    return out
