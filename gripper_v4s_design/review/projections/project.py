import cadquery as cq, vtk, math
from pathlib import Path
a=cq.Assembly.load("review/GV4S-module-25.step")
p={n.split('/')[-1]:(s.moved(loc),c.toTuple()[:3] if c else (.68,.74,.8)) for s,n,loc,c in a}
assert len(p)==63
for name,(s,c) in list(p.items())[:21]:
 b=s.BoundingBox()
 print(name,*(round(x,3) for x in (b.xmin,b.xmax,b.ymin,b.ymax,b.zmin,b.zmax)),[round(x,2) for x in c])
win=vtk.vtkRenderWindow();win.SetOffScreenRendering(1);win.SetMultiSamples(4)
ren=vtk.vtkRenderer();win.AddRenderer(ren);ren.SetBackground(1,1,1)
for name,(s,c) in p.items():
 pd=s.toVtkPolyData(.035,.22)
 tri=vtk.vtkTriangleFilter();tri.SetInputData(pd);tri.PassLinesOff();tri.PassVertsOff()
 norm=vtk.vtkPolyDataNormals();norm.SetInputConnection(tri.GetOutputPort());norm.SetFeatureAngle(40)
 mapper=vtk.vtkPolyDataMapper();mapper.SetInputConnection(norm.GetOutputPort());mapper.ScalarVisibilityOff()
 a=vtk.vtkActor();a.SetMapper(mapper);prop=a.GetProperty();prop.SetColor(*c);prop.SetAmbient(.37);prop.SetDiffuse(.63);ren.AddActor(a)
 e=vtk.vtkExtractCellsByType();e.SetInputData(pd);e.AddCellType(vtk.VTK_LINE);e.AddCellType(vtk.VTK_POLY_LINE)
 em=vtk.vtkDataSetMapper();em.SetInputConnection(e.GetOutputPort());em.ScalarVisibilityOff()
 ea=vtk.vtkActor();ea.SetMapper(em);ea.GetProperty().SetColor(.055,.08,.10);ea.GetProperty().SetLineWidth(1.45);ea.GetProperty().SetOpacity(.78);ren.AddActor(ea)
for name,d,u,w,h,k in [('front',(0,-1,0),(0,0,1),140,188,12),('left',(-1,0,0),(0,0,1),74,188,12),('top',(0,0,1),(0,1,0),140,64,12),('iso',(1,-1.6,.90),(0,0,1),190,220,6)]:
 cam=ren.GetActiveCamera();cam.SetFocalPoint(0,0,50);cam.SetPosition(d[0]*450,d[1]*450,50+d[2]*450);cam.SetViewUp(*u);cam.ParallelProjectionOn();cam.SetParallelScale(h*.5)
 win.SetSize(w*k,h*k);ren.ResetCameraClippingRange();win.Render()
 im=vtk.vtkWindowToImageFilter();im.SetInput(win);im.Update()
 wr=vtk.vtkPNGWriter();wr.WriteToMemoryOn();wr.SetInputConnection(im.GetOutputPort());wr.Write();Path(__file__).with_name(name+'.png').write_bytes(bytes(wr.GetResult()))
 print(name,'ok')


