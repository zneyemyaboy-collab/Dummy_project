"""Render metric orthographic projections from re-imported deliverable STEP, not perspective screenshots."""
from pathlib import Path
import sys,math,json
import vtk
import cadquery as cq
base=Path(__file__).resolve().parents[1]
f=base/'output'/'GV5-hand-33.step'
out=base/'output/views'
p={}
for shape,name,loc,col in cq.Assembly.load(str(f)):
 n=name.split('/')[-1]
 p[n]=(shape.moved(loc),col.toTuple()[:3] if col else (.42,.52,.58))
assert len(p)==180
def setup(poses):
 win=vtk.vtkRenderWindow();win.SetOffScreenRendering(1);win.SetMultiSamples(4)
 ren=vtk.vtkRenderer();ren.SetBackground(1,1,1);win.AddRenderer(ren)
 for shape,col in poses:
  mesh=shape.toVtkPolyData(.03,.2)
  tri=vtk.vtkTriangleFilter();tri.SetInputData(mesh);tri.PassLinesOff();tri.PassVertsOff()
  norm=vtk.vtkPolyDataNormals();norm.SetInputConnection(tri.GetOutputPort());norm.SetFeatureAngle(40)
  mapper=vtk.vtkPolyDataMapper();mapper.SetInputConnection(norm.GetOutputPort());mapper.ScalarVisibilityOff()
  a=vtk.vtkActor();a.SetMapper(mapper);prop=a.GetProperty();prop.SetColor(*col);prop.SetAmbient(.38);prop.SetDiffuse(.62);ren.AddActor(a)
  ext=vtk.vtkExtractCellsByType();ext.SetInputData(mesh);ext.AddCellType(vtk.VTK_LINE);ext.AddCellType(vtk.VTK_POLY_LINE)
  em=vtk.vtkDataSetMapper();em.SetInputConnection(ext.GetOutputPort());em.ScalarVisibilityOff()
  ea=vtk.vtkActor();ea.SetMapper(em);ea.GetProperty().SetColor(.055,.08,.10);ea.GetProperty().SetLineWidth(1.35);ea.GetProperty().SetOpacity(.68);ren.AddActor(ea)
 def view(name,d,up,w,h,center,res):
  a=ren.GetActiveCamera();a.SetFocalPoint(*center);a.SetPosition(*[center[i]+500*d[i] for i in range(3)]);a.SetViewUp(*up);a.ParallelProjectionOn();a.SetParallelScale(.5*h)
  win.SetSize(round(w*res),round(h*res));ren.ResetCameraClippingRange();win.Render()
  im=vtk.vtkWindowToImageFilter();im.SetInput(win);im.Update()
  wr=vtk.vtkPNGWriter();wr.WriteToMemoryOn();wr.SetInputConnection(im.GetOutputPort());wr.Write()
  (out/(name+'.png')).write_bytes(bytes(wr.GetResult()))
  print(name,flush=True)
 return view
v=setup(p.values())
v('front',(0,-1,0),(0,0,1),138,168,(0,0,65),11)
v('left',(-1,0,0),(0,0,1),78,168,(0,-5.75,65),11)
v('top',(0,0,1),(0,1,0),138,78,(0,-5.75,65),11)
v('back',(0,1,0),(0,0,1),138,168,(0,0,65),9)
for n,views in [('hub',[('hub-end',(0,0,-1),(0,1,0),66,40,(0,0,0)),('hub-side',(1,0,0),(0,0,1),42,22,(0,0,-3.5))]),
 ('crank',[('crank',(0,0,1),(0,1,0),30,55,(0,0,53.5))]),
 ('cup',[('cup',(0,-1,0),(0,0,1),17,17,(0,0,58.7)),('cup-top',(0,0,1),(0,1,0),17,17,(0,0,58.7))])]:
 key={'hub':'01-DirectHub','crank':'05-Rocker','cup':'06-Cup'}[n]
 v=setup([p[key]])
 for params in views:v(*params,24 if n!='cup' else 52)
v=setup([p['REF-Servo']])
v('servo-mg',(0,-1,0),(0,0,1),62,50,(-10.3,0,28),18)
v('servo-mg-top',(0,0,1),(0,1,0),62,26,(-10.3,0,28),18)
