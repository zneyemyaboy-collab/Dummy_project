from build import *
from step_probe import load_xcaf, walk
from OCP.TDF import TDF_LabelSequence
from OCP.TopLoc import TopLoc_Location
def export_into_dummy(parts, out_path, tf):
    """将 GV4S 添加到装配树（保留原有零件名、颜色、层级）。"""
    from OCP.gp import gp_Trsf
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.Quantity import Quantity_Color, Quantity_TOC_RGB
    from OCP.STEPCAFControl import STEPCAFControl_Reader, STEPCAFControl_Writer
    from OCP.STEPControl import STEPControl_AsIs
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDF import TDF_LabelSequence
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopLoc import TopLoc_Location
    from OCP.XCAFDoc import XCAFDoc_ColorGen, XCAFDoc_DocumentTool

    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    reader.SetColorMode(True)
    if reader.ReadFile(old.DUMMY_STEP) != IFSelect_RetDone:
        raise RuntimeError("读不了 Dummy 装配体")
    reader.Transfer(doc)
    stool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ctool = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    roots = TDF_LabelSequence()
    stool.GetFreeShapes(roots)
    root = roots.Value(1)

    asm = stool.NewShape()
    TDataStd_Name.Set_s(asm, TCollection_ExtendedString("GV4S (Review / Servo parallel jaws)"))
    for n, (s, clr) in parts.items():
        lab = stool.AddShape(s.wrapped, False)
        TDataStd_Name.Set_s(lab, TCollection_ExtendedString(n.replace("#", "_")))
        r, g, b = clr
        ctool.SetColor(lab, Quantity_Color(r, g, b, Quantity_TOC_RGB), XCAFDoc_ColorGen)
        comp = stool.AddComponent(asm, lab, TopLoc_Location())
        TDataStd_Name.Set_s(comp, TCollection_ExtendedString(n.replace("#", "_")))
    trsf = gp_Trsf()
    m = tf
    trsf.SetValues(m[0][0], m[0][1], m[0][2], m[0][3],
                   m[1][0], m[1][1], m[1][2], m[1][3],
                   m[2][0], m[2][1], m[2][2], m[2][3])
    comp = stool.AddComponent(root, asm, TopLoc_Location(trsf))
    TDataStd_Name.Set_s(comp, TCollection_ExtendedString("GV4S (Review / Servo parallel jaws)"))
    stool.UpdateAssemblies()

    writer = STEPCAFControl_Writer()
    writer.SetNameMode(True)
    writer.SetColorMode(True)
    writer.Transfer(doc, STEPControl_AsIs)
    if writer.Write(out_path) != IFSelect_RetDone:
        raise RuntimeError("写出失败")

def tf():
 # Recover J6 axis/face to sub-mm precision, using the actual CAD bore.
 j=old.dummy_part_in_g('leaf_Dummy-0003*')
 for f in j.Faces():
  if f.geomType()=='CYLINDER':
   c=f._geomAdaptor().Cylinder()
   if abs(c.Radius()-13.05)<.0001:
    x,y,_=c.Location().Coord();break
 else:raise ValueError('J6 datum not found')
 m=np.array(old.T_DUMMY_G)
 m[:,3]+=m[:,:3]@np.array([x,y,j.BoundingBox().zmax+27.5+SPACER])
 return m.tolist()
def report():
 m,mot,b=actual()
 t=tf()
 path=str(OUT/'Dummy-B-GV4S-review.step')
 parts=grip(25,m)
 export_into_dummy(parts,path,t)
 print('saved',path)
 doc,tool=load_xcaf(path)
 roots=TDF_LabelSequence()
 tool.GetFreeShapes(roots)
 a=[];walk(tool,roots.Value(1),TopLoc_Location(),[],0,a)
 info={'transform':t,'roots':roots.Length(),'original_leafs':0,'new_leafs':0,'candidate_pairs':0,'contacts':[]}
 orig=[];add=[];sc={}
 for names,dep,occ,leaf in a:
  if not leaf:continue
  shape=cq.Shape.cast(occ)
  n='/'.join(names[1:])
  if 'GV4S (Review' in n:
   info['new_leafs']+=1;add.append((n,shape,shape.BoundingBox()))
   clr=next((clr for k,(s,clr) in parts.items() if k in n),alloy)
  else:
   info['original_leafs']+=1;orig.append((n,shape,shape.BoundingBox()))
   clr=onyx if 'Dummy-0' in n or '步进' in n else dark if 'Motor' in n else alloy
   if '谐波' in n or '带轮' in n:clr=ruby
  sc[str(len(sc))]=(shape,clr)
 print('Read back',info)
 assert info['new_leafs']==len(parts)
 for i,s,b in orig:
  for j,v,w in add:
   if min(min(getattr(b,k+'max'),getattr(w,k+'max'))-max(getattr(b,k+'min'),getattr(w,k+'min')) for k in 'xyz')<=.001:continue
   info['candidate_pairs']+=1
   vol=overlap(s,v)
   print(i[-42:],j[-35:],round(vol,6),flush=True)
   if vol>.001:info['contacts'].append([i,j,vol])
 (OUT/'integration.json').write_text(json.dumps(info,indent=2,ensure_ascii=False),encoding='utf8')
 print('integration complete')
 view(sc,'arm.png',(1.1,-.85,.5),(0,0,1),size=(1240,975),zoom=1.24)
 print('arm render complete')
if __name__=='__main__':report()
