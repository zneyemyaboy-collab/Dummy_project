from reuse import *
from step_probe import load_xcaf, walk
from OCP.TDF import TDF_LabelSequence
from OCP.TopLoc import TopLoc_Location
def export_into_dummy(parts, out_path, tf,control=None):
    """将 GV5S 添加到装配树（保留原有零件名、颜色、层级）。"""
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

    if control is not None:
        from step_probe import label_name
        from OCP.TDF import TDF_Label
        leafs=[]
        def gather(label, parent):
            h=TDF_Label()
            target=label
            if stool.IsReference_s(label):
                stool.GetReferredShape_s(label,h)
                target=h
            route=parent+'/'+label_name(label)
            if not stool.IsAssembly_s(target):
                leafs.append((label,route))
                return
            children=TDF_LabelSequence()
            stool.GetComponents_s(target,children,False)
            for i in range(children.Length()):gather(children.Value(i+1),route)
        gather(root,'')
        assert len(leafs)==180
        removed=[leafs[j] for j in (131,132,133,134)]
        for _,nm in removed:assert 'J5:' in nm and 'M3-25' in nm,nm
        for label,_ in removed:stool.RemoveComponent(label)
        stool.UpdateAssemblies()
    trsf = gp_Trsf()
    m = tf
    trsf.SetValues(m[0][0], m[0][1], m[0][2], m[0][3],
                   m[1][0], m[1][1], m[1][2], m[1][3],
                   m[2][0], m[2][1], m[2][2], m[2][3])
    assemblies=[('GV5S (Mini8-50 / Parallel)',parts)]
    if control is not None:assemblies.append(('S62 (J5 / Stationary)',control))
    for assembly_name,parts in assemblies:
        asm = stool.NewShape()
        TDataStd_Name.Set_s(asm, TCollection_ExtendedString(assembly_name))
        for n, (s, clr) in parts.items():
            lab = stool.AddShape(s.wrapped, False)
            TDataStd_Name.Set_s(lab, TCollection_ExtendedString(n.replace("#", "_")))
            r, g, b = clr
            ctool.SetColor(lab, Quantity_Color(r, g, b, Quantity_TOC_RGB), XCAFDoc_ColorGen)
            comp = stool.AddComponent(asm, lab, TopLoc_Location())
            TDataStd_Name.Set_s(comp, TCollection_ExtendedString(n.replace("#", "_")))
        comp = stool.AddComponent(root, asm, TopLoc_Location(trsf))
        TDataStd_Name.Set_s(comp, TCollection_ExtendedString(assembly_name))
    stool.UpdateAssemblies()

    writer = STEPCAFControl_Writer()
    writer.SetNameMode(True)
    writer.SetColorMode(True)
    writer.Transfer(doc, STEPControl_AsIs)
    if writer.Write(out_path) != IFSelect_RetDone:
        raise RuntimeError("写出失败")

def tf():
 # Recover J6 axis/face to sub-mm precision, using the actual CAD bore.
 j=old.datum_piece("housing")
 for f in j.Faces():
  if f.geomType()=='CYLINDER':
   c=f._geomAdaptor().Cylinder()
   if abs(c.Radius()-13.05)<.0001:
    x,y,_=c.Location().Coord();break
 else:raise ValueError('J6 datum not found')
 m=np.array(old.T_DUMMY_G)
 m[:,3]+=m[:,:3]@np.array([x,y,j.BoundingBox().zmax+33.1])
 return m.tolist()
