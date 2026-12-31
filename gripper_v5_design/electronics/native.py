"""Write two independent EPRO2 design archives per the installed v3 format.
Symbol / footprint / device relationships are explicit. No online libraries required.
"""
from schematic import *
from verify import loaded,layer_planes,topology
from pathlib import Path
from copy import deepcopy
from shapely.geometry import Point,Polygon
from shapely.geometry.polygon import orient
from layout_check import padshape,rect
import zipfile,hashlib,time
fmt=json.loads((BASE/'electronics/stack-template.json').read_text(encoding='utf8'))
version='3.2.149.88089769'
def small(x):return json.dumps(x,separators=(',',':'),ensure_ascii=False)
def uid(a,n=16):return hashlib.sha256(('GV5-R1c-'+a).encode()).hexdigest()[:n]
def mil(x):return round(x/.0254,5)
def XY(x,y):return mil(x),mil(-y)
def vecpath(pts):
 v=[k for x,y in pts for k in XY(x,y)]
 return v[:2]+['L']+v[2:]
def uv(b,u):return uid(b.tag+'-'+u.ref)
def sid(b,u):return uid(b.tag+'-sym-'+u.ref)
def did(b,u):return uid(b.tag+'-device-'+u.ref,24)
def package_name(b,u):return u.pkg+('-DNP' if 'DNP' in u.val else '')
def fid(b,u):return uid(b.tag+'-package-'+package_name(b,u))
def attrs(b,u):
 return {'Name':u.val,'Unique ID':uv(b,u),'Value':u.val,'Description':u.notes}
class Doc:
 def __init__(self,t,k):
  self.t=t;self.k=k;self.s=[]
 def a(self,t,rec,i=None):
  if i is None:i='ie'+str(len(self.s)+1)
  self.s.append((dict(type=t,ticket=len(self.s)+1,id=i),rec));return i
 def meta(self,**kw):return self.a('META',kw,'META')
 def pc(self,kind,layer,i=None,**kw):
  return self.a(kind,dict(layerId=layer,groupId='',locked=False,zIndex=len(self.s)+1,partitionId=None,**kw),i)
 def sc(self,kind,**kw):
  return self.a(kind,dict(partId='1' if self.t=='SYMBOL' or kind=='COMPONENT' else '',groupId='',locked=False,zIndex=len(self.s)+1,**kw))
 def pcbattr(self,p,key,v,x=None,y=None,visible=False,layer=3,h=.82,ang=0):
  if visible and x is not None:
   if ang==0:x-=mil(h*.36*len(v));y-=mil(h*.48)
   else:x+=mil(h*.48);y-=mil(h*.36*len(v))
  return self.pc('ATTR',layer,parentId=p,key=key,value=v,keyVisible=False,valueVisible=visible,x=x,y=y,
    angle=ang,origin='LEFT_BOTTOM',fontFamily='default2',fontSize=mil(h),strokeWidth=mil(.135),bold=False,italic=False,expansion=0,reverse=False,mirror=False,specialColor=None)
 def schattr(self,p,key,val,x=None,y=None,vis=False,align='LEFT_BOTTOM',size=11,col=INK):
  return self.sc('ATTR',parentId=p,key=key,value=val,keyVisible=False,valueVisible=vis,x=x,y=y,rotation=0,color=col,fillColor=None,fontFamily='Arial',fontSize=size,strikeout=False,underline=False,italic=False,fontWeight=False,align=align)
 def text(self,x,y,text,size=12,col=INK,bold=False,align='LEFT_MIDDLE'):
  return self.sc('TEXT',x=x,y=-y,rotation=0,value=text,color=col,fillColor=None,fontFamily='Arial',fontSize=size,strikeout=False,underline=False,italic=False,fontWeight=bold,align=align)
 def poly(self,xy,col=BLUE,w=1):
  return self.sc('POLY',points=[dict(x=x,y=-y) for x,y in xy],closed=False,strokeColor=col,strokeWidth=w,strokeStyle='SOLID',fillColor=None,fillStyle='NONE')
 def wire(self,x,y,side,net):
  other=x+side*25;parent=self.sc('WIRE')
  self.a('LINE',dict(lineGroup=parent,startX=x,startY=-y,endX=other,endY=-y,strokeColor='#00645f',strokeWidth=1,strokeStyle='SOLID',fillColor=None,fillStyle='NONE'))
  self.schattr(parent,'NET',net,other+side*3,-y,True,'LEFT_MIDDLE' if side>0 else 'RIGHT_MIDDLE',12,BLUE)
 def encode(self):
  if self.t in ('SYMBOL','SCH_PAGE'):
   for _,b in self.s:
    for k in ('y','startY','endY','dotY1','dotY2'):
     if b.get(k) is not None:b[k]=-b[k]
    if 'points' in b:
     for p in b['points']:p['y']=-p['y']
  hd=dict(docType=self.t,client=uid('desktop'),uuid=self.k,updateTime=1798479900000,version='1798479900000',editVersion=version,user=dict(uuid=uid('offline-source',32),username='',nickname=''))
  return ''.join(small(h)+'||'+small(b)+'|\n' for h,b in [({'type':'DOCHEAD'},hd)]+self.s)
logicalpins={}
def sch_symbol(b,u):
 doc=Doc('SYMBOL',sid(b,u));doc.a('CANVAS',dict(originX=0,originY=0),'CANVAS')
 doc.a('PART',dict(title='1'),'1')
 prim,pins,H=geom(u)
 for ty,g in prim:
  if ty=='poly':doc.poly(g,INK,1.3)
  else:
   x,y,X,Y=g
   doc.sc('RECT',dotX1=x,dotY1=-Y,dotX2=X,dotY2=-y,radiusX=0,radiusY=0,rotation=0,strokeColor=INK,strokeWidth=1,strokeStyle='SOLID',fillColor=None,fillStyle='NONE')
 for pad,(x,y,side,l,show) in zip(u.pads,pins):
  pin=doc.sc('PIN',display=True,x=x,y=-y,length=l,rotation=0 if side==-1 else 180,color=INK,pinShape='NONE')
  logicalpins[(b.tag,u.ref,pad.num)]=pin
  doc.schattr(pin,'Pin Name',pad.role,x-(l+6)*side,-y,show,'LEFT_MIDDLE' if side<0 else 'RIGHT_MIDDLE',10,INK)
  doc.schattr(pin,'Pin Number',pad.num,x-(l-4)*side,-y+1,show or u.ref.startswith(('D','L','JP')) or u.pkg=='RAD65','RIGHT_BOTTOM' if side<0 else 'LEFT_BOTTOM',9,RED)
  doc.schattr(pin,'Pin Type','Passive')
 doc.meta(title='GV5-'+b.tag+'-'+u.ref+'-'+u.pkg,tags=[],docType=2,source='')
 return doc
def device(b,u):
 doc=Doc('DEVICE',did(b,u))
 a={'Symbol':sid(b,u),'Footprint':fid(b,u),'Description':u.notes or u.val,'Designator':u.ref.rstrip('0123456789')+'?','Name':u.val,'Value':u.val,'Add into BOM':'no' if u.pkg=='TP' else 'yes'}
 doc.meta(title='GV5-'+b.tag+'-'+u.ref+' '+u.val,tags=[],source='',images=[],attributes=a)
 return doc
channels={}
def sc_page(b,s,num):
 doc=Doc('SCH_PAGE',uid(b.tag+'page'+str(num)))
 doc.a('CANVAS',dict(originX=0,originY=0),'CANVAS')
 doc.text(52,51,s.title,25,INK,True);doc.text(1310,55,s.mark,16,RED,True,'RIGHT_MIDDLE')
 doc.text(52,95,s.desc,13,BLUE);doc.poly([(50,116),(1330,116)],INK)
 for x,y,txt in s.headings:
  doc.text(x,y,txt,16,BLUE,True,'CENTER_MIDDLE')
 for x,y,txt in s.notes:doc.text(x,y,txt,13,GRAY)
 for name,(x,y) in s.placements.items():
  u=b.parts[name];prim,pins,h=geom(u)
  comp=doc.sc('COMPONENT',x=x,y=-y,rotation=0,isMirror=False,attrs=attrs(b,u))
  channels[b.tag,name]=(num,comp,f'{num:02d} '+s.title)
  for k,val in [('Device',did(b,u)),('Footprint',fid(b,u)),('Unique ID',uv(b,u)),('Name',u.val),('Description',u.notes)]:
   doc.schattr(comp,k,val)
  compact=len(pins)<=2
  if compact:
   doc.schattr(comp,'Designator',name,x, -y+14,True,'CENTER_BOTTOM',11,INK)
   doc.schattr(comp,'Value',u.val,x,-y-11,True,'CENTER_TOP',10,GRAY)
  else:
   doc.schattr(comp,'Designator',name,x-7,-y+h/2+9,True,'RIGHT_BOTTOM',13,INK)
   doc.schattr(comp,'Value',u.val,x+4,-y+h/2+9,True,'LEFT_BOTTOM',12,GRAY)
  for pad,(px,py,side,_,show) in zip(u.pads,pins):
   if pad.net:doc.wire(x+px,y+py,side,pad.net)
   else:
    doc.a('ATTR',dict(parentId=comp+'-'+logicalpins[(b.tag,u.ref,pad.num)],key='NO_CONNECT',x=x+px,y=-(y+py),value='yes',zIndex=len(doc.s)))
    doc.poly([(x+px-3,y+py-3),(x+px+3,y+py+3)],GRAY)
    doc.poly([(x+px-3,y+py+3),(x+px+3,y+py-3)],GRAY)
 doc.poly([(50,902),(1330,902)],INK)
 doc.text(55,925,'DUMMY-B  /  GV5   •   原型评审   •   同名网络相连，叉号为刻意悬空',11,GRAY)
 doc.text(1325,925,'R1   /   CHECK BEFORE FABRICATION',11,RED,False,'RIGHT_MIDDLE')
 doc.meta(title=f'{num:02d} '+s.title,schematic=uid('SCH'+b.tag),source='',zIndex=num)
 return doc
def initpcb(d,tag):
 for ty,i,v in deepcopy(fmt[d.t]):
  if ty=='CANVAS':v.update(originX=0,originY=0,unit='mm')
  if ty in ('LAYER','LAYER_PHYS'):
   li=json.loads(i)[1]
   if ty=='LAYER':
    if li in (1,2,3,4,11,12):v['show']=True
    if li in (15,16):
     v.update(layerName='GND' if li==15 else '3V3',use=tag=='A',show=False)
    elif li not in (1,2,3,4,11,12):v['show']=False
   if ty=='LAYER_PHYS':
    if tag=='B' and li in (15,16,364,363):continue
    if li in (15,16):v.update(thickness=.7)
    if li in (362,363,364):v.update(material='FR-4',thickness=35.77 if tag=='B' else {362:7.6,363:7.6,364:42.79}[li])
  if ty=='PRIMITIVE':
   v['pick']=True
  if ty=='RULE':
   settings=v['ruleContext']
   if 'SOLDER' in i:settings.update(padTopExpan=1.8,padBotExpan=1.8,viaTopExpan=-1000,viaBotExpan=-1000)
   if 'TRACK' in i and 'track' in settings:
    for t in settings['track']['content']:t.update(stroMin=6,stroDef=8)
   if 'SAFE' in i:
    for t in settings['safeSpacing']:
     t['content']=[[max(a,6) if a==4 else a for a in row] for row in t['content']]
  d.a(ty,v,i)
def pcbpoly(doc,layer,pts,w=.13):
 doc.pc('POLY',layer,polyType='NORMAL',netName='',width=mil(w),path=vecpath(pts),specialColor=None)
def pad(d,p,uid,kind,net='',origin=False):
 x,y=XY(p.x,p.y)
 sh=dict(padType='ELLIPSE' if p.kind=='npth' or (p.kind=='oval' and p.w==p.h) else 'OVAL' if p.kind=='oval' else 'RECT',width=mil(p.w),height=mil(p.h))
 if sh['padType']=='RECT':sh['radius']=0
 paste=None
 if kind=='TP' or p.drill:paste=-1000
 if (kind=='RGE24' and p.num=='25') or (kind=='DDA8' and p.num=='9'):paste=mil(-.20)
 d.pc('PAD',12 if p.drill else 1,uid,netName=net,num='' if p.kind=='npth' else p.num,centerX=x,centerY=y,padAngle=0,
    hole=dict(holeType='ROUND',width=mil(p.drill),height=mil(p.drill)) if p.drill else None,
    defaultPad=sh,specialPad=[],padOffsetX=0,padOffsetY=0,relativeAngle=0,plated=p.kind!='npth',
    padType='NORMAL',topSolderExpansion=mil(.045),bottomSolderExpansion=mil(.045) if p.drill else None,
    topPasteExpansion=paste,bottomPasteExpansion=-1000 if p.drill else None,
    connectMode=None,spokeSpace=None,spokeWidth=None,spokeAngle=None,unusedInnerLayers=[],padLen=0,refs=[])
def footprint(b,u):
 doc=Doc('FOOTPRINT',fid(b,u));initpcb(doc,b.tag)
 doc.pcbattr('','Name','GV5-'+u.pkg)
 doc.pcbattr('','Designator','U?',0,mil(pk[u.pkg][0][3]/2+1.0),True)
 for p in pk[u.pkg][1]:pad(doc,p,'pad'+p.num,u.pkg)
 (x,y,w,h,_),ls=pk[u.pkg]
 # Top assembly, never print over solder lands
 a=x-w/2;c=x+w/2;e=y-h/2;f=y+h/2
 pcbpoly(doc,9,[(a,e),(c,e),(c,f),(a,f),(a,e)],.10)
 # See the separately verified stencil in the output folder.
 doc.meta(title='GV5-'+package_name(b,u),tags=[],source='')
 return doc

def silk(b):
 # Do not print references over exposed metal or over another part.
 edge=Polygon(b.outline).buffer(-.29)
 occupied=[padshape(p).buffer(.18) for _,p in b.pads()]
 fixed=[rect(*v.body[:4]).buffer(.04) for v in b.parts.values() if v.pkg!='TP']
 from shapely import STRtree
 tree=STRtree(occupied+fixed)
 used=[];labels=[];refpos={}
 def place(text,x,y,h=.86,rot=False):
  w=h*(.93*len(text)+.34);z=h*1.32
  if rot:w,z=z,w
  q=rect(x,y,w,z)
  if not edge.covers(q) or len(tree.query(q,predicate='intersects')) or any(u.intersects(q) for u in used):return False
  used.append(q.buffer(.09))
  return True
 def textat(txt,locations,h=.9):
  for x,y in locations:
   if place(txt,x,y,h):labels.append((txt,x,y,h));return
 if b.tag=='A':
  textat('GV5-A R1',[(54,8.3),(54.3,8.1),(17,7.5)],1.03)
  textat('1 + + L H - -',[(6.6,18.5),(6.6,18.36)],.76)
  textat('G + S',[(69,19.28),(69,14.5)],.74)
  textat('1',[(30.4,2),(30.5,5)],.76)
  textat('ARM',[(46,32.6),(44.4,31.7)],.72)
  textat('A',[(37.5,21.0),(15.8,6.8)],.76)
 else:
  textat('GV5-B',[(8,2.3)],.9)
  textat('R1',[(8,3.85)],.76)
  textat('1',[(6,35.1)],.75)
 for ref in sorted(b.parts,key=lambda n:(not n.startswith(('U','D','J','F','Y')),nat(n))):
  u=b.parts[ref]
  if ref.startswith('H'):continue
  x,y,w,t,z=u.body
  for h in [.86,.72]:
   for rot in [False,True]:
    a=h*(.93*len(ref)+.34);z=h*1.32
    if rot:a,z=z,a
    good=False
    for dx,dy in [(0,-1),(0,1),(-1,0),(1,0)]:
     for extra in (.25,.55,.98):
      xx=x+dx*(w/2+a/2+extra);yy=y+dy*(t/2+z/2+extra)
      if place(ref,xx,yy,h,rot):
       refpos[ref]=(xx,yy,h,90 if rot else 0);good=True;break
     if good:break
    if good:break
   if good:break
 dots=[]
 for u in b.parts.values():
  if not u.ref.startswith(('U','D','L','Y','J')) and u.pkg!='RAD65':continue
  x,y=u.x,u.y
  p=u.pads[0]
  for a in range(0,360,30):
   X=p.x+math.cos(math.radians(a))*(p.w/2+.46);Y=p.y+math.sin(math.radians(a))*(p.h/2+.46)
   q=Point(X,Y).buffer(.2)
   if edge.contains(q) and not len(tree.query(q,predicate='intersects')) and not any(k.intersects(q)for k in used):
    dots.append([X,Y]);used.append(q);break
 return labels,refpos,dots
def pcb(b,title,board_id):
 d=Doc('PCB',uid('pcb'+b.tag));initpcb(d,b.tag)
 d.meta(title=title,parent='',source='',board=board_id,zIndex=1)
 edge=b.outline+[b.outline[0]]
 d.a('BOARD',dict(path=[vecpath(edge)]),'BOARD')
 pcbpoly(d,11,edge,.1)
 for n in sorted(b.nets()):
  d.a('NET',dict(netType=None,specialColor=None,retLine=True,differentialName=None,isPositiveNet=False,equalLengthGroupName=None),small(['NET',n]))
 for layer,net,g in layer_planes(b):
  g=orient(g,sign=-1)
  paths=[vecpath(c.coords) for c in [g.exterior,*g.interiors]]
  d.pc('FILL',layer,netName=net,width=.001,fillStyle='SOLID',path=paths,isBridgingCopper=False,specialColor=None)
 for v in b.vias:
  x,y=XY(v['x'],v['y'])
  d.pc('VIA',12,netName=v['net'],centerX=x,centerY=y,holeDiameter=mil(v['hole']),viaDiameter=mil(v['d']),viaType='NORMAL',topSolderExpansion=-1000,bottomSolderExpansion=-1000,unusedInnerLayers=[])
 for t in b.route:
  for a,c in zip(t['pts'],t['pts'][1:]):
   x,y=XY(*a);X,Y=XY(*c)
   if x==X and y==Y:continue
   d.pc('LINE',t['l']+1,netName=t['net'],startX=x,startY=y,endX=X,endY=Y,width=mil(t['w']))
 labels,refpos,dots=silk(b)
 for x,y in dots:
  pcbpoly(d,3,[(x+.113*math.cos(math.radians(j)),y+.113*math.sin(math.radians(j))) for j in range(0,361,30)],.14)
 for txt,x,y,h in labels:
  d.pc('STRING',3,x=mil(x-len(txt)*.35*h),y=mil(-y-.48*h),text=txt,origin='LEFT_BOTTOM',fontFamily='default2',fontSize=mil(h),strokeWidth=mil(.14),bold=False,italic=False,expansion=0,angle=0,reverse=False,mirror=False,specialColor=None)
 for ref,u in b.parts.items():
  if ref.startswith('H'):
   pad(d,u.pads[0],ref,u.pkg);continue
  x,y=XY(u.x,u.y)
  oid=d.pc('COMPONENT',1,'v5'+ref,x=x,y=y,angle=(-u.rot)%360,attrs=dict(attrs(b,u),**{'Channel ID':'$'+str(({1:1,2:4,3:2,4:5,5:3})[channels[b.tag,ref][0]])+channels[b.tag,ref][1]}),specialColor=None,footprintPrimitives=False,pinSwap=False)
  d.pcbattr(oid,'Device',did(b,u),x,y)
  xx,yy,h,angle=refpos.get(ref,(u.x,u.y,.72,0))
  d.pcbattr(oid,'Designator',ref,*XY(xx,yy),visible=ref in refpos,h=h,ang=angle)
  d.pcbattr(oid,'Name',u.val,x,y)
  for a in u.pads:
   d.a('PAD_NET',dict(padNet=a.net,padLen=None,propagationDelay=None),small(['PAD_NET',oid,a.num,'pad'+a.num]))
 return d
def generate(b):
 assert not topology(b)['violations']
 title='GV5-'+b.tag+'-R1c'
 ds=[];fprints=set()
 for u in b.parts.values():
  if package_name(b,u) not in fprints and not u.ref.startswith('H'):
   ds.append(footprint(b,u));fprints.add(package_name(b,u))
 for u in b.parts.values():
  if not u.ref.startswith('H'):ds.append(sch_symbol(b,u))
 for u in b.parts.values():
  if not u.ref.startswith('H'):ds.append(device(b,u))
 a=Doc('BOARD',uid('board'+b.tag));a.meta(title=title,zIndex=1);ds.append(a)
 sch=Doc('SCH',uid('SCH'+b.tag));sch.meta(title=title,source='',board=a.k,zIndex=1);ds.append(sch)
 for i,s in enumerate(pages(b)):ds.append(sc_page(b,s,i+1))
 ds.append(pcb(b,title,a.k))
 cfg=Doc('CONFIG','CONFIG');cfg.meta(defaultSheet='');ds.append(cfg)
 assert len(set(d.k for d in ds))==len(ds)
 target=BASE/'work'/(title+'-regenerated.epro2')
 with zipfile.ZipFile(target,'w',zipfile.ZIP_DEFLATED) as z:
  z.writestr('IMAGE/',b'')
  z.writestr('project2.json',small(dict(title=title,cbb_project=0,editorVersion=version,introduction='',description='Offline GV5 prototype. Not fabrication release.',tags='[]')))
  z.writestr(title+'.epru',''.join(d.encode() for d in ds))
 print(target.name,target.stat().st_size,'bytes',len(ds),'documents')
 return target
if __name__=='__main__':
 for k in ('A','B'):generate(loaded(k))
