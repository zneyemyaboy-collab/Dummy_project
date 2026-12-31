"""Offline net and spacing checks by geometric connectivity. Native editor DRC is a separate operation."""
from inspect_route import *
from route import dry,geometry
from collections import defaultdict,Counter
from shapely.ops import unary_union
def layer_planes(b):
 if b.tag!='A':return []
 o=Polygon(b.outline).buffer(-.34)
 planes=[]
 for li,n in [(15,G),(16,V)]:
  avoid=[]
  for k,r,net,g,lay in geometry(b):
   if net==n or lay!=-1:continue
   avoid.append(g.buffer(.255 if net in (I,'BUS24','FUSED') else .22,quad_segs=8))
  z=o.difference(unary_union(avoid))
  # remove thin necks while preserving clearance and connection
  z=z.buffer(-.11,quad_segs=4).buffer(.11,quad_segs=4)
  if z.geom_type!='Polygon':z=max(z.geoms,key=lambda x:x.area)
  z=z.simplify(.004,preserve_topology=True)
  assert z.is_valid and z.area>.8*o.area
  planes.append((li,n,z))
 return planes
def topology(b):
 # Text net naming cannot make a physical connection. Union only touching copper on like layers.
 elems=list(geometry(b))
 for li,n,g in layer_planes(b):elems.append(('plane',str(li),n,g,li))
 tree=shapely.STRtree([e[3] for e in elems])
 parent=list(range(len(elems)))
 def find(i):
  while i!=parent[i]:
   parent[i]=parent[parent[i]]
   i=parent[i]
  return i
 for i,(kind,ref,n,g,z) in enumerate(elems):
  if kind=='hole':continue
  for j in tree.query(g,predicate='intersects'):
   if j>=i:continue
   k,_,m,h,y=elems[j]
   if k=='hole' or z!=-1 and y!=-1 and z!=y:continue
   a,c=find(i),find(j)
   if a!=c:parent[c]=a
 components=defaultdict(list)
 for i,item in enumerate(elems):
  if item[0]!='hole':components[find(i)].append(item)
 bad=[];by_net=defaultdict(list);holes=[]
 for k,items in components.items():
  values={q[2] or ('NC-'+q[1]) for q in items}
  if len(values)!=1:bad.append(('short',sorted(values)))
  pins=sorted(q[1] for q in items if q[0] in ('smd','pth'))
  if not pins:bad.append(('island',sorted(values)))
  for n in values:by_net[n].append(pins)
 for n,items in by_net.items():
  if len(items)>1:bad.append(('open',n,items))
 for net,terms in b.nets().items():
  if by_net[net]!=[sorted(terms)]:bad.append(('mismatch',net))
 pads=dict(b.pads())
 vias=[(v['x'],v['y'],v['hole']) for v in b.vias]
 drills=[(p.x,p.y,p.drill) for p in pads.values() if p.drill]+vias
 sep=min(math.dist((x,y),(xx,yy))-(d+dd)/2 for (x,y,d),(xx,yy,dd) in combinations(drills,2))
 if sep<.25:bad.append(('hole wall clearance',sep))
 # component pin identity checks independent of the autorouter
 test={'J1':'BUS24 BUS24 CANL CANH GND GND','J2':'OUT GND DATA_A DATA_B','U6':'OUT GND 3V3 - IA_OUT 3V3 GND SWITCH',
       'J4':'GND SWCLK SWDIO NRST 3V3','U2':'CAN_TX GND 3V3 CAN_RX - CANL CANH -','U3':'VIN GND VBUCK',
       'U4':'3V3 - - - GND - - VBUCK GND','U5':'VBUCK VBUCK - - VBUCK UV OV GND SOFT ILIM - SW_EN I_SENSE FLT_N PGTH PG SWITCH SWITCH - - - - - - GND',
       'U7':'BUS_RX DIR DIR BUS_TX GND DATA_A DATA_B 3V3','U8':'DIR BUS_TX GND TX_DXL 3V3','R35':'SWITCH OUT','JP1':'JP_IN SW_EN'}
 for r,v in test.items():
  if v!=' '.join(q.net or '-' for q in b.parts[r].pads):bad.append(('critical pinout',r))
 if b.tag=='A':
  mapping={10:'I_SENSE',11:'RAW_ADC',12:'VS_ADC',13:'IA_ADC',18:'TYPE',25:'PG',26:'CMD_EN',27:'FLT_N',28:'EN_READ',29:'DIR',30:'BUS_TX',31:'BUS_RX',34:'SWDIO',37:'SWCLK',45:'CAN_RX',46:'CAN_TX'}
  for i,n in mapping.items():
   if b.pin('U1.'+str(i)).net!=n:bad.append(('MCU pin',i))
 errs,minimum=dry(b)
 return dict(board='S62',nets=len(b.nets()),copper_groups=len(components),parts=len(b.parts),
   pins=sum(1 for ref,p in b.pads() if p.kind!='npth'),routed_paths=len(b.route),
   track_mm=round(sum(LineString(t['pts']).length for t in b.route),2),vias=len(b.vias),
   filled_capped=sum(v['d']==.42 for v in b.vias),
   plane_area={n:round(s.area,1) for i,n,s in layer_planes(b)},
   min_foreign_clearance_bounded_mm=round(minimum,5),min_drill_separation_mm=round(sep,5),
   min_trace_mm=min(t['w'] for t in b.route),violations=bad+errs+layout(b))
def validate():
 status=[]
 for tag in ['A']:
  b=loaded(tag)
  j=json.loads((OUT/'S62'/'design.json').read_text(encoding='utf8'))
  assert j['parts']==[asdict(c) for c in b.parts.values()]
  r=topology(b)
  print(r)
  status.append(r)
 (BASE/'reports/copper.json').write_text(json.dumps(status,indent=2),encoding='utf8')
 assert not any(i['violations'] for i in status)
if __name__=='__main__':validate()
