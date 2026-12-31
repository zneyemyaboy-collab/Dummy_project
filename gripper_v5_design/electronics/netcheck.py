"""Compare the independent EasyEDA Pro schematic and PCB netlists with the planned netlist."""
from pathlib import Path
import json,collections,sys
from design import *
def validate(b,s,pc):
 a=json.loads(s.read_text(encoding='utf-8-sig'))['components']
 z=json.loads(pc.read_text(encoding='utf-8-sig'))['components']
 expected={r+'.'+p.num:p.net for r,u in b.parts.items() if not r.startswith('H') for p in u.pads}
 def read(q):
  tab={}
  for v in q.values():
   ref=v['props']['Designator']
   for pin in v['pinInfoMap'].values():
    key=ref+'.'+pin['number']
    assert key not in tab
    tab[key]=pin.get('net','')
  return tab
 sc,bd=read(a),read(z)
 props={}
 for k,r in a.items():
  diff={n:[r['props'].get(n),z.get(k,{}).get('props',{}).get(n)]for n in set(r['props'])|set(z.get(k,{}).get('props',{})) if r['props'].get(n)!=z.get(k,{}).get('props',{}).get(n) and n not in ('PCB Layer','Symbol')}
  if diff:props[r['props']['Designator']]=diff
 diffs={k:[expected.get(k),sc.get(k),bd.get(k)]for k in set(expected)|set(sc)|set(bd) if not (expected.get(k)==sc.get(k)==bd.get(k))}
 print(b.tag,len(a),len(z),len(expected),len(sc),len(bd),len(diffs),str(diffs)[:370],len(props),str(props)[:430])
 return dict(planned_pins=len(expected),pcb_pins=len(bd),sch_pins=len(sc),mismatches=diffs,properties=props)
if __name__=='__main__':
 reports={}
 for tag,b in [('a',controller()),('b',pickup())]:
  reports[tag]=validate(b,BASE/f'work/n-{tag}-sch.json',BASE/f'work/n-{tag}-pcb{sys.argv[1 if tag=="a" else 2]}.json')
 (BASE/'reports'/'native-netlists.json').write_text(json.dumps(reports,ensure_ascii=False,indent=2),encoding='utf8')
