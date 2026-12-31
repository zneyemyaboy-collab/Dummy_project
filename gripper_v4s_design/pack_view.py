"""Viewer packer. See README for prerequisites. Run mesh.py first."""
from pathlib import Path
import json,base64,tempfile,csv
ROOT=Path(__file__).resolve().parent;out=ROOT/'review'
tmp=ROOT/'viewer_assets'
def enc(p):return base64.b64encode(p.read_bytes()).decode()
template=(ROOT/'viewer.template.html').read_text(encoding='utf8')
costs=json.loads((ROOT/'budget.json').read_text(encoding='utf8'))
for k,v in {'THREE':enc(tmp/'three.module.min.js'),'LICENSE':(tmp/'LICENSE').read_text(encoding='utf8'),
 'COSTS':json.dumps(costs,ensure_ascii=False),'MODEL':(tmp/'model.b64').read_text(),
 'PHOTO':enc(out/'GV4S.png'),'ARM':enc(out/'arm.png')}.items():template=template.replace('@'+k+'@',v)
(out/'GV4S.html').write_text(template,encoding='utf-8')
with (out/'budget.csv').open('w',encoding='utf-8-sig',newline='') as f:
 w=csv.writer(f);w.writerow(['项目','GV3试算元','GV4S试算元','依据及待确认项'])
 w.writerows(costs)
 w.writerow(['未含谐波小计',sum(k[1] for k in costs),sum(k[2] for k in costs),'非商家成交价，工装、运费、税等另计'])
 w.writerow(['Mini8-50','H','H','两版均另加实际采购价，输入轴要求与本地模型一致，未核价'])
