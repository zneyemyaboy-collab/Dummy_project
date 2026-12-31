from pathlib import Path
import json,base64
here=Path(__file__).resolve().parent
base=here.parent
data=(here/'index.in.html').read_text(encoding='utf8')
def b64(path):return base64.b64encode(path.read_bytes()).decode()
for k,t in {'FILES':(here/'files.fragment').read_text(encoding='utf8'),'LICENSE':(here/'LICENSE').read_text(encoding='utf-8'),'PHOTO':b64(base/'output/views/assembly.png'),'THREE':b64(here/'three.module.min.js'),'MODEL':(base/'work/model.b64').read_text(encoding='ascii'),'MASS':str(json.loads((base/'reports/mass.json').read_text(encoding='utf8'))['estimates']['0.7']['grams'])}.items():
 assert data.count('@'+k+'@')==1
 data=data.replace('@'+k+'@',t)
(base/'output/GV5.html').write_text(data,encoding='utf8')
print(len(data))
