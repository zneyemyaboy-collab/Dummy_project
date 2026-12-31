from pathlib import Path
import re,requests,concurrent.futures,hashlib
out=Path(__file__).resolve().parents[1]/'work'/'supplier'
def fetch(ext):
 p=out/('xc330.'+ext)
 if p.read_bytes().startswith(b'<!DOCTYPE'):p.with_suffix('.'+ext+'.html').write_bytes(p.read_bytes())
 url=re.search(r"call_url\('(https[^']+)'\)",p.with_suffix('.'+ext+'.html').read_text('utf8')).group(1)
 for target in [url.replace('www.dropbox.com','dl.dropboxusercontent.com'),url]:
  try:
   q=requests.get(target,timeout=45)
   print(ext,target,q.status_code,len(q.content),q.content[:24],hashlib.sha256(q.content).hexdigest(),flush=True)
   if q.content.startswith((b'ISO-',b'%PDF')):p.write_bytes(q.content);return
  except Exception as e:print(e)
with concurrent.futures.ThreadPoolExecutor(2) as ex:list(ex.map(fetch,['pdf','stp']))
