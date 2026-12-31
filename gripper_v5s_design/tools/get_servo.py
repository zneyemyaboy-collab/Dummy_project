from pathlib import Path
import requests,hashlib,re,concurrent.futures
out=Path(__file__).resolve().parents[1]/'work'/'supplier'
out.mkdir(exist_ok=True)
def get(kv):
 n,url=kv
 try:
  r=requests.get(url,timeout=40,headers={'Referer':'https://emanual.robotis.com/docs/en/dxl/x/xc330-t288/'})
  print(n,r.status_code,r.url[:130],len(r.content),r.content[:32],hashlib.sha256(r.content).hexdigest(), flush=True)
  r.raise_for_status()
  (out/n).write_bytes(r.content)
 except Exception as e:print(n,e)
with concurrent.futures.ThreadPoolExecutor(4) as ex:
 list(ex.map(get,{'xc330.stp':'https://www.robotis.com/service/download.php?no=1987','xc330.pdf':'https://www.robotis.com/service/download.php?no=1986','xc330.html':'https://emanual.robotis.com/docs/en/dxl/x/xc330-t288/','horn.png':'https://emanual.robotis.com/assets/images/dxl/x/x330/x330_horn_screw.png'}.items()))
