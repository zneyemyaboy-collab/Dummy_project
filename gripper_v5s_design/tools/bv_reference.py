from pathlib import Path
import requests, re, json,concurrent.futures
out=Path(__file__).resolve().parents[1]/'work'/'reference'
out.mkdir(exist_ok=True)
bv='BV1XQxX6BEgc'
headers={'User-Agent':'Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/133.0.0.0 Safari/537.36','Referer':'https://www.bilibili.com/video/'+bv+'/'}
def get(kv):
 n,url=kv
 try:
  q=requests.get(url,timeout=18,headers=headers);print(n,q.status_code,q.url[:105],len(q.content),q.content[:70],flush=True)
  if q.ok:(out/n).write_bytes(q.content)
  if n=='view.json':
   data=q.json()['data'];print(data['title'],data['owner']['name'],data['cid'],data['duration'],data['desc'][:490],data['pic'])
  if n=='watch.html':print(re.findall(r'<title>(.*?)</title>',q.text)[:1],len(re.findall(r'window.__playinfo__',q.text)))
 except Exception as e: print(n,str(e)[:125])
if __name__=='__main__':
 with concurrent.futures.ThreadPoolExecutor(3) as ex:list(ex.map(get,{'view.json':f'https://api.bilibili.com/x/web-interface/view?bvid={bv}','watch.html':f'https://www.bilibili.com/video/{bv}/','short.html':f'https://b23.tv/{bv}'}.items()))
