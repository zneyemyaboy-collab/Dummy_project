"""Fetch relevant manufacturer data sheets for offline design checks."""
import requests,pathlib,concurrent.futures,fitz
base=pathlib.Path(__file__).resolve().parents[1]/'work'/'datasheets'
base.mkdir(exist_ok=True,parents=True)
urls={k:f'https://www.ti.com/lit/ds/symlink/{k}.pdf' for k in ('ina180','sn65hvd232','tps2663','tps25947','tps2595','tps25940','tlv767','tlv760','tps7a16','tps7a02','tps54360b','tps54302','tps560430','tps2596','tps2660','tps25982','tps62162','tps54202','tps25961','tps3700')}
urls.update(k78='https://www.mornsun.cn/public/uploads/pdf/K78(L)xx-3AR3.pdf',stm32='https://www.st.com/resource/en/datasheet/stm32f103cb.pdf',reg='https://www.st.com/resource/en/reference_manual/cd00171190-stm32f101xx-stm32f102xx-stm32f103xx-stm32f105xx-and-stm32f107xx-advanced-armbased-32bit-mcus-stmicroelectronics.pdf')
def get(k):
 f=base/(k+'.pdf')
 try:
  if not f.exists():
   rr=requests.get(urls[k],timeout=25,headers={'User-Agent':'Mozilla/5.0'})
   if not rr.content.startswith(b'%PDF'):print(k,rr.status_code,rr.content[:28],flush=True);return
   f.write_bytes(rr.content)
  with fitz.open(str(f)) as doc:
   (base/(k+'.txt')).write_text('\n'.join('----PAGE '+str(i+1)+'----\n'+pg.get_text() for i,pg in enumerate(doc)),encoding='utf-8')
   print(k,len(doc),flush=True)
 except Exception as e: print(k,repr(e)[:160],flush=True)
if __name__=='__main__':
 import sys
 with concurrent.futures.ThreadPoolExecutor(3) as e:list(e.map(get,sys.argv[1:]))
