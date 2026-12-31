from design import *
A_ONLY={'U8','C29','R32','R33','R41'}
B_ONLY={'U7','C28','D5','R38'}
NEVER={'R5','R40','JP1'}
def dnp(k):return NEVER | (A_ONLY if k=='B' else B_ONLY)
def values(k):
 return dict(zip(('U3','F1','R13','R15','R21','J2'),(
 ('TSR 1-2490','T1.25A DC63V','56.2k 0.1%','78.7k 0.1%','54.9k 0.1%','9V TTL 3-wire') if k=='A' else
 ('TSR 1-24150','T1.6A DC63V','95.3k 0.1%','137k 0.1%','102k 0.1%','15V RS485 4-wire'))))
def bom(b,k):
 table=[]
 for n in sorted(b.parts,key=nat):
  u=b.parts[n]
  state='不装' if n in dnp(k) else ('仅焊盘' if u.pkg in ('TP','SWD5','JMP') else '安装')
  table.append([n,state,values(k).get(n,u.val),u.pkg,round(u.x,4),round(u.y,4),u.rot,u.notes])
 with (OUT/'S62'/f'{k}-装配清单.csv').open('w',encoding='utf-8-sig',newline='') as f:
  w=csv.writer(f);w.writerow(['位号','装配','型号或参数','封装','X mm','Y mm','顺时针角度','说明']);w.writerows(table)
def paste_map(k,b):
 flashes=[]
 for ref,p in b.pads():
  if p.drill or ref.split('.')[0] in dnp(k) or b.parts[ref.split('.')[0]].pkg in ('TP','JMP','SWD5'):continue
  dx=.4 if ref in ('U4.9','U5.25') else 0
  flashes.append((round(p.x,3),round(p.y,3),round(p.w-dx,4),round(p.h-dx,4),ref))
 return flashes
def stencil_file(k,b):
 marks=paste_map(k,b)
 sizes=sorted(set((w,h) for x,y,w,h,q in marks))
 text=['G04 S62 review only - population '+k+' paste*','%FSLAX26Y26*%','%MOMM*%','%LPD*%']
 for j,(w,h) in enumerate(sizes):text.append(f'%ADD{j+10}R,{w:.5f}X{h:.5f}*%')
 for j,(w,h) in enumerate(sizes):
  text.append('G54D'+str(j+10)+'*')
  for x,y,W,H,q in marks:
   if (w,h)!=(W,H):continue
   text.append('G01X'+str(round(x*1000000))+'Y'+str(round(-y*1000000))+'D03*')
 text.append('M02*')
 dst=OUT/'S62'/f'{k}-TopPaste-review.GTP'
 dst.write_bytes(('\r\n'.join(text)+'\r\n').encode('ascii'))
 return dst
