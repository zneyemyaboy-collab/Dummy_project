import cadquery as cq, sys, os
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
root=Path(__file__).resolve().parent
sys.path.insert(0,str(root.parents[1]/'gripper_v3_design/tools'))
import render
os.chdir(root)
im=Image.new('RGB',(1250,1250),'white');d=ImageDraw.Draw(im);font=ImageFont.truetype('arial.ttf',18)
for i in range(26):
 path=Path('PICKER/step')/(str(i+1)+'.step')
 shape=cq.importers.importStep(str(path)).val()
 b=shape.BoundingBox()
 render.render([(shape,(.58,.68,.76))],'PICKER/step/'+str(i+1)+'.png',views=['iso'],size=(310,145),edges=False,zoom=1.05)
 x=i%4*312;y=i//4*177;im.paste(Image.open(path.with_suffix('.png')),(x,y))
 d.text((x+18,y+145),'%02d    %.1f x %.1f x %.1f mm'%(i+1,b.xlen,b.ylen,b.zlen),fill='#15293e',font=font)
im.save('PICKER/step_overview.png')
print('26 done',flush=True)
