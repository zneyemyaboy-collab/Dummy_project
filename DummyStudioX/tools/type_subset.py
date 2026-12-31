"""从电脑已有的 Noto Sans SC 提取用户界面字形，保留可变字重与 OFL 归属。"""
from pathlib import Path
from fontTools import subset
from fontTools.ttLib import TTFont
import sys

BASE = Path(__file__).resolve().parents[1]
SRC = BASE / 'web/src'
path = Path(sys.argv[1]) if len(sys.argv)>1 else Path('C:/Windows/Fonts/NotoSansSC-VF.ttf')
font = TTFont(path, recalcTimestamp=False)
family = font['name'].getDebugName(1)
copyright = font['name'].getDebugName(0)
assert family=='Noto Sans SC' and 'Open Font License' in font["name"].getDebugName(13)
chars=''.join(p.read_text('utf-8') for folder in [SRC,BASE/'dummy_studio',BASE/'dummy_studio/refsim'] for p in folder.iterdir()
              if p.suffix in ('.py','.tsx','.ts','.html','.css'))
chars+='系统主题深色亮色旋转视角仿真切换控制手柄刻度拖动调节步长微调选中传感器姿态收纳速度起始结束点位轨迹轴单位基础模型精度当前工作台等距角度法兰中心视图预览夹爪快照复位回放工作区移动输入鼠标时间标尺曲线按住滚轮恢复重置默认温度反向演示自检对齐光照提示单击右键双击调整'
chars=''.join(sorted(set(ch for ch in chars if ord(ch)>=0x2E80)))
opt=subset.Options()
opt.layout_features=['locl','ccmp']
opt.hinting=False
opt.name_IDs=['*']
opt.glyph_names=True
opt.drop_tables+=['vhea','vmtx','VORG','BASE']
proc=subset.Subsetter(options=opt)
proc.populate(text=chars)
proc.subset(font)
for rec in font['name'].names:
    if rec.nameID in (1,4,6,16):
        rec.string=('DSXUI' if rec.nameID==6 else 'DSX UI SC').encode(rec.getEncoding())
font.flavor='woff2'
out=BASE/'web/sc.woff2'
font.save(out)
license=(BASE/'web/node_modules/@fontsource-variable/manrope/LICENSE').read_text('utf-8')
(BASE/'web/sc-license.txt').write_text('Noto Sans SC (subset for Dummy Studio X)\n'+copyright+'\n\n'+license[license.index("This Font Software"):],encoding="utf8")
print("glyphs",len(chars),"bytes",out.stat().st_size)
