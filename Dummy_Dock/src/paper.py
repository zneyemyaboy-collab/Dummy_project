"""Generate the printable project-specific inspection notes and a separate 1:1 empty-table locator."""
from source import *
import json,html,math,sys,base64
from playwright.sync_api import sync_playwright
import fitz
pages=[]
def simple(p):
    return (p if isinstance(p,Path) else WORK/p).as_uri()
def fig(p,label='',style=''):
    return f'<figure style="{style}"><img src="{simple(p)}"><figcaption>{label}</figcaption></figure>'
def table(headers,rows,klass=''):
    return '<table class="'+klass+'"><thead><tr>'+''.join('<th>'+str(x)+'</th>' for x in headers)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+str(x)+'</td>' for x in r)+'</tr>' for r in rows)+'</tbody></table>'
def pg(key,title,content):
    n=len(pages)+1
    pages.append(f'<section><header><b>Dummy Dock <i>D1</i></b><span>{key}</span><span class="right">DUMMY-B V2　/　2026.12.27</span></header><h1>{title}</h1><main>{content}</main><footer>机械设计评审　·　图示尺寸为毫米　·　未做实机承重与运动验收<span>禁止直接加工或上机　　{n:02d}</span></footer></section>')
start="""<!doctype html><html lang="zh-CN"><head><meta charset=utf-8><title>Dummy Dock D1 · 停靠设计评审</title><style>
@page{size:297mm 210mm;margin:0}*{box-sizing:border-box}body{margin:0;color:#1c3036;background:white;font:3.88mm/1.62 'Microsoft YaHei','Segoe UI',sans-serif;font-variant-numeric:tabular-nums;print-color-adjust:exact;-webkit-print-color-adjust:exact}
section{width:297mm;height:209.8mm;position:relative;break-after:page;overflow:hidden;padding:9mm 13mm 12mm}section:last-child{break-after:auto}
header{border-bottom:.45mm solid #243e42;display:flex;align-items:center;gap:6mm;padding-bottom:2.8mm;color:#526568;font-size:3.6mm}header b{font:700 5.1mm Arial;color:#142a33;letter-spacing:-.2mm}header i{font:600 3.6mm Consolas;letter-spacing:.35mm;color:#fff;padding:.65mm 1.5mm;border-radius:.8mm;background:#1b373d}
header .right{margin-left:auto;letter-spacing:.22mm;font:3.5mm Consolas;color:#1b7269}
footer{position:absolute;bottom:6mm;left:13mm;right:13mm;display:flex;justify-content:space-between;border-top:.2mm solid #a7b8b8;padding-top:2.2mm;font-size:3.15mm;color:#4b6263}footer span{color:#953d21}
main{max-height:148mm}h1{font-weight:700;font-size:7.65mm;letter-spacing:-.24mm;line-height:1.2;margin:5.3mm 0 5.3mm}h2{font-size:5.05mm;letter-spacing:-.12mm;margin:0 0 1.5mm;line-height:1.45}h3{font-size:4.2mm;color:#006c60;margin:3.0mm 0 1.0mm}p{margin:0 0 2.6mm;line-height:1.68}p:last-child{margin-bottom:0}
.split{display:grid;gap:7mm;align-items:start;grid-template-columns:1fr 1fr}b{color:#132c32}a{color:#056b61;text-decoration:underline;text-underline-offset:.8mm}
table{border-collapse:collapse;width:100%;font-size:3.58mm;line-height:1.45;margin:1.6mm 0 3mm}td,th{padding:1.74mm 1mm 1.74mm 0;text-align:left;vertical-align:middle;border-bottom:.2mm solid #c7d1d1}th{color:#00695e;border-top:.42mm solid #2b4349;font-size:3.54mm}td:first-child{font-weight:600}tr{break-inside:avoid}
th:last-child,td:last-child{padding-right:0}.digits td:nth-child(n+2),.digits th:nth-child(n+2){text-align:right}.digits td:nth-child(n+2){font-family:Consolas,monospace}
figure{margin:0;break-inside:avoid}img,svg{width:100%;display:block}figcaption,.small{font-size:3.31mm;color:#4c6364;line-height:1.58;margin-top:1.5mm}
.caution{color:#8a3619;border-left:1mm solid #d16a3f;padding:0 0 0 3mm;font-weight:600;margin:3.25mm 0;line-height:1.6}
.teal{color:#00695e}.num{font:600 4mm Consolas;letter-spacing:.17mm;color:#15786e}.tight table td,.tight table th{padding-top:1.35mm;padding-bottom:1.35mm}
.measure{font:3.5mm Consolas;color:#005f53}.smalltable td:first-child,.smalltable th:first-child{width:22mm}.smalltable td,.smalltable th{font-size:3.37mm}
.blank{font-size:3.42mm;color:#304c50}.blank>div{border-bottom:.22mm solid #96aba9;padding:2.5mm 0}.ref{font-size:3.2mm;line-height:1.6;color:#475f60}
</style></head><body>"""
def report():
    e=json.loads((WORK/'evidence.json').read_text(encoding='utf8'))
    pg('01　/　设计取舍','先承托肘部，再独立核对上电姿态',f"""<div class="split" style="grid-template-columns:163mm 1fr">
    <div>{fig(OUT/'D1-overview.png','D1 与原装机械主体。腕部相机、夹爪采用现有工程的估算外观。后方银灰色支座固定在台面上。')}
    <p class="caution">D1 与旧 Resting 机械干涉。原程序的回位、上电目标、使能和停靠流程需同步改造。此图仅作设计复核。</p></div>
    <div><div class="num">A　/　优先验证</div><h2>大臂下方的独立肘托</h2>
    <p>支撑 J23 金属边，把静态反力传到安装台。可换定厚块调节高度，斜面头匹配大臂方向。先核止挡和零位，再定尺寸。</p>
    <div class="num">B　/　按实测选装</div><h2>折叠末端的局部挡块</h2>
    <p>仅当 J2 获得支撑后，J3 仍持续下沉，才考虑这对接触面。需改 J23，且会限制落座状态下的 J4 转动。</p>
    <div class="num">C + T　/　独立复核</div><h2>方向、接触与三处倾角</h2>
    <p>J1 用光学标记，J2～J5 用三段重力方向。数据缺失或彼此冲突时保持锁定。板件目前只预留空间。</p>
    <p class="small">限定空爪、静态停靠。悬空防坠、制动和夹持负载另行设计。整机移动质量、承载与寿命尚无实测。</p></div></div>""")
    rows=[(x['ack'][:8],f"{x['pre'][1]:.2f}°",f"{x['post'][1]:.2f}°",f"{x['post'][2]:.2f}°") for x in e['pairs']]
    pg('02　/　现场记录','同一止点反复出现，先检查机械基准',f"""<div class="split" style="grid-template-columns:122mm 1fr">
    <div><h2>九次工作台停止回执</h2>
    {table(['本地时间','J2 前','J2 后','J3 后'],rows,'digits')}
    <p>J2 中位变化 −2.88°。按 146 mm 连杆换算，肘轴高度变化约 −7.13 mm。9 组中，8 组在取样窗口内的 J3 后值为 180.00°，应先做 A 的验证。</p>
    <p class="small">取回执之前最后一次显示和回执后 0.32～1.65 秒内的末次显示。日志只在读数变化时推送。07:54 的完整断电另有人为移动，未并入本表。</p>
    </div><div>
    <div style="display:grid;grid-template-columns:62mm 1fr;gap:4.5mm;align-items:center">{fig('stop.png','原止挡局部，色带加粗。')}<div><h2>金属对合面几乎贴合</h2><p>J1 凸台 Z = 95.000<br>J23 下平面 Z = 95.025<br>法向间隙 0.025<br>投影重合 43.14 mm²</p></div></div>
    <h3>控制器读数与 CAD 存在矛盾</h3><p>按原装模型，把 J2 从 −75° 转到 −77.88°，仅止挡局部就产生约 140.08 mm³ 实体交叠。原版与改版 J1 单件模型都保留了此凸台。实际机型、加工尺寸、接触状态、零位偏置和传动松动都需要核对。</p>
    <p class="caution">禁止直接补 7.13 mm 垫片，也不能凭此写入 2.88° 零点修正。</p>
    <p class="small">08:02:41 工作台连接中断。08:56～08:58 的另一次复核中，64 次快照的最大回包年龄都饱和为 255 ms。至少一轴反馈不够新，尚不能确定具体关节。先恢复逐轴时效核验。</p></div></div>""")
    pg('03　/　独立肘托 A','用两块硬垫承重，保留独立的接触检测',f"""<div class="split" style="grid-template-columns:81mm 85mm 1fr;gap:6mm">
    <div>{fig('A.png','装配状态，拆分 0%。立柱、绿色调高块和斜面座相互贴合。上方 4 颗 M4 螺钉从顶面装入。')}</div>
    <div>{fig('A_cut.png','橙红色为压力薄膜，金色方块是承力垫。绿色板上有两个反射头，配套黑白片贴在大臂。')}
    <h3>接触位置</h3><p>J23 下沿金属面名义宽度 9 mm，硬垫宽 6 mm，居中时单侧余量只有 1.5 mm。检查铣削倒角、侧向偏差和线缆。不要让盖板、电机、相机受力。</p>
    <p class="small">按 CAD 坐标，底座安装面 Z = −24.5，J1 轴为 XY 原点，夹爪朝 +X。名义接触中心为 (−109.42，−20.00，125.96)。</p></div>
    <div><h2>主要尺寸</h2>
    {table(['部件','评审值'],[['A01 底脚','64 × 56 × 8'],['长槽及孔距','14 × 5.5，50 × 32'],['A03 立柱','34 × 29 × 110'],['A04 定厚块','8.5，可替换'],['A05 斜面头','44 × 30，16°'],['A07 硬垫','2 件，7 × 6 × 3.8'],['中心距安装面','150.46']])}
    <p>立柱与斜面头建议用金属件，耐磨垫选可换 POM 或 PEEK 试件。浅槽深 0.8，垫片外露 3.0，竖向防脱仍需校核。支座固定到同一刚性台面。</p>
    <p class="caution">薄膜引尾悬出约 19 mm，缺少固定和保护。软触头按受压齐平建模，自由高度与预压待定。此版不能直接加工。</p></div>
    </div>""")
    pg('04　/　折叠挡块 B','把小臂的折叠限位与肘托分开',f"""<div class="split" style="grid-template-columns:93mm 1fr">
    <div>{fig('B_in.png','B01 连接 J23 上沿，B02 贴近 J5A 金属腹板。原机透明显示。')}
    <div style="height:3mm"></div>{fig('B_exp.png','两枚 M3 与顶部接触片，示意拆分。','width:79mm;margin:auto')}</div>
    <div><h2>选装条件</h2><p>先排除 J2 支撑和测量误差。若 J3 在肘部可靠承重后仍会独立转动，才进入 B 的实物评审。它会随大臂运动，拆卸或改装都需要重新核验碰撞模型。</p>
    <div class="tight">{table(['位置或项目','名义设计'],[
    ['局部坐标','原点取 J3 轴心，u 沿 J3 指向 J2，v 沿 +Y，w 垂直上沿'],
    ['J23 安装平面','w = 23.5，v = 15.5～24.5'],
    ['拟设盲孔中心','(u，v) 为 (95，20) 和 (103，20)，轴向 −w'],
    ['孔位研究副本','圆柱 Ø2.5 × 8.5，未含钻尖、退刀与牙型'],
    ['接触片','11 × 3.5 × 1.5，支承面相对大臂倾斜 1°'],
    ['几何筛查','两处 Ø4.5 × 9.5 外包圆柱都在名义材料内']
    ])}</div>
    <p class="caution">几何容纳无法证明强度。旧目标会让 B02 整片进入对侧零件。不要拿评审副本给现件打孔。</p>
    <p class="small">落座状态下 J4 偏转 ±1° 的离散筛查已发现潜在干涉。若无法限制落座前的腕部姿态，应保留 A，暂缓 B。实物确认时还要检查原装孔、传动件、装配工具和线缆。</p></div></div>""")
    pg('05　/　上电核验','用三段重力方向识别错圈，单独检查底座偏航',f"""<div class="split" style="grid-template-columns:123mm 1fr">
    <div>{fig('C.png','T1 位于 J23，T2 位于 J5A，T3 位于 J6 固定壳体，均避开夹爪旋转端。')}
    <div class="tight">{table(['单轴偏移 7.2°','T1 方向差','T2 方向差','T3 方向差'],[['J1','0°','0°','0°'],['J2','7.20°','7.20°','7.20°'],['J3','0°','7.20°','7.20°'],['J4','0°','6.95°','6.95°'],['J5','0°','0°','7.20°']],'digits')}</div></div>
    <div><h2>只在静止的已知停靠位做判断</h2>
    <p>J1～J5 名义减速比 50∶1，电机一圈相当于关节 7.2°。独立读取三块三轴加速度计并标定安装姿态。必须比较完整三维方向向量，不能仅用表中的夹角大小区分 J3、J4。</p>
    <h3>模型能分辨到什么程度</h3><p>从名义 D1 姿态枚举 J2～J5 限位内的 812,888 个非零整圈组合。每个组合都至少有一块传感器的方向差达到 6.95°。这只验证理想刚体模型的可辨性，尚无实物误判率。</p>
    <h3>J1 另设方向基准</h3><p>J1 绕竖轴转动时，静态重力读数不会变化。设置两只反射头与黑白标记，名义间隙 1.1 mm。J1 偏 ±7.2° 时，标记横向移动约 11.6～11.9 mm。需评估串光、灰尘和错误表面的反射。</p>
    <p class="small">T1～T3 按 18 × 8 mm 定制小板预留。接触薄膜只检测受压趋势，不能独立证明可靠承重。J6 直驱，线束绕圈另查。</p></div>
    </div>""")
    pg('06　/　验证与放行','先做无动力复核，再决定是否制造承力件',f"""<div class="split">
    <div><h2>从实物上补齐四项证据</h2>
    <h3>01　建立几何基准</h3>
    <p>在可靠承托、危险能量隔离后检查止挡面与装配方向。用独立量具记录 J23 基准边相对安装台的角度、接触高度和横向位置。确认底座与托架的安装面高差。</p>
    <h3>02　先验证 A，再评估 B</h3>
    <p>先用空台定位纸和无动力装配检查件核对孔位与间隙。用独立加载治具检查刚度、压缩、抗滑和防脱。核实材料、重量、连接及载荷后，再确定正式承力尺寸。</p>
    <h3>03　同步修改停靠定义</h3>
    <p>主控默认目标、上电使能、工作台预设、回位策略和避碰几何须统一。先校准真实关节基准。不能在旧程序下安装 D1 并回位，也不能把软件限位向外扩大来消除告警。</p>
    <h3>04　单独验收传感器</h3>
    <p>检查逐轴回包年龄和时钟、传感器断线、光学错位、热漂与重复安装。离线注入错圈，验证冲突时始终拒绝自动运动。检测失败不得自动试转或写零点。</p></div>
    <div><h2>当前验证边界</h2>
    <div class="tight">{table(['项目','结果与限制'],[
    ['装配读回','1 个根装配，212 个叶节点，350 个实体。'],
    ['新增组件','共 32 个实体，分组件 STEP 已回读。螺钉外径与底孔之间有预期牙型占积。'],
    ['几何检查','核对局部接触面，并检查原装 180 个叶件和 13 组末端网格。未核完整线束、紧固工具与全部姿态。'],
    ['离散检查','固定 J1、J4～J6 的 16 个展开截面未发现新增包络穿越。不能代替连续路径验收。'],
    ['静力估算','按未称重的 URDF 作量级判断，J2 约 1.22 N·m，J3 约 1.00 N·m，A/B 反力约 8.5/9.0 N。禁止据此确定额定载荷。']
    ],'smalltable')}</div>
    <p class="ref">零件依据为视频款 Dummy-B v2 装配体和 J1、J23 单件 STEP。实测取自 zero_watch 和 arm_readback。元件与安全原理参照 <a href="https://www.analog.com/en/resources/app-notes/an-1057.html">ADI 倾角应用说明</a>、<a href="https://www.analog.com/en/products/adxl355.html">ADXL355</a>、<a href="https://www.vishay.com/docs/84395/designingvcnt2020.pdf">Vishay VCNT2020</a>、<a href="https://www.interlinkelectronics.com/downloads/datasheets/fsr-400-series-datasheet.pdf">FSR 400</a> 和 <a href="https://www.osha.gov/otm/section-4-safety-hazards/chapter-4">OSHA 机器人安全手册</a>。型号仅供原理样件评估。</p>
    <p class="caution">当前无独立安全联锁验收。禁止用于无人运动或悬空断电测试。</p>
    </div></div>""")
    return start+'\n'.join(pages)+'</body></html>'
