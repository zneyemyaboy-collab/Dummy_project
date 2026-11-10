"""工作台的视觉主题：测控台 HUD（viser 的 add_html 把这段样式注入页面）。

设计语言（11-06）：航天测控、飞控地面站的显示屏。用户否过两版：渐变键帽加黄黑警示条“像幼儿园”，
灰色细线极简“AI 味重”。这一版的科技感来自几何和数据读数，不来自大色块：
* 底色是深蓝黑，面板铺一层很淡的 22 px 坐标网格；三维背景和桌面网格是同一色调（scene.py）。
* 只有一个色相家族：电光蓝 = 目标、主操作、选中（和三维里的蓝色目标臂同义）；冰青 = HUD 线条
  （卡片角标、抬头刻线、读数窗）。琥珀只表示实测值和“这个键会让臂动”，绿、红只在状态灯和停止上。
* 几何：按键右下切角，急停两个对角都切；卡片四角是 HUD 角标，标题带英文代号（SYS、JNT…）；
  状态灯、步骤点都是方形 LED。发光只给细线和小灯（选中页签、推子、指针、LED），不给大面积。
* 关节读数是分段 LED 条：从零位点亮到实测（琥珀），蓝针 = 目标。
* 三维区是主屏：四角角标、上下刻度，顶上一条状态窗。框的颜色就是运动授权：锁定冰青、解锁琥珀、
  断连红色。这是这一版的记号，眼睛盯着三维时也知道臂现在能不能动，别改成纯装饰。
* 字体：拉丁字母与数字用 Times New Roman，中文回落到微软雅黑 UI。这是用户 10-15 的硬性要求，
  字号只能大不能小。viser 在元素上写死了系统字体，所以用元素级 !important 指定。

样式钩子：viser 的按钮没有自定义类名，这里用内联样式里的颜色变量区分角色（见
``app.KEY_COLORS``），用隐藏的 ``<i class="wb-keys wb-rN">`` 标记后面 N 个按钮排成一行。
按键的边框色、底色走 ``--wb-k-edge``、``--wb-k-fill`` 两个变量：切角那条斜边是背景渐变画的，
各种状态只改变量，斜边和直边就一起变。
``.cb6siu*``、``._3o7djo*`` 是 viser 1.1.1 的哈希类名，升级 viser 要重查。
"""

from __future__ import annotations

FONT_STACK = ('"Times New Roman", Times, "Microsoft YaHei UI", "Microsoft YaHei", '
              '"PingFang SC", serif')
KEY_ROWS = (2, 3, 4, 5)


def _nth(count, index, tail=""):
    """count 键行里第 index 个按钮（从 1 数）的选择器。"""
    return "div:has(> i.wb-r%d)%s%s" % (count, " + div" * index, tail)


def _row(count, tail=""):
    """count 键行里每个按钮的外层。"""
    return ", ".join(_nth(count, index, tail) for index in range(1, count + 1))


def _swatches(tail):
    return ":is(%s)" % ", ".join(
        "div:has(> i.wb-sw)%s%s" % (" + div" * index, tail) for index in range(1, max(KEY_ROWS) + 1))


_TIGHT_ICON = ' .mantine-Button-section[data-position="left"]'

# 切角斜边：从切掉的那个角起算，斜边离角 cut/√2，在那里画一条约 1.4 px 的线
_EDGE = ("linear-gradient(%s, transparent calc(var(--wb-cut) * .7071 - .5px), var(--wb-k-edge) 0 "
         "calc(var(--wb-cut) * .7071 + .9px), transparent 0) border-box")

_STYLE = """
<style>
:root, :root:root {
  --wb-font: __FONT__;
  --mantine-font-family: var(--wb-font) !important;
  --mantine-font-family-headings: var(--wb-font) !important;
  --mantine-font-size-xs: 15px !important;
  --mantine-font-size-sm: 15px !important;
  --mantine-font-size-md: 16px !important;
  --mantine-radius-xs: 0px !important;
  --mantine-radius-sm: 0px !important;
  --wb-ground: #060a10; --wb-panel: #0a121b; --wb-control: #0c1620; --wb-hover: #11202e; --wb-sunken: #03070b;
  --wb-line: #13222f; --wb-line-strong: #1d374c; --wb-edge: #2a5373;
  --wb-text: #e2eef8; --wb-text-2: #93abc1; --wb-text-3: #5f7a92;
  --wb-accent: #4aa3ff; --wb-accent-soft: rgba(74,163,255,.16); --wb-glow: rgba(74,163,255,.55);
  --wb-hud: #5cd0ff; --wb-hud-soft: rgba(92,208,255,.5); --wb-bracket: rgba(92,208,255,.8);
  --wb-amber: #ffad33; --wb-yellow: #f2c94c; --wb-green: #34d399; --wb-red: #ff5a5f;
  --wb-stop: #b3141c; --wb-stop-hover: #c91c25;
  --wb-cut: 8px;
  --mantine-color-body: var(--wb-ground) !important;
  --mantine-color-dark-7: var(--wb-ground) !important;
  --mantine-color-dark-6: var(--wb-control) !important;
  --mantine-color-default-border: var(--wb-line) !important;
  --mantine-color-dimmed: var(--wb-text-2) !important;
}
/* viser 在元素上写死了系统字体：元素级强制统一（图标为 SVG，不受影响）。 */
body, body *:not(svg):not(path) { font-family: var(--wb-font) !important;
  font-variant-numeric: tabular-nums lining-nums; }
body { background: var(--wb-ground) !important; --wb-frame: var(--wb-hud); }
body:has(.wb-hud.armed) { --wb-frame: var(--wb-amber); }
body:has(.wb-hud.fault) { --wb-frame: var(--wb-red); }
.mantine-Text-root, .mantine-InputWrapper-label, .mantine-Checkbox-label,
.mantine-Switch-label { font-size: 15px !important; letter-spacing: .02em !important; }
.mantine-Input-input, .mantine-NumberInput-input, .mantine-Select-input,
.mantine-TextInput-input { font-size: 15.5px !important; }
.mantine-Notification-title, .mantine-Notifications-root * { font-size: 15px !important; }
.mantine-Paper-root { border-color: var(--wb-line) !important; box-shadow: none !important; }
.mantine-ScrollArea-scrollbar { --scrollarea-scrollbar-size: 6px !important; background: transparent !important; }
.mantine-ScrollArea-thumb { background: var(--wb-edge) !important; border-radius: 0 !important; }

/* ---------- 面板：深蓝黑底 + 很淡的坐标网格 ---------- */
.cb6siu2 > .mantine-Paper-root { background-color: var(--wb-ground) !important; border-color: var(--wb-line-strong) !important;
  background-image: linear-gradient(rgba(92,208,255,.035) 1px, transparent 1px),
    linear-gradient(90deg, rgba(92,208,255,.035) 1px, transparent 1px) !important;
  background-size: 22px 22px !important; box-shadow: 0 14px 40px rgba(0,0,0,.55) !important; }
/* 抬头：左起一段冰青刻线，底色从左往右淡出 */
.cb6siu7 { height: 46px !important; position: relative; border-bottom: 1px solid var(--wb-line-strong) !important;
  background: linear-gradient(90deg, rgba(74,163,255,.13), rgba(74,163,255,0) 72%%), var(--wb-ground) !important; }
.cb6siu7::after { content: ""; position: absolute; left: 0; bottom: 0; width: 88px; height: 2px; background: var(--wb-hud);
  box-shadow: 0 0 8px var(--wb-hud-soft); pointer-events: none; }
.cb6siu7 .mantine-Text-root, .cb6siu7 span { font-size: 17px !important; font-weight: 400 !important;
  letter-spacing: .08em !important; color: var(--wb-text); }
.cb6siu1 { height: 4px !important; background: transparent !important; }
.cb6siu1 > div { display: none !important; }

/* ---------- 按键：右下切角，状态只改两个变量 ---------- */
.mantine-Button-root { --wb-k-edge: var(--wb-line-strong); --wb-k-fill: var(--wb-control);
  height: 36px !important; min-height: 36px; padding-inline: 8px !important; position: relative;
  border: 1px solid var(--wb-k-edge) !important; border-radius: 0 !important; box-shadow: none !important;
  clip-path: polygon(0 0, 100%% 0, 100%% calc(100%% - var(--wb-cut)), calc(100%% - var(--wb-cut)) 100%%, 0 100%%);
  background: __EDGE_BR__, var(--wb-k-fill) !important;
  color: var(--wb-text) !important; transition: border-color .12s ease, color .12s ease; }
.mantine-Button-root:hover { --wb-k-edge: var(--wb-edge); --wb-k-fill: var(--wb-hover); color: #fff !important; z-index: 1; }
.mantine-Button-root:active { --wb-k-fill: var(--wb-sunken); transform: none !important; }
.mantine-Button-root:focus-visible { outline: none; --wb-k-edge: var(--wb-accent); z-index: 2; }
.mantine-Button-root:disabled, .mantine-Button-root[data-disabled] { opacity: .42; cursor: not-allowed; }
.mantine-Button-label { font-size: 15px !important; font-weight: 400 !important; letter-spacing: .04em; overflow: visible; }
.mantine-Button-section { color: var(--wb-text-2); }
.mantine-Button-section[data-position="left"] { margin-inline-end: 6px !important; }
.mantine-Button-section > div { width: auto !important; height: auto !important; display: flex; align-items: center; }
/* viser 的图标是绝对定位，外层宽度一放开就塌成 0、压到文字上，所以让它回到文档流 */
.mantine-Button-section svg { position: static !important; transform: none !important; flex: none;
  width: 16px !important; height: 16px !important; stroke-width: 1.6; }
/* 角色染图标；悬停时边框也亮成角色色：琥珀 = 会让臂或夹爪动，绿 = 上电或连接，红 = 停止 */
.mantine-Button-root[style*="orange-filled"] .mantine-Button-section { color: var(--wb-amber); }
.mantine-Button-root[style*="green-filled"] .mantine-Button-section { color: var(--wb-green); }
.mantine-Button-root[style*="pink-filled"] .mantine-Button-section { color: var(--wb-red); }
.mantine-Button-root[style*="orange-filled"]:hover { --wb-k-edge: rgba(255,173,51,.7); }
.mantine-Button-root[style*="green-filled"]:hover { --wb-k-edge: rgba(52,211,153,.7); }
.mantine-Button-root[style*="pink-filled"]:hover { --wb-k-edge: rgba(255,90,95,.75); }

/* 主操作：一页一个。电光蓝描边、浅蓝底、左侧一道实色条。Mantine 默认样式不写 --button-bg，只能这样识别 */
.mantine-Button-root:not([style*="--button-bg"]), .mantine-Modal-content .mantine-Flex-root > .mantine-Button-root:last-child {
  --wb-k-edge: var(--wb-accent); --wb-k-fill: rgba(74,163,255,.17); color: #fff !important;
  box-shadow: inset 3px 0 0 var(--wb-accent), inset 0 0 16px rgba(74,163,255,.18) !important; }
.mantine-Button-root:not([style*="--button-bg"]):hover, .mantine-Modal-content .mantine-Flex-root > .mantine-Button-root:last-child:hover {
  --wb-k-edge: #7cc0ff; --wb-k-fill: rgba(74,163,255,.28); }
.mantine-Button-root:not([style*="--button-bg"]):active { --wb-k-fill: rgba(74,163,255,.1); }
.mantine-Button-root:not([style*="--button-bg"]) { height: 40px !important; }
.mantine-Button-root:not([style*="--button-bg"]) .mantine-Button-label { font-size: 16.5px !important; letter-spacing: .1em; }
.mantine-Button-root:not([style*="--button-bg"]) .mantine-Button-section { color: var(--wb-hud); }

/* 急停：钉在左栏顶部，全界面唯一的大面积红色，两个对角切角。overflow 放开是为了 sticky 生效，
   min-width 必须同时归零：这串祖先里有网格项，否则宽内容会把整个左栏撑开。 */
.mantine-ScrollArea-content div:has(button[style*="red-filled"]) { overflow: visible !important; min-width: 0 !important; }
div:has(> button[style*="red-filled"]) { position: sticky; top: 0; z-index: 20; background: var(--wb-ground); }
button[style*="red-filled"] { --wb-k-edge: #ff6b70; --wb-k-fill: var(--wb-stop); height: 46px !important; color: #fff !important;
  clip-path: polygon(var(--wb-cut) 0, 100%% 0, 100%% calc(100%% - var(--wb-cut)), calc(100%% - var(--wb-cut)) 100%%, 0 100%%, 0 var(--wb-cut));
  background: __EDGE_TL__, __EDGE_BR__, var(--wb-k-fill) !important; }
button[style*="red-filled"]:hover { --wb-k-edge: #ff8a8e; --wb-k-fill: var(--wb-stop-hover); }
button[style*="red-filled"]:active { --wb-k-fill: #8e1016; }
button[style*="red-filled"] .mantine-Button-label { font-size: 18px !important; font-weight: 600 !important; letter-spacing: .12em; }
button[style*="red-filled"] .mantine-Button-section { color: #fff; }
button[style*="red-filled"] .mantine-Button-section svg { width: 18px !important; height: 18px !important; }

/* ---------- 工具条：同一组按键排成一行，段与段之间留 4 px ---------- */
div:has(> div > i.wb-keys) { display: flex; flex-wrap: wrap; align-content: flex-start; column-gap: 4px;
  padding-inline: var(--mantine-spacing-xs); }
div:has(> div > i.wb-keys) > * { flex: 0 0 100%%; min-width: 0; box-sizing: border-box;
  margin-inline: 0 !important; padding-inline: 0 !important; max-width: 100%% !important; }
div:has(> i.wb-keys) { display: none !important; }
div:has(> div > i.wb-keys) .wb { margin-inline: 0; }
__R2__ { flex: 1 1 calc(50%% - 4px) !important; }
__R3__ { flex: 1 1 calc(33.33%% - 4px) !important; }
__R4__ { flex: 1 1 calc(25%% - 4px) !important; }
__R5__ { flex: 1 1 calc(20%% - 4px) !important; }
/* 四键、五键一行时每键只有约 85 px：收窄内边距和图标间距，“抓 25 mm”才不顶到切角 */
__TIGHT__ { padding-inline: 4px !important; }
__TIGHT_ICON__ { margin-inline-end: 4px !important; }
/* 色卡：方块实物色的小灯，选中的描蓝边、底下一道蓝线 */
__SWATCH__ { --wb-k-fill: var(--wb-control); color: var(--wb-text-2) !important; padding-inline: 0 !important; }
__SWATCH__:hover { --wb-k-fill: var(--wb-hover); color: var(--wb-text) !important; }
__SWATCH_LABEL__::before { content: ""; display: inline-block; width: 10px; height: 10px; margin-right: 7px;
  background: var(--button-bg); box-shadow: 0 0 0 1px rgba(255,255,255,.16), 0 0 6px var(--button-bg); }
__SWATCH_ICON__ { display: none !important; }
__SWATCH__:has(svg) { --wb-k-edge: var(--wb-accent); --wb-k-fill: rgba(74,163,255,.16); color: #fff !important; z-index: 2;
  box-shadow: inset 0 -2px 0 var(--wb-accent) !important; }
/* 小标题：冰青刻线 + 名称 + 向右淡出的细线 */
.wb-cap { display: flex; align-items: center; gap: 8px; font-size: 15px; color: var(--wb-text-2); letter-spacing: .04em; margin: 4px 0 6px; }
.wb-cap::before { content: ""; flex: none; width: 3px; height: 12px; background: var(--wb-hud); box-shadow: 0 0 6px var(--wb-hud-soft); }
.wb-cap::after { content: ""; flex: 1; height: 1px; background: linear-gradient(90deg, var(--wb-line-strong), transparent); }

/* ---------- 页签：分段，选中的底部一道蓝光 ---------- */
div:has(> [role="tab"]) { flex-wrap: nowrap !important; gap: 0; padding: 0 var(--mantine-spacing-xs); background: transparent !important;
  border-bottom: 1px solid var(--wb-line-strong); }
[role="tab"] { flex: 1 1 0 !important; max-width: none !important; min-width: 0; justify-content: center; position: relative; gap: 6px;
  height: 40px !important; padding: 0 2px !important; box-shadow: none !important; border-radius: 0; background: transparent !important;
  color: var(--wb-text-3) !important; opacity: 1 !important; font-weight: 400 !important; transition: color .12s ease; }
[role="tab"] + [role="tab"]::before { content: ""; position: absolute; left: 0; top: 13px; bottom: 13px; width: 1px;
  background: var(--wb-line-strong); }
[role="tab"] span { font-size: 15px !important; letter-spacing: .04em; }
[role="tab"]:hover { color: var(--wb-text) !important; }
[role="tab"][aria-selected="true"] { color: #fff !important; font-weight: 400 !important;
  background: linear-gradient(0deg, rgba(74,163,255,.2), rgba(74,163,255,0) 80%%) !important;
  box-shadow: inset 0 -2px 0 var(--wb-accent) !important; }
[role="tab"][aria-selected="true"] svg { color: var(--wb-hud); }
[role="tab"] svg { width: 16px !important; height: 16px !important; stroke-width: 1.6; }
/* 左栏五个页签放不下图标加文字，只留文字 */
div:has(> [role="tab"]:nth-child(5)) > [role="tab"] > :not(span) { display: none !important; }

/* ---------- 输入框与读数窗：读数用冰青 ---------- */
.mantine-Input-wrapper { --input-height: 34px !important; }
.mantine-Input-input { background: var(--wb-sunken) !important; border: 1px solid var(--wb-line-strong) !important;
  border-radius: 0 !important; box-shadow: none !important; color: var(--wb-text) !important; }
.mantine-Input-input:not(textarea) { height: 34px !important; min-height: 34px !important; }
.mantine-Input-input:focus, .mantine-Input-input:focus-within { border-color: var(--wb-accent) !important;
  box-shadow: 0 0 0 1px rgba(74,163,255,.3), 0 0 10px rgba(74,163,255,.22) !important; }
.mantine-Slider-root + .mantine-InputWrapper-root { width: 58px !important; }
.mantine-Slider-root + .mantine-InputWrapper-root .mantine-Input-input { text-align: right; padding-inline: 6px;
  height: 30px !important; min-height: 30px !important; color: var(--wb-hud) !important; }
.mantine-Checkbox-input { border-radius: 0 !important; background: var(--wb-sunken); border-color: var(--wb-edge) !important; }
.mantine-Checkbox-input:checked { background: var(--wb-accent-soft) !important; border-color: var(--wb-accent) !important;
  box-shadow: 0 0 8px rgba(74,163,255,.35); }
.mantine-Popover-dropdown, .mantine-Combobox-dropdown { background: var(--wb-panel) !important; border: 1px solid var(--wb-edge) !important;
  border-radius: 0 !important; box-shadow: 0 10px 30px rgba(0,0,0,.55) !important; }
.mantine-Combobox-option { border-radius: 0 !important; }
.mantine-Combobox-option:hover, .mantine-Combobox-option[data-combobox-selected] { background: var(--wb-accent-soft) !important; }

/* ---------- 推子：细轨，蓝条微光，竖条滑块 ---------- */
div[style*="width: 7.25em"]:has(+ div .mantine-Slider-root) { width: 5.6em !important; }
.mantine-Slider-mark, .mantine-Slider-markLabel, .mantine-Slider-markWrapper { display: none !important; }
.mantine-Slider-root { --slider-size: 2px !important; }
.mantine-Slider-track::before { background: var(--wb-line-strong) !important; box-shadow: none !important; border-radius: 0 !important; }
.mantine-Slider-bar { background: var(--wb-accent) !important; box-shadow: 0 0 6px var(--wb-glow) !important; border-radius: 0 !important; }
.mantine-Slider-thumb { width: 6px !important; height: 18px !important; border-radius: 0 !important; background: #eaf5ff !important;
  border: 0 !important; box-shadow: 0 0 0 1px var(--wb-ground), 0 0 10px var(--wb-glow) !important; }
.mantine-Slider-thumb:hover { background: #fff !important; }
.mantine-Slider-root[data-disabled] .mantine-Slider-bar { background: var(--wb-edge) !important; box-shadow: none !important; }

/* ---------- 折叠：刻线 + 标题 + 细线，不是卡片 ---------- */
._3o7djo0 { background: transparent !important; border: 0 !important; border-top: 1px solid var(--wb-line) !important;
  border-radius: 0 !important; margin: 6px 0 0 !important; padding-top: 0 !important; box-shadow: none !important; overflow: hidden; }
._3o7djo0 > div:nth-child(3) { display: none !important; }
._3o7djo1 { position: static !important; transform: none !important; width: 100%% !important; box-sizing: border-box; display: flex !important;
  align-items: center; justify-content: flex-start; gap: 10px; min-height: 38px; padding: 0 var(--mantine-spacing-xs) !important;
  margin: 0 !important; background: transparent !important; border: 0 !important; font-size: 15px !important; font-weight: 400 !important;
  letter-spacing: .06em; color: var(--wb-text-2); cursor: pointer; }
._3o7djo1::before { content: ""; flex: none; width: 3px; height: 12px; background: var(--wb-edge); }
._3o7djo1 > svg { margin-left: auto; }
._3o7djo1:hover { color: var(--wb-text); }
._3o7djo1:hover::before { background: var(--wb-hud); box-shadow: 0 0 6px var(--wb-hud-soft); }

/* ---------- 三维主屏：角标、刻度和状态窗，颜色跟运动授权（--wb-frame） ---------- */
.cb6siu4::before, .cb6siu4::after { content: ""; position: absolute; pointer-events: none; z-index: 2; }
.cb6siu4::before { --wb-b: linear-gradient(var(--wb-frame), var(--wb-frame)); inset: 10px;
  background-image: var(--wb-b), var(--wb-b), var(--wb-b), var(--wb-b), var(--wb-b), var(--wb-b), var(--wb-b), var(--wb-b);
  background-size: 26px 2px, 2px 26px, 26px 2px, 2px 26px, 26px 2px, 2px 26px, 26px 2px, 2px 26px;
  background-position: left top, left top, right top, right top, left bottom, left bottom, right bottom, right bottom;
  background-repeat: no-repeat; filter: drop-shadow(0 0 3px var(--wb-frame)); }
.cb6siu4::after { inset: 10px 44px; opacity: .34;
  background: repeating-linear-gradient(90deg, var(--wb-frame) 0 1px, transparent 1px 12px) left top / 100%% 5px no-repeat,
    repeating-linear-gradient(90deg, var(--wb-frame) 0 1px, transparent 1px 12px) left bottom / 100%% 5px no-repeat; }
.wb-hud { position: fixed; top: 8px; left: 376px; right: 346px; z-index: 3; display: flex; justify-content: center; pointer-events: none; }
.wb-hud .strip { display: flex; align-items: center; gap: 10px; max-width: calc(100%% - 76px); box-sizing: border-box; padding: 4px 16px 5px;
  white-space: nowrap; overflow: hidden; font-size: 15px; letter-spacing: .05em; color: var(--wb-text);
  background: rgba(6,10,16,.82); border-bottom: 2px solid var(--wb-frame);
  clip-path: polygon(0 0, 100%% 0, 100%% calc(100%% - 9px), calc(100%% - 9px) 100%%, 9px 100%%, 0 calc(100%% - 9px)); }
.wb-hud .code { font-style: normal; font-size: 12px; letter-spacing: .18em; color: var(--wb-frame); }
.wb-hud .led { flex: none; width: 8px; height: 8px; background: var(--wb-frame); box-shadow: 0 0 7px var(--wb-frame); }
.wb-hud .state { color: var(--wb-frame); }
.wb-hud .sep { flex: none; width: 1px; height: 13px; background: var(--wb-edge); }
.wb-hud .busy { overflow: hidden; text-overflow: ellipsis; color: var(--wb-text-2); }

/* ---------- 其他 ---------- */
/* 通知排在主屏状态窗下面，别盖住“运动已解锁” */
.mantine-Notifications-root { top: 52px !important; }
/* 通知原地淡入。默认从左滑入，动画途中盖在左栏上，这时点急停或页签会点到通知。 */
.mantine-Notification-root { transform: none !important; background: var(--wb-panel) !important; border: 1px solid var(--wb-line-strong);
  border-radius: 0 !important; box-shadow: inset 0 2px 0 var(--wb-accent), 0 8px 24px rgba(0,0,0,.5); }
.mantine-Modal-content { background: var(--wb-panel) !important; border: 1px solid var(--wb-line-strong); border-radius: 0 !important;
  box-shadow: inset 0 2px 0 var(--wb-accent), 0 18px 60px rgba(0,0,0,.6) !important; }
.mantine-Modal-header { background: transparent !important; }
.mantine-Tooltip-tooltip { background: var(--wb-panel) !important; color: var(--wb-text) !important; border: 1px solid var(--wb-edge);
  border-radius: 0 !important; font-size: 14px !important; }
.mantine-Progress-root { background: var(--wb-line) !important; border-radius: 0 !important; }
.mantine-Progress-section { border-radius: 0 !important; box-shadow: 0 0 8px rgba(255,173,51,.45); }

/* ---------- 读数卡：HUD 面板，四角角标，标题带代号 ---------- */
.wb { font-size: 15px; color: var(--wb-text); line-height: 1.45; margin-inline: var(--mantine-spacing-xs); min-width: 0; overflow-wrap: anywhere; }
.wb .num { font-variant-numeric: tabular-nums lining-nums; }
.wb .muted { color: var(--wb-text-3); }
.wb .card { --wb-b: linear-gradient(var(--wb-bracket), var(--wb-bracket));
  position: relative; margin: 8px 0 2px; padding: 9px 11px 11px; border: 1px solid var(--wb-line); background-color: rgba(10,20,31,.78);
  background-image: var(--wb-b), var(--wb-b), var(--wb-b), var(--wb-b), var(--wb-b), var(--wb-b), var(--wb-b), var(--wb-b);
  background-size: 10px 1px, 1px 10px, 10px 1px, 1px 10px, 10px 1px, 1px 10px, 10px 1px, 1px 10px;
  background-position: left top, left top, right top, right top, left bottom, left bottom, right bottom, right bottom;
  background-repeat: no-repeat; background-origin: border-box; }
.wb .title { display: flex; justify-content: space-between; align-items: center; gap: 8px; font-size: 14px; font-weight: 400;
  letter-spacing: .06em; color: var(--wb-text-2); margin-bottom: 9px; padding-bottom: 7px; border-bottom: 1px solid var(--wb-line);
  background: linear-gradient(var(--wb-hud), var(--wb-hud)) left bottom / 28px 1px no-repeat; }
.wb .title .name { display: inline-flex; align-items: baseline; gap: 7px; color: var(--wb-text); font-size: 15px; }
.wb .title .code { font-style: normal; font-size: 12px; letter-spacing: .18em; color: var(--wb-hud); opacity: .8; }
.wb .title svg { align-self: center; width: 15px; height: 15px; fill: none; stroke: var(--wb-hud); stroke-width: 1.6;
                 stroke-linecap: round; stroke-linejoin: round; }
.wb .pill { font-size: 13.5px; letter-spacing: .03em; }
.wb .lights { display: grid; grid-template-columns: minmax(0, 1fr) minmax(0, 1fr); gap: 6px; }
.wb .light { display: flex; align-items: baseline; gap: 8px; min-width: 0; white-space: nowrap; padding: 5px 8px;
             background: var(--wb-sunken); border: 1px solid var(--wb-line); }
.wb .led { flex: none; align-self: center; width: 7px; height: 7px; background: currentColor; box-shadow: 0 0 6px currentColor; }
.wb .light .k { font-size: 14px; color: var(--wb-text-3); }
.wb .light .v { margin-left: auto; font-size: 16px; overflow: hidden; text-overflow: ellipsis; }
.wb .foot { margin-top: 8px; font-size: 13.5px; color: var(--wb-text-3); letter-spacing: .02em; }
.wb .banner { display: flex; align-items: center; gap: 8px; font-size: 16px; margin-bottom: 8px; padding: 5px 8px;
              border-left: 2px solid currentColor; background: linear-gradient(90deg, rgba(92,208,255,.08), transparent); }
.wb .banner i { width: 7px; height: 7px; background: currentColor; box-shadow: 0 0 6px currentColor; flex: none; }
.wb .banner span { color: var(--wb-text); }
.wb .grid { display: grid; grid-template-columns: minmax(0, 1fr) minmax(0, 1fr); gap: 6px; margin-bottom: 9px; }
.wb .tile { padding: 4px 8px 5px; background: var(--wb-sunken); border: 1px solid var(--wb-line); min-width: 0; }
.wb .tile .k { font-size: 13px; color: var(--wb-text-3); letter-spacing: .03em; }
.wb .tile .v { font-size: 15.5px; }
.wb .dot { display: inline-block; width: 7px; height: 7px; margin-right: 7px; vertical-align: 2px;
           background: currentColor; box-shadow: 0 0 5px currentColor; }
.wb .alert { margin-top: 8px; padding: 6px 9px; font-size: 14px; background: rgba(179,20,28,.16);
             border: 1px solid rgba(255,90,95,.38); border-left: 3px solid var(--wb-red); color: #ffc1c3; }
.wb table { width: 100%%; border-collapse: collapse; }
.wb td { padding: 5px 2px; }
.wb tr + tr td { border-top: 1px solid rgba(29,55,76,.5); }
.wb td.j { width: 30px; color: var(--wb-hud); font-size: 15.5px; letter-spacing: .03em; }
.wb td.v { text-align: right; width: 84px; font-size: 17px; }
.wb td.d { text-align: right; width: 50px; font-size: 13.5px; color: #4f6a82; }
.wb tr.moving td.d { color: var(--wb-accent); }
.wb tr.near td.v { color: var(--wb-yellow); }
/* 分段 LED 条：暗格是全行程，从零位点亮到实测（琥珀），亮针 = 实测，蓝针 = 目标 */
.wb .bar { position: relative; height: 14px; margin: 0 4px; }
.wb .bar .seg { position: absolute; left: 0; right: 0; top: 3px; bottom: 3px; background: rgba(92,208,255,.14);
  -webkit-mask: repeating-linear-gradient(90deg, #000 0 3px, transparent 3px 5px);
  mask: repeating-linear-gradient(90deg, #000 0 3px, transparent 3px 5px); }
.wb .bar .fill { position: absolute; top: 0; bottom: 0; background: var(--wb-amber); opacity: .85; }
.wb tr.near .bar .fill { background: var(--wb-yellow); }
.wb .bar .zero { position: absolute; top: 0; bottom: 0; width: 1px; margin-left: -.5px; background: var(--wb-text-2); }
.wb .bar .act { position: absolute; top: -1px; bottom: -1px; width: 2px; margin-left: -1px; background: #ffd9a0;
                box-shadow: 0 0 6px var(--wb-amber); }
.wb .bar .tgt { position: absolute; top: -3px; bottom: -3px; width: 2px; margin-left: -1px; background: var(--wb-accent);
                box-shadow: 0 0 6px var(--wb-glow); }
.wb .key { font-size: 12.5px; letter-spacing: .04em; color: var(--wb-text-3); }
.wb .key i { display: inline-block; width: 8px; height: 8px; margin: 0 4px 0 8px; vertical-align: 0; }
.wb .axes { display: grid; grid-template-columns: 62px repeat(3, minmax(0, 1fr)); column-gap: 6px; align-items: baseline; }
.wb .axes + .axes { margin-top: 7px; }
.wb .axes .k { font-size: 13.5px; color: var(--wb-text-2); line-height: 1.15; }
.wb .axes .k small { display: block; font-size: 12px; color: var(--wb-text-3); }
.wb .ax { display: flex; align-items: baseline; justify-content: space-between; gap: 4px; padding: 3px 5px 4px;
          background: var(--wb-sunken); border: 1px solid var(--wb-line); border-bottom-color: var(--wb-line-strong); }
.wb .ax i { font-style: normal; font-size: 12.5px; }
.wb .ax b { font-size: 15.5px; font-weight: 400; }
.wb .kv { display: grid; grid-template-columns: 104px minmax(0, 1fr); column-gap: 8px; row-gap: 5px; align-items: baseline; }
.wb .kv .k { color: var(--wb-text-3); font-size: 13.5px; }
.wb .kv .v { font-size: 16px; white-space: pre-wrap; }
.wb .legend { display: grid; grid-template-columns: minmax(0, 1fr) minmax(0, 1fr); gap: 5px 10px; font-size: 13.5px; }
.wb .sw { display: inline-block; width: 18px; height: 3px; margin-right: 7px; vertical-align: 3px; }
.wb .task-head { display: flex; align-items: baseline; gap: 10px; font-size: 16px; }
.wb .task-head .state { font-size: 13.5px; }
.wb .task-head .time { margin-left: auto; font-size: 13.5px; color: var(--wb-hud); }
.wb .steps { list-style: none; padding: 0; margin: 8px 0 0 0; }
.wb .steps li { position: relative; padding: 0 0 8px 20px; font-size: 15px; }
.wb .steps li:before { content: ""; position: absolute; left: 4px; top: 16px; bottom: -3px; width: 1px; background: var(--wb-line-strong); }
.wb .steps li:last-child:before { display: none; }
.wb .steps .ic { position: absolute; left: 0; top: 6px; width: 9px; height: 9px;
                 border: 1px solid var(--wb-text-3); box-sizing: border-box; }
.wb .steps .done .ic { background: var(--wb-green); border-color: var(--wb-green); box-shadow: 0 0 5px rgba(52,211,153,.6); }
.wb .steps .run .ic { background: var(--wb-accent); border-color: var(--wb-accent); box-shadow: 0 0 6px var(--wb-glow); }
.wb .steps .fail .ic { background: var(--wb-red); border-color: var(--wb-red); box-shadow: 0 0 6px rgba(255,90,95,.6); }
.wb .steps .done { color: var(--wb-text-2); } .wb .steps .todo { color: var(--wb-text-3); }
.wb .scope { width: 100%%; max-width: 400px; display: block; margin: 6px 0; }
.wb .log { font-size: 14px; line-height: 1.55; max-height: 68vh; overflow: auto; white-space: pre-wrap; }
.wb .log .t { color: var(--wb-text-3); margin-right: 8px; }
/* 没有标题的按钮组占满整行：viser 留着空标题列，确认弹窗的按钮会窄一截。 */
div:has(> p > label:empty) { display: none !important; }
@media (prefers-reduced-motion: reduce) { .mantine-Button-root, [role="tab"] { transition: none !important; } }
</style>
"""

STYLE = (_STYLE.replace("%%", "%").replace("__FONT__", FONT_STACK)
         .replace("__EDGE_TL__", _EDGE % "135deg").replace("__EDGE_BR__", _EDGE % "315deg")
         .replace("__R2__", _row(2)).replace("__R3__", _row(3)).replace("__R4__", _row(4)).replace("__R5__", _row(5))
         .replace("__TIGHT_ICON__", ":is(%s, %s)" % (_row(4, _TIGHT_ICON), _row(5, _TIGHT_ICON)))
         .replace("__TIGHT__", ":is(%s, %s)" % (_row(4, " button"), _row(5, " button")))
         .replace("__SWATCH_LABEL__", _swatches(" .mantine-Button-label"))
         .replace("__SWATCH_ICON__", _swatches(" .mantine-Button-section"))
         .replace("__SWATCH__", _swatches(" button")))
