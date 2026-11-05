"""工作台的视觉主题：工业控制台（viser 的 add_html 把这段样式注入页面）。

设计语言（2026-11-05）：面板是阳极氧化的深色金属，控件是实物。
* 字体：拉丁字母与数字用 Times New Roman，中文回落到微软雅黑 UI。这是用户 10-15 的硬性要求，
  字号只能大不能小。viser 在元素上写死了系统字体，所以用元素级 !important 指定。
* 按键是键帽：上亮下暗的渐变、顶边高光、按下下沉。键帽底部的指示灯条表示功能：
  琥珀 = 会让臂或夹爪动，绿 = 上电 / 连接，蓝 = 查询，红 = 停止，无灯 = 普通操作。
* 一页只有一个主操作，是琥珀色大键。急停外面围一圈黄黑警示框，和实物急停箱一样。
* 滑块是调音台推子，蓝色 = 目标值，和蓝色目标臂同色。读数窗是凹进去的。
* 轴向配色跟 3D 坐标轴一致：X 红、Y 绿、Z 蓝。

样式钩子：viser 的按钮没有自定义类名，这里用内联样式里的颜色变量区分角色（见
``app.KEY_COLORS``），用隐藏的 ``<i class="wb-keys wb-rN">`` 标记后面 N 个按钮排成一行。
``.cb6siu*``、``._3o7djo*`` 是 viser 1.1.1 的哈希类名，升级 viser 要重查。
"""

from __future__ import annotations

FONT_STACK = ('"Times New Roman", Times, "Microsoft YaHei UI", "Microsoft YaHei", '
              '"PingFang SC", serif')


def _following(marker, count, tail=""):
    """标记后面第 1～count 个兄弟节点的选择器。"""
    return ", ".join("div:has(> i.%s)%s%s" % (marker, " + div" * (index + 1), tail) for index in range(count))


def _tiles(tail):
    """三键、四键行里的元素。包一层 :is()，后面才能接选择器。"""
    return ":is(%s, %s)" % (_following("wb-r3:not(.wb-sw)", 3, tail), _following("wb-r4:not(.wb-sw)", 4, tail))


_STYLE = """
<style>
:root, :root:root {
  --wb-font: __FONT__;
  --mantine-font-family: var(--wb-font) !important;
  --mantine-font-family-headings: var(--wb-font) !important;
  --mantine-font-size-xs: 15px !important;
  --mantine-font-size-sm: 15px !important;
  --mantine-font-size-md: 16px !important;
  --mantine-radius-xs: 6px !important;
  --mantine-radius-sm: 7px !important;
  --wb-panel: #12161a; --wb-well: #0a0d10; --wb-card: #191e24; --wb-line: #2a3138; --wb-edge: #05070a;
  --wb-text: #eceff2; --wb-muted: #98a2ad;
  --wb-amber: #f2a93b; --wb-green: #3fd07a; --wb-blue: #5aa9ff; --wb-red: #f4635b;
  --mantine-color-body: var(--wb-panel) !important;
  --mantine-color-dark-7: var(--wb-panel) !important;
  --mantine-color-dark-6: var(--wb-card) !important;
  --mantine-color-default-border: var(--wb-line) !important;
  --mantine-color-dimmed: #b9c1c9 !important;
}
/* viser 在元素上写死了系统字体：元素级强制统一（图标为 SVG，不受影响）。 */
body, body *:not(svg):not(path) { font-family: var(--wb-font) !important;
  font-variant-numeric: tabular-nums lining-nums; }
.mantine-Text-root, .mantine-InputWrapper-label, .mantine-Checkbox-label,
.mantine-Switch-label { font-size: 15px !important; letter-spacing: .02em !important; }
.mantine-Input-input, .mantine-NumberInput-input, .mantine-Select-input,
.mantine-TextInput-input { font-size: 15.5px !important; }
.mantine-Notification-title, .mantine-Notifications-root * { font-size: 15px !important; }
.mantine-Paper-root { border-color: var(--wb-line) !important; }

/* ---------- 面板抬头 ---------- */
.cb6siu7 { height: 50px !important; background: linear-gradient(180deg, #1c2127, #12161a) !important;
  border-bottom: 1px solid var(--wb-edge) !important; box-shadow: 0 1px 0 rgba(255,255,255,.04); }
.cb6siu7 .mantine-Text-root, .cb6siu7 span { font-size: 17px !important; font-weight: 700 !important;
  letter-spacing: .05em !important; color: #f4f6f8; }
.cb6siu1 { height: 4px !important; background: transparent !important; }
.cb6siu1 > div { display: none !important; }

/* ---------- 键帽 ---------- */
.mantine-Button-root { --wb-tone: #b4bdc6; height: 42px !important; min-height: 42px; padding-inline: 10px !important;
  position: relative; border: 1px solid var(--wb-edge) !important; border-radius: 8px !important;
  background: linear-gradient(180deg, #363e48 0%%, #2a313a 45%%, #20262d 100%%) !important; color: var(--wb-text) !important;
  box-shadow: inset 0 1px 0 rgba(255,255,255,.11), inset 0 -1px 0 rgba(0,0,0,.35), 0 2px 3px rgba(0,0,0,.45) !important;
  transition: filter .12s ease, box-shadow .12s ease, transform .05s ease; }
.mantine-Button-root:hover { filter: brightness(1.14); }
.mantine-Button-root:active { transform: translateY(1px) !important;
  box-shadow: inset 0 2px 5px rgba(0,0,0,.55), 0 0 0 rgba(0,0,0,0) !important; }
.mantine-Button-root:focus-visible { outline: 2px solid var(--wb-amber); outline-offset: 1px; }
.mantine-Button-root:disabled, .mantine-Button-root[data-disabled] { filter: saturate(.25) brightness(.62);
  cursor: not-allowed; transform: none !important; }
.mantine-Button-label { font-size: 15px !important; font-weight: 500 !important; letter-spacing: .04em; overflow: visible; }
.mantine-Button-section { color: var(--wb-tone); }
.mantine-Button-section[data-position="left"] { margin-inline-end: 7px !important; }
.mantine-Button-section > div { width: auto !important; height: auto !important; display: flex; align-items: center; }
/* viser 的图标是绝对定位，外层宽度一放开就塌成 0、压到文字上，所以让它回到文档流 */
.mantine-Button-section svg { position: static !important; transform: none !important; flex: none;
  width: 18px !important; height: 18px !important; stroke-width: 1.9; }

/* 指示灯条：灯色就是功能 */
.mantine-Button-root[style*="orange-filled"] { --wb-tone: var(--wb-amber); }
.mantine-Button-root[style*="green-filled"] { --wb-tone: var(--wb-green); }
.mantine-Button-root[style*="blue-filled"] { --wb-tone: var(--wb-blue); }
.mantine-Button-root[style*="pink-filled"] { --wb-tone: var(--wb-red); }
.mantine-Button-root[style*="orange-filled"]::after, .mantine-Button-root[style*="green-filled"]::after,
.mantine-Button-root[style*="blue-filled"]::after, .mantine-Button-root[style*="pink-filled"]::after {
  content: ""; position: absolute; left: 22%%; right: 22%%; bottom: 3px; height: 2px; border-radius: 2px;
  background: var(--wb-tone); box-shadow: 0 0 6px var(--wb-tone); opacity: .95; }

/* 主操作：一页一个 */
.mantine-Button-root:not([style*="--button-bg"]) { height: 50px !important;
  background: linear-gradient(180deg, #ffcb7a 0%%, #f5ae42 42%%, #e4901f 100%%) !important; color: #231503 !important;
  border-color: #7a4a0c !important;
  box-shadow: inset 0 1px 0 rgba(255,255,255,.55), inset 0 -2px 0 rgba(120,70,0,.35), 0 3px 12px rgba(242,169,59,.28) !important; }
.mantine-Button-root:not([style*="--button-bg"]) .mantine-Button-label {
  font-size: 16.5px !important; font-weight: 700 !important; letter-spacing: .08em; }
.mantine-Button-root:not([style*="--button-bg"]) .mantine-Button-section { color: #231503; }
.mantine-Modal-content .mantine-Flex-root > .mantine-Button-root:last-child {
  background: linear-gradient(180deg, #ffcb7a 0%%, #f5ae42 42%%, #e4901f 100%%) !important; color: #231503 !important;
  border-color: #7a4a0c !important; }

/* 急停：红色大键，外面围一圈黄黑警示框 */
.mantine-ScrollArea-content div:has(button[style*="red-filled"]) { overflow: visible !important; }
div:has(> button[style*="red-filled"]) { position: sticky; top: 8px; z-index: 20; padding: 4px !important;
  margin-bottom: 8px; border-radius: 12px; box-shadow: 0 0 0 1px #000, 0 6px 16px rgba(0,0,0,.55);
  background: repeating-linear-gradient(-45deg, #f2c12e 0 10px, #15171a 10px 20px); }
button[style*="red-filled"] { height: 54px !important; border-color: #4f0c09 !important; border-radius: 8px !important;
  background: radial-gradient(120%% 150%% at 50%% -20%%, #ff7a6e 0%%, #e0322a 52%%, #a91a15 100%%) !important;
  box-shadow: inset 0 1px 0 rgba(255,255,255,.35), inset 0 -3px 0 rgba(0,0,0,.28) !important; color: #fff !important; }
button[style*="red-filled"] .mantine-Button-label { font-size: 18px !important; font-weight: 700 !important;
  letter-spacing: .08em; text-shadow: 0 1px 2px rgba(0,0,0,.45); }
button[style*="red-filled"] .mantine-Button-section { color: #fff; }
button[style*="red-filled"] .mantine-Button-section svg { width: 22px !important; height: 22px !important; }

/* ---------- 按键行 ---------- */
div:has(> div > i.wb-keys) { display: flex; flex-wrap: wrap; column-gap: 6px; align-content: flex-start;
  padding-inline: var(--mantine-spacing-xs); }
div:has(> div > i.wb-keys) > * { flex: 0 0 100%%; min-width: 0; box-sizing: border-box;
  margin-inline: 0 !important; padding-inline: 0 !important; max-width: 100%% !important; }
div:has(> i.wb-keys) { display: none !important; }
div:has(> div > i.wb-keys) .wb { margin-inline: 0; }
__R2__ { flex: 1 1 calc(50%% - 6px) !important; }
__R3__ { flex: 1 1 calc(33.33%% - 6px) !important; }
__R4__ { flex: 1 1 calc(25%% - 6px) !important; }
__R5__ { flex: 1 1 calc(20%% - 6px) !important; }
/* 三键、四键行做成方形按键：图标在上、文字在下 */
__TILE__ { height: 62px !important; padding-inline: 2px !important; }
__TILE_INNER__ { flex-direction: column; justify-content: center; gap: 4px; height: 100%%; }
__TILE_LABEL__ { height: auto !important; }
__TILE_ICON__ { margin: 0 !important; }
__TILE_ICON__ svg { width: 20px !important; height: 20px !important; }
__R5B__ { height: 38px !important; padding-inline: 2px !important; }
/* 色卡：真实方块的颜色，选中的带勾和亮框 */
__SWATCH__ { height: 44px !important; padding-inline: 0 !important; background: var(--button-bg) !important;
  color: #10151a !important; filter: saturate(.72) brightness(.82);
  box-shadow: inset 0 1px 0 rgba(255,255,255,.4), inset 0 -10px 14px rgba(0,0,0,.2), 0 2px 3px rgba(0,0,0,.5) !important; }
__SWATCH__:has(svg) { filter: none; outline: 2px solid #fff; outline-offset: 1px; }
__SWATCH_LABEL__ { font-weight: 700 !important; }
__SWATCH_ICON__ { color: #10151a; margin-inline-end: 3px !important; }
.wb-cap { font-size: 15px; color: #a7b0b9; letter-spacing: .02em; margin: 2px 0 6px; }

/* ---------- 页签 ---------- */
div:has(> [role="tab"]) { flex-wrap: nowrap !important; gap: 2px; padding: 5px 6px 0; background: #0d1014 !important;
  border-bottom: 1px solid var(--wb-edge); box-shadow: inset 0 -1px 0 rgba(255,255,255,.03); }
[role="tab"] { flex: 1 1 0 !important; max-width: none !important; min-width: 0; justify-content: center; position: relative; gap: 6px;
  height: 40px !important; padding: 0 4px !important; box-shadow: none !important; border-radius: 8px 8px 0 0;
  color: var(--wb-muted) !important; opacity: 1 !important; font-weight: 500 !important;
  transition: color .12s ease, background .12s ease; }
[role="tab"] span { font-size: 15px !important; letter-spacing: .03em; }
[role="tab"]:hover { color: var(--wb-text) !important; background: rgba(255,255,255,.04) !important; }
[role="tab"][aria-selected="true"] { color: #fff !important; font-weight: 600 !important;
  background: linear-gradient(180deg, #2a313a, #171b20) !important; box-shadow: inset 0 1px 0 rgba(255,255,255,.06) !important; }
[role="tab"][aria-selected="true"]::before { content: ""; position: absolute; left: 12px; right: 12px; top: 0; height: 2px;
  border-radius: 0 0 2px 2px; background: var(--wb-amber); box-shadow: 0 0 8px var(--wb-amber); }
[role="tab"][aria-selected="true"] svg { color: var(--wb-amber); }
[role="tab"] svg { width: 20px !important; height: 20px !important; }
/* 左栏五个页签：图标在上、文字在下 */
div:has(> [role="tab"]:nth-child(5)) > [role="tab"] { flex-direction: column; height: 62px !important; gap: 3px; }
div:has(> [role="tab"]:nth-child(5)) > [role="tab"] > :not(span) { margin: 0 !important; }

/* ---------- 输入框与读数窗 ---------- */
.mantine-Input-wrapper { --input-height: 36px !important; }
.mantine-Input-input { background: var(--wb-well) !important; border: 1px solid var(--wb-line) !important;
  border-radius: 6px !important; box-shadow: inset 0 1px 3px rgba(0,0,0,.7); }
.mantine-Input-input:not(textarea) { height: 34px !important; min-height: 34px !important; }
.mantine-Input-input:focus, .mantine-Input-input:focus-within { border-color: var(--wb-amber) !important;
  box-shadow: 0 0 0 2px rgba(242,169,59,.2); }
.mantine-Slider-root + .mantine-InputWrapper-root { width: 58px !important; }
.mantine-Slider-root + .mantine-InputWrapper-root .mantine-Input-input { color: #a9d0ff; text-align: right; padding-inline: 6px;
  height: 30px !important; min-height: 30px !important; }

/* ---------- 推子 ---------- */
div[style*="width: 7.25em"]:has(+ div .mantine-Slider-root) { width: 5.6em !important; }
.mantine-Slider-mark, .mantine-Slider-markLabel, .mantine-Slider-markWrapper { display: none !important; }
.mantine-Slider-root { --slider-size: 6px !important; }
.mantine-Slider-track::before { background: var(--wb-well) !important;
  box-shadow: inset 0 1px 2px #000, 0 1px 0 rgba(255,255,255,.07); }
.mantine-Slider-bar { background: linear-gradient(90deg, #255a9e, #5aa9ff) !important; box-shadow: 0 0 6px rgba(90,169,255,.35); }
.mantine-Slider-thumb { width: 14px !important; height: 24px !important; border-radius: 4px !important;
  border: 1px solid var(--wb-edge) !important; box-shadow: 0 2px 4px rgba(0,0,0,.65) !important;
  background: linear-gradient(180deg, #f4f6f8 0%%, #c4cbd2 44%%, #4c555f 48%%, #4c555f 52%%, #c4cbd2 56%%, #e2e6ea 100%%) !important; }

/* ---------- 折叠抽屉 ---------- */
._3o7djo0 { background: linear-gradient(180deg, #191e24, #15191e) !important; border: 1px solid var(--wb-line) !important;
  border-radius: 9px !important; margin-top: 6px !important; margin-bottom: 8px !important; padding-top: 0 !important;
  box-shadow: inset 0 1px 0 rgba(255,255,255,.04); overflow: hidden; }
._3o7djo0 > div:nth-child(3) { display: none !important; }
._3o7djo1 { position: static !important; transform: none !important; width: 100%% !important; box-sizing: border-box; display: flex !important;
  align-items: center; justify-content: space-between; min-height: 40px; padding: 0 12px !important; margin: 0 !important;
  background: transparent !important; border: 0 !important; font-size: 15px !important; font-weight: 600 !important;
  letter-spacing: .05em; color: #d3d9df; cursor: pointer; }
._3o7djo1:hover { color: #fff; background: rgba(255,255,255,.03) !important; }

/* ---------- 其他 ---------- */
/* 通知原地淡入。默认从左滑入，动画途中盖在左栏上，这时点急停或页签会点到通知。 */
.mantine-Notification-root { transform: none !important; background: #1a1f25 !important; border: 1px solid var(--wb-line);
  box-shadow: 0 8px 22px rgba(0,0,0,.5); }
.mantine-Modal-content { background: linear-gradient(180deg, #1d2228, #15191e) !important; border: 1px solid var(--wb-line); }
.mantine-Modal-header { background: transparent !important; }
.mantine-Tooltip-tooltip { background: #2a313a !important; color: var(--wb-text) !important; border: 1px solid #3a424c;
  font-size: 14px !important; }
.mantine-Progress-root { background: var(--wb-well) !important; box-shadow: inset 0 1px 2px #000; }

/* ---------- 卡片 ---------- */
.wb { font-size: 15px; color: var(--wb-text); line-height: 1.45; margin-inline: var(--mantine-spacing-xs); }
.wb .num { font-variant-numeric: tabular-nums lining-nums; }
.wb .muted { color: var(--wb-muted); }
.wb .card { background: linear-gradient(180deg, #1b2026 0%%, #161a1f 100%%); border: 1px solid var(--wb-line);
  border-radius: 10px; padding: 10px 12px 12px; margin: 0 0 10px 0;
  box-shadow: inset 0 1px 0 rgba(255,255,255,.045), 0 2px 6px rgba(0,0,0,.28); }
.wb .title { display: flex; justify-content: space-between; align-items: center; font-size: 14px; font-weight: 600;
             letter-spacing: .08em; color: #cfd6dc; margin-bottom: 9px; }
.wb .title .name { display: inline-flex; align-items: center; gap: 7px; }
.wb .title svg { width: 16px; height: 16px; fill: none; stroke: var(--wb-amber); stroke-width: 1.8;
                 stroke-linecap: round; stroke-linejoin: round; }
.wb .pill { display: inline-block; font-size: 13px; font-weight: 500; padding: 1px 9px; border-radius: 999px;
            border: 1px solid currentColor; letter-spacing: .03em; background: rgba(255,255,255,.03); }
.wb .lights { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; }
.wb .light { display: flex; align-items: center; gap: 8px; min-width: 0; white-space: nowrap; padding: 6px 9px;
             background: var(--wb-well); border: 1px solid #1f252b; border-radius: 7px;
             box-shadow: inset 0 1px 3px rgba(0,0,0,.65); }
.wb .led { flex: none; width: 9px; height: 9px; border-radius: 50%%; background: currentColor;
           box-shadow: 0 0 8px currentColor, inset 0 1px 1px rgba(255,255,255,.55); }
.wb .light .k { font-size: 13.5px; color: var(--wb-muted); }
.wb .light .v { margin-left: auto; font-size: 15.5px; font-weight: 600; overflow: hidden; text-overflow: ellipsis; }
.wb .foot { margin-top: 8px; font-size: 13.5px; color: var(--wb-muted); }
.wb .grid { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; }
.wb .tile { background: var(--wb-well); border-radius: 6px; padding: 6px 9px 7px; border: 1px solid #1f252b;
            border-left: 3px solid #484f58; box-shadow: inset 0 1px 3px rgba(0,0,0,.6); }
.wb .tile .k { font-size: 12.5px; color: var(--wb-muted); letter-spacing: .04em; }
.wb .tile .v { font-size: 15.5px; font-weight: 700; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
.wb .dot { display: inline-block; width: 8px; height: 8px; border-radius: 50%%; margin-right: 7px; vertical-align: 2px; }
.wb .alert { margin-top: 8px; padding: 7px 9px; border-radius: 6px; font-size: 14px; background: rgba(240,82,75,.10);
             border: 1px solid rgba(240,82,75,.38); color: #ffb8b3; }
.wb table { width: 100%%; border-collapse: collapse; }
.wb td { padding: 5px 2px; }
.wb td.j { font-weight: 700; width: 30px; color: #d6dbe0; font-size: 15.5px; }
.wb td.v { text-align: right; width: 84px; font-size: 17px; font-weight: 700; }
.wb td.d { text-align: right; width: 50px; font-size: 13.5px; }
.wb .bar { position: relative; height: 10px; border-radius: 3px; background-color: var(--wb-well);
           background-image: repeating-linear-gradient(90deg, rgba(255,255,255,.06) 0 1px, transparent 1px 10%%);
           box-shadow: inset 0 1px 2px #000, 0 1px 0 rgba(255,255,255,.05); }
.wb .bar .zero { position: absolute; top: -2px; bottom: -2px; width: 1px; background: #6b7681; }
.wb .bar .act { position: absolute; top: -3px; width: 5px; height: 16px; margin-left: -2.5px; border-radius: 2px;
                background: var(--wb-amber); box-shadow: 0 0 7px rgba(242,169,59,.7); }
.wb .bar .tgt { position: absolute; top: -4px; width: 2px; height: 18px; margin-left: -1px; background: var(--wb-blue);
                box-shadow: 0 0 5px rgba(90,169,255,.8); }
.wb .axes { display: grid; grid-template-columns: 62px repeat(3, 1fr); gap: 5px; align-items: center; }
.wb .axes + .axes { margin-top: 6px; }
.wb .axes .k { font-size: 13.5px; color: var(--wb-muted); line-height: 1.15; }
.wb .axes .k small { display: block; font-size: 12px; color: #6f7983; }
.wb .ax { display: flex; align-items: baseline; justify-content: space-between; gap: 4px; padding: 3px 7px; border-radius: 6px;
          background: var(--wb-well); border: 1px solid #1f252b; box-shadow: inset 0 1px 3px rgba(0,0,0,.65); }
.wb .ax i { font-style: normal; font-size: 12.5px; font-weight: 700; }
.wb .ax b { font-size: 15.5px; font-weight: 600; }
.wb .kv { display: grid; grid-template-columns: 82px 1fr; row-gap: 5px; align-items: baseline; }
.wb .kv .k { color: var(--wb-muted); font-size: 13.5px; }
.wb .kv .v { font-size: 16px; font-weight: 600; white-space: pre; }
.wb .legend { display: grid; grid-template-columns: 1fr 1fr; gap: 5px 10px; font-size: 13.5px; }
.wb .sw { display: inline-block; width: 18px; height: 10px; border-radius: 2px; margin-right: 7px; vertical-align: 0; }
.wb .steps { list-style: none; padding: 0; margin: 6px 0 0 0; }
.wb .steps li { position: relative; padding: 0 0 10px 27px; font-size: 15px; }
.wb .steps li:before { content: ""; position: absolute; left: 7px; top: 19px; bottom: -2px; width: 2px; background: var(--wb-line); }
.wb .steps li:last-child:before { display: none; }
.wb .steps .ic { position: absolute; left: 0; top: 3px; width: 16px; height: 16px; border-radius: 50%%;
                 border: 2px solid #4a525b; box-sizing: border-box; }
.wb .steps .done .ic { background: #3fb950; border-color: #3fb950; }
.wb .steps .run .ic { border-color: #ed9e33; box-shadow: 0 0 0 3px rgba(237,158,51,.25); }
.wb .steps .fail .ic { background: #f0524b; border-color: #f0524b; }
.wb .steps .done { color: #d6dbe0; } .wb .steps .todo { color: #6b737c; }
.wb .log { font-size: 14px; line-height: 1.55; max-height: 68vh; overflow: auto; white-space: pre-wrap; }
.wb .log .t { color: #6b737c; margin-right: 8px; }
/* 没有标题的按钮组占满整行：viser 留着空标题列，确认弹窗的按钮会窄一截。 */
div:has(> p > label:empty) { display: none !important; }
@media (prefers-reduced-motion: reduce) { .mantine-Button-root, [role="tab"] { transition: none !important; } }
</style>
"""

STYLE = (_STYLE.replace("%%", "%").replace("__FONT__", FONT_STACK)
         .replace("__R2__", _following("wb-r2", 2)).replace("__R3__", _following("wb-r3", 3))
         .replace("__R4__", _following("wb-r4", 4)).replace("__R5__", _following("wb-r5", 5))
         .replace("__TILE_INNER__", _tiles(" .mantine-Button-inner"))
         .replace("__TILE_LABEL__", _tiles(" .mantine-Button-label"))
         .replace("__TILE_ICON__", _tiles(" .mantine-Button-section"))
         .replace("__TILE__", _tiles(" button"))
         .replace("__R5B__", ":is(%s)" % _following("wb-r5", 5, " button"))
         .replace("__SWATCH_LABEL__", ":is(%s)" % _following("wb-sw", 5, " .mantine-Button-label"))
         .replace("__SWATCH_ICON__", ":is(%s)" % _following("wb-sw", 5, " .mantine-Button-section"))
         .replace("__SWATCH__", ":is(%s)" % _following("wb-sw", 5, " button")))
