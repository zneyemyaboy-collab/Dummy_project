"""本机快速看图。只在像素坐标系描述彩色方块和指尖，不输出控制目标。"""
from __future__ import annotations

import re
from collections import Counter
from dataclasses import dataclass

import cv2 as cv
import numpy as np

COLORS = ("红", "绿", "蓝", "黄")
CUBE = re.compile("方块|方快|积木|色块|木块|立方体|方砖|小块|[红绿蓝黄]块|cube|block", re.I)
JAW = re.compile("夹爪|爪子|指尖|夹住|夹紧|抓住|对准|对齐|偏[左右]|居中|偏[了差]|grip|align", re.I)
GENERAL = re.compile("其他|其它|除了|为什么|怎么|原因|建议|步骤|场景描述|具体|详细|深度|文字|读出|历史|上次|比较|变化|距离|几何|毫米|尺寸|角度|坐标|轨迹|风险|安全|障碍|故障|识别码|材质|型号|高度|形状|大小|上面写|图案|旁边有什么|下面有什么|如何|碰撞|托盘|纸托|杯|螺丝|瓶|盒子|工具|电线|遮挡")
COUNT = re.compile("颜色|什么色|几[个种块]|多少|数量|color|count", re.I)
PLACE = re.compile("哪[里边个侧儿]|什么位置|在[哪那]|方位|位置|偏[哪左中右]|格子|几号格|where", re.I)
SUMMARY = re.compile(r"(?:帮我|请|给我|看看|简单)*(?:分析|看看|描述|识别|检查|看一下|看下)(?:一下|下)?(?:这|当|现|眼|两|双|图像|实时|前|在|个|一|路|的|幅|张|画面|照片|图|帧|相机|视角|桌面|情况|吧|呢|桌上)*[。？！!?]*$")


def quick_intent(text: str) -> bool:
    """仅对本地识别器可回答的问题走短路径。"""
    text = re.sub(r"\s", "", text)
    if GENERAL.search(text):
        return False
    return bool(SUMMARY.fullmatch(text) or JAW.search(text) or CUBE.search(text) or
                re.fullmatch(r"(?:有|是什么|哪种|什么|现在|画面里|桌上|数量|和|位置|几种|几块|几个|颜色)+[？?。]*", text))


@dataclass(frozen=True)
class Block:
    color: str
    x: int
    y: int
    w: int
    h: int
    cell: int | None = None

    @property
    def middle(self):
        return self.x + self.w / 2, self.y + self.h / 2

    def location(self):
        u, v = self.middle
        col = "左" if u < 256 else "右" if u > 384 else ""
        row = "上" if v < 168 else "下" if v > 312 else ""
        position = (col + row + "方") if col or row else "中央"
        return position if self.cell is None else f"{position}（靠近 {self.cell} 号格）"


def decode(jpeg: bytes, *, wrist=False):
    img = cv.imdecode(np.frombuffer(jpeg, np.uint8), cv.IMREAD_COLOR | cv.IMREAD_IGNORE_ORIENTATION)
    if img is None or img.shape[:2] != (480, 640):
        raise ValueError("画面无效，请等下一帧。")
    return cv.rotate(img, cv.ROTATE_180) if wrist else img


def _board_roi(image):
    """用识别出的固定标签定位板区。仅作背景过滤，不将方块顶面换算成板面毫米坐标。"""
    gray = cv.cvtColor(image, cv.COLOR_BGR2GRAY)
    aruco = cv.aruco
    det = aruco.ArucoDetector(aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11))
    corners, ids, _ = det.detectMarkers(gray)
    if ids is None:
        return None
    matches = [(i, p) for i, p in zip(ids.ravel(), corners) if 0 <= i < 30]
    if len(matches) < 5:
        return None
    xy = np.float32([[i % 5, i // 5] for i, _ in matches])
    uv = np.float32([p.reshape(-1, 2).mean(axis=0) for _, p in matches])
    if cv.contourArea(cv.convexHull(xy)) < 3:
        return None
    mat, ok = cv.findHomography(xy, uv, cv.RANSAC, 3.)
    if mat is None or ok.sum() < max(5, len(matches) * .8):
        return None
    outline = np.float32([[[-.65, -.65], [4.65, -.65], [4.65, 5.65], [-.65, 5.65]]])
    hull = cv.perspectiveTransform(outline, mat)[0]
    if not cv.isContourConvex(hull) or not 20000 < cv.contourArea(hull) < 420000:
        return None
    if abs(np.linalg.det(mat)) < 1e-8:
        return None
    # 灯环照亮纸面时，黑白码也可整体呈蓝色。由本帧已解码的实际轮廓排除
    # 这些背景像素。被方块遮住的码不会出现在此集合，不屏蔽任何固定格号。
    paper = np.zeros(gray.shape, np.uint8)
    for (_, contour), inlier in zip(matches, ok.ravel()):
        if inlier:
            cv.fillConvexPoly(paper, np.rint(contour[0]).astype(np.int32), 1)
    return hull, np.linalg.inv(mat), paper.astype(bool)


def blocks(img, *, wrist=False):
    """按工位的四种色块、投影大小、形状和纸面范围筛选，避免把两视角重复计数。"""
    roi = None if wrist else _board_roi(img)
    hull = roi[0] if roi else None
    b, g, r = cv.split(img.astype(np.int16))
    hue, sat, val = cv.split(cv.cvtColor(img, cv.COLOR_BGR2HSV))
    yellow = (r-b > 8) & (g-b > 6) & (hue > 8) & (hue <= 39) & (val > 118) & (sat > 14)
    # 蓝偏照明下木色接近灰色。只在识别到标签且纸面本身偏蓝时才放宽阈值。
    cast = (b-r > 18) & (val > 140) & (sat < 120)
    if hull is not None and cv.countNonZero(cast.astype(np.uint8)) > 15000:
        yellow |= (r >= b-3) & (g >= b-5) & (abs(r-g) < 35) & (val > 118) & (val < 235)
    colors = (
        (r-g > 37) & (r-b > 16) & (r > 93),
        (g-r > 29) & (g-b > 11) & (g > 85) & (hue > 37) & (hue < 87),
        (b-g > 40) & (b-r > 70) & (b > 116) & (hue > 96) & (hue < 130) & (sat > 170),
        yellow,
    )
    kernel = cv.getStructuringElement(cv.MORPH_ELLIPSE, (5, 5))
    found = []
    for color, pixels in zip(COLORS, colors):
        if roi is not None:
            pixels[roi[2]] = False
        mask = cv.morphologyEx(pixels.astype(np.uint8), cv.MORPH_OPEN, kernel)
        mask = cv.morphologyEx(mask, cv.MORPH_CLOSE, kernel)
        outlines = cv.findContours(mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)[0]
        for poly in outlines:
            area = cv.contourArea(poly)
            if not (1250 <= area <= 112000 if wrist else 550 <= area <= 11500):
                continue
            (cx, cy), (u, v), _ = cv.minAreaRect(poly)
            short, long = sorted((u, v))
            if short < (27 if wrist else 17) or long > short * 2.65:
                continue
            if area < (.53 if wrist else .56) * u*v or area < .70 * cv.contourArea(cv.convexHull(poly)):
                continue
            x, y, w, h = cv.boundingRect(poly)
            if not wrist:
                # 灰褐色托盘、暗蓝色腕部外壳都可能有近似方形的反光区域。
                if color == "黄" and np.median(val[y:y+h, x:x+w]) < 125:
                    continue
                if color == "蓝" and np.median(b[y:y+h, x:x+w]) < 145:
                    continue
            if wrist:
                if not (100 <= cx <= 535) or x <= 1 or x+w >= 639 or (color == "蓝" and (cx < 175 or cx > 457)):
                    continue
            elif hull is not None:
                if cv.pointPolygonTest(hull, (cx, cy), False) < 0:
                    continue
                if roi[2][y:y+h, x:x+w].mean() > .48:
                    continue
                scale = cv.contourArea(hull) / (5.3*6.3)
                if not .125 < area / scale < 1.32:
                    continue
            elif min(x, y, 640-x-w, 480-y-h) < 2:
                continue
            cell = None
            if roi is not None:
                # 只描述物体中心在当前图片中接近的格号，不转换成机械臂坐标。
                xy = cv.perspectiveTransform(np.float64([[[cx, cy]]]), roi[1])[0, 0]
                i, j = np.rint(xy).astype(int)
                if 0 <= i < 5 and 0 <= j < 6 and np.linalg.norm(xy - (i, j)) < .55:
                    cell = int(j * 5 + i)
            found.append(Block(color, x, y, w, h, cell))
    return sorted(found, key=lambda obj: obj.middle[0])


def _blue_pads(img, obj):
    """两侧蓝色软垫均完整可见时，直接读取其内缘，忽略指间黑色标定码。"""
    hsv = cv.cvtColor(img, cv.COLOR_BGR2HSV)
    mask = cv.inRange(hsv, (98, 153, 77), (128, 255, 255))
    mask[:245] = 0
    mask = cv.morphologyEx(mask, cv.MORPH_OPEN, np.ones((5, 5), np.uint8))
    mask = cv.morphologyEx(mask, cv.MORPH_CLOSE, np.ones((11, 11), np.uint8))
    _, labeled, stats, centers = cv.connectedComponentsWithStats(mask)
    edges = [[], []]
    for index in range(1, len(stats)):
        x, y, w, h, area = stats[index]
        u, _ = centers[index]
        if h < 80 or y+h < 436 or w < 30 or area < 2600 or area < .32*w*h:
            continue
        if not (u < 200 or u > 413) or w > 174:
            continue
        side = int(u > 413)
        region = labeled[max(300, y+10):min(y+h, 465), x:x+w] == index
        rows = region[region.sum(axis=1) > 15]
        if len(rows) < 45:
            continue
        profile = x + (np.argmax(rows, axis=1) if side else w-1-np.argmax(rows[:, ::-1], axis=1))
        edges[side].append(int(np.median(profile)))
    if len(edges[0]) != 1 or len(edges[1]) != 1:
        return None
    l, r = edges[0][0], edges[1][0]
    if not 65 < r-l < 465 or abs((l+r)/2 - 300) > 41:
        return None
    if obj.color == "蓝" and (obj.x < l or obj.x+obj.w > r):
        return None
    return l, r


def _jaw_edges(img, obj):
    """只在左右两侧都找到由暗色指体至指垫再至背景的边时判断间隙。"""
    pads = _blue_pads(img, obj)
    if pads is not None:
        return pads
    b, g, r = cv.split(img)
    gray = cv.cvtColor(img, cv.COLOR_BGR2GRAY)
    dark = (gray < 54) & (r < 45)
    blue = (b.astype(int) - r > 60) & (b > 76) & (g < 136)
    y0 = max(212, min(345, int(obj.middle[1]) - 18))
    y1 = min(y0 + 123, 465)
    # 统计多条横向扫描行，避免单条标定码边缘被当成指尖。
    def edge(mask, start, end, from_left):
        if end - start < 22:
            return None
        profile = mask[y0:y1, start:end].mean(axis=0)
        curve = np.convolve(profile, np.ones(15) / 15, "same")
        indices = np.flatnonzero(curve > .47)
        if len(indices) < 22:
            return None
        return int(indices[-1] if from_left else indices[0]) + start

    left = edge(dark, 0, 232, True)
    right = edge(dark, 378, 640, False)
    if left is None or right is None:
        return None
    # 软垫通常在黑色指体内侧。保守估计可见内缘，蓝色目标不能被计作指垫。
    lpad = edge(blue, max(0, left-10), min(left+81, obj.x, 258), True)
    rpad = edge(blue, max(right-81, obj.x+obj.w, 347), min(640, right+10), False)
    l = lpad if lpad is not None else left + 49
    r = rpad if rpad is not None else right - 49
    if not 62 < r-l < 490 or abs((l+r)/2 - 300) > 51:
        return None
    return l, r


def _alignment(wrist, candidates, targets):
    if wrist is None:
        return "手动模式只显示俯视图，无法判断夹爪对准情况。"
    if not candidates:
        return "腕部没看清方块，无法判断对准情况。"
    if targets:
        candidates = [obj for obj in candidates if obj.color in targets]
    if not candidates:
        return "腕部未看清同色目标，无法判断对准。"
    if len(candidates) != 1:
        return "腕部有多个目标，请指定颜色。"
    obj = candidates[0]
    if obj.y + obj.h >= 480 or obj.y < 2:
        return "腕部方块在画面边缘，暂不能判断对准。"
    edges = _jaw_edges(wrist, obj)
    if edges is None:
        return "指尖轮廓不清，不能判断是否对准。"
    l, r = edges
    u, v = obj.middle
    delta = u - (l+r)/2
    tolerance = max(13., .15 * obj.w)
    direction = "横向大致居中" if abs(delta) <= tolerance else ("横向偏左" if delta < 0 else "横向偏右")
    if v < 180:
        direction += "，位于指尖上方"
    if min(obj.x-l, r-obj.x-obj.w) >= max(18, .12*obj.w):
        return f"腕部图中{obj.color}块{direction}，目测两侧仍有间隙。"
    return f"腕部图中{obj.color}块{direction}，单帧不能确认夹紧。"


def answer(question, top_jpeg, wrist_jpeg=None):
    """只返回文本；没有输入设备、机器人控制或网络接口。"""
    if not quick_intent(question):
        return None
    top = blocks(decode(top_jpeg))
    targets = {c for c in COLORS if c in question}
    visible = [o for o in top if not targets or o.color in targets]
    summary = bool(SUMMARY.fullmatch(question))
    include_pos = bool(PLACE.search(question)) or summary
    mention_jaw = bool(JAW.search(question)) or summary
    wrist = decode(wrist_jpeg, wrist=True) if wrist_jpeg and (mention_jaw or not visible) else None
    detail = blocks(wrist, wrist=True) if wrist is not None else []
    parts = []
    if not visible:
        qualifier = "、".join(c+"色" for c in COLORS if c in targets) if targets else "彩色"
        parts.append(f"俯视图中没有看清{qualifier}方块。")
        if detail and not targets:
            parts.append("腕部可见" + "、".join(c+"色" for c in COLORS if any(o.color == c for o in detail)) + "方块。")
    else:
        counts = Counter(o.color for o in visible)
        if len(visible) == 1:
            obj = visible[0]
            where = f"，位于画面{obj.location()}" if include_pos else ""
            parts.append(f"俯视图中可见 1 个{obj.color}色方块{where}。")
        else:
            desc = "、".join(f"{color}色 {num} 个" for color, num in counts.items())
            parts.append(f"俯视图中可见 {len(visible)} 个方块，{desc}。")
            if include_pos:
                parts.append("从左到右依次是" + "，".join(o.color+"块在"+o.location() for o in visible[:6]) + "。")
    if mention_jaw:
        # 同时看到工作台和屏幕时，不把腕部画面中的高饱和反光当成另一个目标。
        focus = targets or {o.color for o in visible}
        parts.append(_alignment(wrist, detail, focus))
    return "".join(parts)
