"""快速路径和转正全部在 PC 上，使用合成目标，不打开相机、麦克风或远程模型。"""
from io import BytesIO
import base64
import time

import cv2 as cv
import numpy as np
from PIL import Image
import pytest

from workbench import quick_vision as qv
from workbench.qwendive_worker import pair_and_prompt


def encode(img):
    return cv.imencode(".jpg", img, [cv.IMWRITE_JPEG_QUALITY, 90])[1].tobytes()


def test_color_count_and_order():
    table = np.full((480, 640, 3), 170, np.uint8)
    colors = [(32, 18, 182), (54, 185, 16), (214, 78, 13), (13, 184, 209)]
    for i, bgr in enumerate(colors):
        x = 60 + 130*i
        cv.rectangle(table, (x, 140), (x+47, 201), bgr, -1)
    objects = qv.blocks(table)
    assert [o.color for o in objects] == list("红绿蓝黄")
    answer = qv.answer("方块分别在哪里？", encode(table))
    assert "4 个" in answer and "从左到右" in answer
    assert "1 个红色" in qv.answer("红色方块在哪里？", encode(table))
    assert "1 个蓝色" in qv.answer("蓝色积木在哪", encode(table))


@pytest.mark.parametrize("color",[(220, 220, 220),(0, 0, 0),(230, 150, 20)])
def test_no_cube_for_uniform_background(color):
    image = np.full((480, 640, 3), color, np.uint8)
    assert not qv.blocks(image)
    assert "没有看清" in qv.answer("方块有几个", encode(image))


def test_narrow_noise_and_table_edge_not_counted():
    image = np.full((480, 640, 3), (172, 140, 112), np.uint8)
    cv.line(image, (180, 110), (540, 240), (10, 8, 230), 4)
    cv.rectangle(image, (0, 20), (48, 92), (220, 50, 10), -1)
    assert not qv.blocks(image)


@pytest.mark.parametrize("question", [
    "桌上有什么颜色的方块，夹爪有没有夹住它？", "分析这一帧", "帮我看看桌上有什么颜色的方块",
    "夹爪是否对准", "画面里有几个方块", "红色积木在哪", "夹爪对齐了吗？",
])
def test_quick_intents(question):
    assert qv.quick_intent(question)


@pytest.mark.parametrize("question", [
    "能看出显示屏上的文字吗", "除了方块还有什么", "为什么夹爪抓不住方块",
    "请详细分析画面", "左上角的工具叫什么", "估计方块的毫米坐标",
])
def test_unhandled_intents_fall_through(question):
    assert not qv.quick_intent(question)
    assert qv.answer(question, b"") is None


def test_wrist_only_rotation_and_model_input():
    original = np.zeros((480, 640, 3), np.uint8)
    original[:55, :55, 2] = 255
    raw = encode(original)
    assert qv.decode(raw)[10, 10, 2] > 220 and qv.decode(raw, wrist=True)[469, 629, 2] > 220
    assert qv.decode(raw, wrist=True)[10, 10].max() < 30
    value = base64.b64encode(raw).decode()
    data = dict(source="live", question="分析", top=value, wrist=value, skew_ms=40)
    merged, prompt = pair_and_prompt(data)
    assert merged.getpixel((10, 10))[0] > 220
    assert merged.getpixel((1270, 470))[0] > 220 and merged.getpixel((650, 10))[0] < 30
    assert Image.open(BytesIO(raw)).getpixel((10, 10))[0] > 220
    single, prompt = pair_and_prompt(dict(data, top_only=True, wrist=""))
    assert single.size == (640, 480) and "仅有俯视" in prompt


def test_left_right_and_ambiguous_wrist():
    img = np.full((480, 640, 3), (214, 199, 174), np.uint8)
    img[200:, :115] = img[200:, 485:] = (18, 19, 17)
    obj = qv.Block("红", 247, 233, 105, 120)
    assert "大致居中" in qv._alignment(img, [obj], {"红"})
    assert "偏左" in qv._alignment(img, [qv.Block("红", 175, 234, 84, 100)], set())
    assert "偏右" in qv._alignment(img, [qv.Block("红", 353, 230, 67, 140)], set())
    assert "多个目标" in qv._alignment(img, [obj, obj], set())
    assert "轮廓不清" in qv._alignment(np.full_like(img, 190), [obj], set())
    assert "无法判断" in qv._alignment(None, [obj], set())


def test_two_cameras_are_not_added_and_cannot_confirm_contact():
    top = np.full((480,640,3), 185, np.uint8)
    top[130:185,265:300] = (15, 22, 182)
    wrist = np.full_like(top, 185)
    wrist[200:, :180] = wrist[200:,420:] = 20
    wrist[245:379,227:370] = (15, 22, 182)
    response = qv.answer("夹爪抓住红色方块了吗？", encode(top), encode(cv.rotate(wrist,cv.ROTATE_180)))
    assert "1 个红色" in response and "不能确认" in response

def test_reflected_light_on_readable_tag_is_not_a_cube():
    board = np.full((480, 640, 3), 212, np.uint8)
    family = cv.aruco.getPredefinedDictionary(cv.aruco.DICT_APRILTAG_36h11)
    for i in range(30):
        x, y = 148 + 62*(i % 5), 46 + 62*(i // 5)
        tag = cv.aruco.generateImageMarker(family, i, 44)
        board[y:y+44, x:x+44] = tag[:, :, None]
        if i == 28:
            # 码中所有像素带蓝光，依然能解出黑白图案。
            board[y:y+44, x:x+44] = np.where(
                tag[:, :, None] > 128, [245, 119, 61], [150, 39, 11])
    assert qv._board_roi(board)[2][380, 356]
    assert not qv.blocks(board)
    # 在同一区域放置真实色块时应能检出，不能永久屏蔽 28 号格。
    board[356:400, 334:378] = (221, 73, 21)
    found = qv.blocks(board)
    assert [(o.color, o.cell) for o in found] == [("蓝", 28)]


def test_blue_pads_resolve_center_even_when_black_markers_are_visible():
    img = np.full((480, 640, 3), 182, np.uint8)
    img[300:, 16:139] = (141, 68, 7)
    img[302:, 456:572] = (152, 85, 4)
    img[314:433, 153:224] = (19, 16, 15)
    img[311:430, 380:452] = (16, 22, 18)
    obj = qv.Block("红", 294, 346, 71, 126)
    assert qv._blue_pads(img, obj) == (138, 456)
    assert "偏右" in qv._alignment(img, [obj], {"红"})
    img[302:,456:572] = 182
    assert qv._blue_pads(img, obj) is None

