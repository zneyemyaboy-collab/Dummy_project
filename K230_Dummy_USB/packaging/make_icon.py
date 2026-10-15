"""生成程序图标 packaging/dummy_studio.ico（深色圆角底 + 红色六轴机械臂剪影）。

    python packaging/make_icon.py
"""

from pathlib import Path

from PIL import Image, ImageDraw

OUT = Path(__file__).resolve().parent / "dummy_studio.ico"
SIZE = 512
RED = (204, 38, 38, 255)
DARK_RED = (150, 22, 22, 255)
GREY = (122, 128, 136, 255)
STEEL = (196, 202, 210, 255)


def draw(size=SIZE):
    image = Image.new("RGBA", (size, size), (0, 0, 0, 0))
    d = ImageDraw.Draw(image)
    s = size / 512.0

    def p(x, y):
        return (x * s, y * s)

    d.rounded_rectangle((p(16, 16), p(496, 496)), radius=96 * s, fill=(22, 27, 34, 255))
    d.rounded_rectangle((p(16, 16), p(496, 496)), radius=96 * s, outline=(232, 89, 12, 255),
                        width=int(10 * s))
    # 底座
    d.rounded_rectangle((p(120, 380), p(260, 440)), radius=14 * s, fill=GREY)
    d.rectangle((p(150, 330), p(230, 385)), fill=GREY)
    # 大臂（向右上），小臂（水平向右），腕
    d.line((p(190, 340), p(250, 170)), fill=RED, width=int(70 * s))
    d.line((p(250, 170), p(400, 170)), fill=RED, width=int(56 * s))
    for x, y, r, color in ((190, 340, 44, DARK_RED), (250, 170, 40, DARK_RED),
                           (400, 170, 30, DARK_RED)):
        d.ellipse((p(x - r, y - r), p(x + r, y + r)), fill=color)
        d.ellipse((p(x - r * 0.45, y - r * 0.45), p(x + r * 0.45, y + r * 0.45)), fill=STEEL)
    # 夹爪
    d.rectangle((p(386, 196), p(414, 250)), fill=STEEL)
    d.rectangle((p(372, 250), p(386, 300)), fill=STEEL)
    d.rectangle((p(414, 250), p(428, 300)), fill=STEEL)
    # 方块
    d.rectangle((p(382, 330), p(418, 366)), fill=(28, 126, 214, 255))
    return image


def main():
    image = draw()
    image.save(OUT, sizes=[(16, 16), (24, 24), (32, 32), (48, 48), (64, 64), (128, 128),
                           (256, 256)])
    image.save(OUT.with_suffix(".png"))
    print(OUT)


if __name__ == "__main__":
    main()
