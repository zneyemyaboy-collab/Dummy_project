"""给忽略可变字重的手机浏览器生成固定字重 WOFF2，源字体和许可来自桌面版。"""
from pathlib import Path
from fontTools.ttLib import TTFont
from fontTools.varLib.instancer import instantiateVariableFont

WEB = Path(__file__).resolve().parents[1]/"web"
SOURCES = [
    ("sc.woff2", "phone-sc.woff2", "DSX Phone SC", 560),
    ("node_modules/@fontsource-variable/manrope/files/manrope-latin-wght-normal.woff2",
     "phone-display.woff2","DSX Phone Latin",720),
]


def generate():
    for source, filename, family, weight in SOURCES:
        face = TTFont(WEB/source, recalcTimestamp=False)
        instantiateVariableFont(face, {"wght": weight}, inplace=True, optimize=True)
        for record in face["name"].names:
            if record.nameID in (1, 3, 4, 6, 16):
                name = family.replace(" ", "") if record.nameID == 6 else family
                record.string = name.encode(record.getEncoding())
        face.flavor = "woff2"
        face.save(WEB/filename)
        print(filename, (WEB/filename).stat().st_size, "bytes")


if __name__ == "__main__":
    generate()
