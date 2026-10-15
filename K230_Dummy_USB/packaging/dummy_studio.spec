# -*- mode: python ; coding: utf-8 -*-
"""PyInstaller 配置：python -m PyInstaller packaging/dummy_studio.spec（由 build_desktop.ps1 调用）。

产物：dist/DummyK230Studio/（文件夹模式，启动快；再由 installer.iss 打成安装包）。
"""

from pathlib import Path

from PyInstaller.utils.hooks import collect_data_files, collect_submodules, copy_metadata

ROOT = Path(SPECPATH).parent
CAL = ROOT / "calibration_data"

datas = collect_data_files("viser", excludes=["client/src/**", "client/node_modules/**",
                                              "client/.nodeenv/**", "**/*.py"])
datas += [(str(ROOT / "workbench" / "assets"), "workbench/assets")]
# 抓取与 3D 显示读取的标定结果（只带 json，不带原始检测图片）；程序运行时也会往
# calibration_data 写抓取记录、事件日志和设置，所以安装在用户目录（可写）。
datas += [(str(path), "calibration_data/results") for path in (CAL / "results").glob("*.json")]
datas += [(str(CAL / "board"), "calibration_data/board"),
          (str(CAL / "gripper_tcp"), "calibration_data/gripper_tcp")]
# viser 没有 OpenCV 时用 imageio 编码图片，imageio 启动时读取自身的包元数据。
datas += copy_metadata("imageio")

hiddenimports = (collect_submodules("viser") +
                 [name for name in collect_submodules("workbench")
                  if name != "workbench.cad_build"] +
                 ["tools.grasp.auto_grasp", "workbench.simulator"])

a = Analysis(
    [str(ROOT / "packaging" / "launcher.py")],
    pathex=[str(ROOT)],
    datas=datas,
    hiddenimports=hiddenimports,
    excludes=["tkinter", "matplotlib", "IPython", "PyQt5", "PyQt6", "PySide2", "PySide6",
              "cv2", "pandas", "cascadio", "fast_simplification", "pytest",
              # trimesh 的可选几何库：本程序只读取预先生成的网格，用不到
              "embreex", "shapely", "manifold3d", "mapbox_earcut", "rtree", "httpx",
              "jsonschema", "collada", "svg", "xxhash", "networkx", "sympy"],
    noarchive=False,
)
pyz = PYZ(a.pure)
exe = EXE(
    pyz, a.scripts, [],
    exclude_binaries=True,
    name="DummyK230Studio",
    icon=str(ROOT / "packaging" / "dummy_studio.ico"),
    console=False,
    version=str(ROOT / "packaging" / "version_info.txt"),
)
coll = COLLECT(exe, a.binaries, a.datas, name="DummyK230Studio")
