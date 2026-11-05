# -*- mode: python ; coding: utf-8 -*-
"""PyInstaller 配置：python -m PyInstaller packaging/dummy_studio.spec（由 build_desktop.ps1 调用）。

产物：dist/DummyK230Studio/（文件夹模式，启动快；再由 installer.iss 打成安装包）。
"""

import sys
from pathlib import Path

from PyInstaller.utils.hooks import collect_data_files, collect_submodules, copy_metadata

ROOT = Path(SPECPATH).parent

datas = collect_data_files("viser", excludes=["client/src/**", "client/node_modules/**",
                                              "client/.nodeenv/**", "**/*.py"])
sys.path.insert(0, str(ROOT / "packaging"))
from bundle_files import data_files  # noqa: E402

datas += data_files(ROOT)
# viser 没有 OpenCV 时用 imageio 编码图片，imageio 启动时读取自身的包元数据。
datas += copy_metadata("imageio")

hiddenimports = (collect_submodules("viser") +
                 [name for name in collect_submodules("workbench")
                  if name != "workbench.cad_build"] +
                 ["tools.grasp.auto_grasp", "workbench.simulator",
                  # 视觉伺服斜向接近（auto_grasp 在函数内按需导入）
                  "tools.servo.approach_servo", "tools.servo.calibration_bias_fit",
                  "tools.servo.feasibility", "tools.servo.capture_reference", "tools.servo.snap_frame",
                  "tools.servo.servo_hud",           # 伺服 LCD 界面（板端代码随伺服粘贴）
                  # 1.2.0 视觉伺服双模式（工作台“视觉伺服”页、auto_grasp 模式 A 按需导入）
                  "tools.servo.track_servo", "tools.servo.servo_modes", "tools.servo.stream_approach",
                  "tools.servo.tele_stream",         # 主动臂实时跟随（工作台按需导入）
                  "tools.nn.fast_upload",
                  "fashionstar_uart_sdk"])           # 主动臂 102-LD（workbench.leader 连接时才导入）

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
