# PyInstaller 文件夹版，把本机 Python 解释器、WebView2 窗口和资源放到同一个可移动目录。
from pathlib import Path
import sys,os
ROOT=Path(SPECPATH).parent
pkg=ROOT/"dummy_studio"
shell=ROOT/"build"/("pack-shell" if os.environ.get("DSX_BUILD_STAGE")=="1" else "shell")
sim=pkg/"refsim"
controller=[(str(sim/file),"dummy_studio/refsim") for file in
    ["dsx_ref.dll","dsx_ref.dll.sha256","manifest.json","offline_descriptor.json","moveit_fixture.json"]]
# 仅拷贝同一 Python 解释器的离线物理核心，省去视频采集、GUI、训练及可选渲染模块。
physics=[]
for where in [Path(sys.prefix),Path(sys.base_prefix)]:
    site=where/"Lib/site-packages"
    mj=site/"mujoco"
    if not (mj/"mujoco.dll").is_file() or not (site/"cv2/cv2.pyd").is_file():continue
    physics=[(str(mj/"__init__.py"),"mujoco"),(str(mj/"mujoco.dll"),"mujoco"),(str(site/"cv2/cv2.pyd"),".")]
    for stem in ("_specs","_structs","_callbacks","_constants","_enums","_errors","_functions"):
        physics.append((str(next(mj.glob(stem+".*.pyd"))),"mujoco"))
    physics.extend((str(p),"licenses/mujoco") for p in site.glob("mujoco-*.dist-info/licenses/*") if p.is_file())
    physics.extend((str(p),"licenses/opencv") for p in (site/"cv2").glob("LICENSE*.txt"))
    break
a=Analysis([str(ROOT/"tools/launcher.py")],pathex=[str(ROOT)],binaries=[],
    datas=[(str(pkg/"static"),"dummy_studio/static"),(str(pkg/"assets"),"dummy_studio/assets"),
           (str(pkg/"ros_worker.py"),"dummy_studio"),(str(pkg/"sdk.py"),"dummy_studio"),
           (str(pkg/"watch_ref.py"),"dummy_studio"),(str(pkg/"ref_reader.py"),"dummy_studio"),
           (str(shell),"dummy_studio/windows")]+controller+physics,
    hiddenimports=["typing_extensions","pkgutil","ctypes.util","zipfile","websockets.asyncio.server"],hookspath=[],hooksconfig={},runtime_hooks=[],
    excludes=["tkinter","pytest","PyQt5","PySide2","PySide6","PIL","scipy","trimesh","webview",
              "matplotlib","pandas","sklearn","torch","cv2","mujoco","rclpy","serial","usb","IPython","jupyter"],
    noarchive=False)
pyz=PYZ(a.pure)
exe=EXE(pyz,a.scripts,[],exclude_binaries=True,name="Dummy Studio X",icon=str(ROOT/"tools/studio.ico"),
        console=False,debug=False,upx=False,version=str(ROOT/"tools/version_info.txt"))
coll=COLLECT(exe,a.binaries,a.datas,name="Dummy Studio X",upx=False)
