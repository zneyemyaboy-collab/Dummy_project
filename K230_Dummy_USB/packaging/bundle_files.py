"""打进安装包的数据文件清单（PyInstaller spec 与测试共用）。

PyInstaller 只把 Python 模块编译进归档，程序运行时用 open()/read_bytes() 读取的文件必须在这里
列出。2026-10-15 漏了 canmv/*.py：抓取前要比对主机与 K230 板上 grasp_observer.py、
vision_geometry.py 的 SHA-256，安装版因此报 FileNotFoundError。同日又漏了工程目录之外的
K230/_Color_Blocks/config.py（抓取结果复查读取检测 ROI），抓取后无法复查、搬运被停止。
"""

from pathlib import Path


def data_files(root):
    """[(源文件或目录, 包内目标目录)]。"""
    root = Path(root)
    cal = root / "calibration_data"
    files = [(str(root / "workbench" / "assets"), "workbench/assets")]
    # 抓取与 3D 显示读取的标定结果（只带 json，不带原始检测图片）。
    files += [(str(path), "calibration_data/results") for path in sorted((cal / "results").glob("*.json"))]
    files += [(str(cal / "board"), "calibration_data/board"),
              (str(cal / "gripper_tcp"), "calibration_data/gripper_tcp")]
    # 真机跟随的夹爪行程和零点需要与源码版一致，不打包示教记录和本机端口设置。
    leader_config = cal / "leader" / "star_arm_102ld.json"
    if leader_config.is_file():
        files.append((str(leader_config), "calibration_data/leader"))
    # K230 板端程序源码：抓取前核对板上文件哈希；以后板端部署也用它们。
    files += [(str(path), "canmv") for path in sorted((root / "canmv").glob("*.py"))]
    return files


def external_files(root):
    """工程目录（ROOT）之外、代码按 ROOT.parent 读取的文件：[(源文件, 相对安装目录的路径)]。

    安装版里 ROOT 是 <安装目录>/_internal，ROOT.parent 就是安装目录；PyInstaller 只能往
    _internal 里放文件，这些由 build_desktop.ps1 复制到产物根目录、再由安装包装到同一位置。
    """
    root = Path(root)
    return [(str(root.parent / "K230" / "_Color_Blocks" / "config.py"),
             "K230/_Color_Blocks/config.py")]


def bundled_relative_paths(root):
    """清单展开后，包内所有文件的相对路径（用于测试）。"""
    root = Path(root)
    result = set()
    for source, target in data_files(root):
        source = Path(source)
        if source.is_dir():
            for path in source.rglob("*"):
                if path.is_file():
                    result.add(Path(target) / path.relative_to(source))
        else:
            result.add(Path(target) / source.name)
    return {path.as_posix() for path in result}
