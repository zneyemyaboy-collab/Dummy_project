"""打进安装包的数据文件清单（PyInstaller spec 与测试共用）。

PyInstaller 只把 Python 模块编译进归档，程序运行时用 open()/read_bytes() 读取的文件必须在这里
列出。2026-10-15 漏了 canmv/*.py：抓取前要比对主机与 K230 板上 grasp_observer.py、
vision_geometry.py 的 SHA-256，安装版因此报 FileNotFoundError。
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
    # K230 板端程序源码：抓取前核对板上文件哈希；以后板端部署也用它们。
    files += [(str(path), "canmv") for path in sorted((root / "canmv").glob("*.py"))]
    return files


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
