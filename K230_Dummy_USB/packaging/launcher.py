"""PyInstaller 入口：DummyK230Studio.exe。"""

import multiprocessing

from workbench.desktop import run_and_exit

if __name__ == "__main__":
    multiprocessing.freeze_support()
    run_and_exit()
