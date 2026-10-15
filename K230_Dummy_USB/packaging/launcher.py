"""PyInstaller 入口：DummyK230Studio.exe。"""

import multiprocessing

from workbench.desktop import main

if __name__ == "__main__":
    multiprocessing.freeze_support()
    raise SystemExit(main())
