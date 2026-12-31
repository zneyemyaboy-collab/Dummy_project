"""可选的离线接口示例。在主界面也能完成所有操作。"""
from dummy_studio.sdk import Dummy

with Dummy().bench() as bench:
    result = bench.inspect("cycle")
    print(result["name"], result["checked"], "次碰撞采样")
    if result["ok"]:
        bench.command("load")
        bench.command("wake")
        bench.command("enable")
        bench.command("run")
        receipt = bench.wait()["receipt"]
        print(receipt["status"], "最大跟随误差", receipt["peak"], "°")
        bench.command("disable")
        bench.command("sleep")
