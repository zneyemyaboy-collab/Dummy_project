"""用实际浏览器输入和隔离的本机服务，验证离线 GUI 与 SDK。"""
import json
import os
import sys
from pathlib import Path
import threading
import subprocess
import time
from show_ui import browser, open_page, shot, ROOT, OUT, sync_playwright
sys.path.insert(0,str(ROOT))
from dummy_studio import Dummy
from dummy_studio.server import LocalServer

def check_ui(pg, port):
    pg.set_default_timeout(13000)
    confirmed=[]
    def check(title,predicate):
        assert predicate,title
        print("PASS",title,flush=True)
        confirmed.append(title)
    def button(label):
        return pg.get_by_role("button",name=label,exact=True)
    def field(label):
        return pg.get_by_role("spinbutton",name=label,exact=True)
    def fill(label,n):
        field(label).fill(str(n))
        field(label).press("Enter")
        pg.wait_for_timeout(230)
    def wait_plan():
        pg.locator(".timeline .ticks em").first.wait_for()
    def drag(x,y,u,v):
        pg.mouse.move(x,y)
        pg.mouse.down()
        pg.mouse.move(u,v,steps=5)
        pg.mouse.up()
        pg.wait_for_timeout(420)
    def nav(label):
        pg.locator("nav").get_by_text(label,exact=True).click()
    wait_plan()
    pg.wait_for_timeout(650)
    if "--software" in sys.argv:
        check("CPU render",pg.locator("canvas[data-mode=software]").count()==1)
        shot(pg,"software-mode")
    else:
        check("WebGL",pg.locator("canvas").count()==1 and pg.evaluate('!!document.querySelector("canvas").getContext("webgl2")'))
    check("Initial timeline",len(pg.locator(".knot").all())==4)
    button("末端").click()
    pg.wait_for_timeout(300)
    if "--software" in sys.argv:
        shot(pg,"software-gizmo")
    x0=float(field("目标位置X").input_value())
    drag(734,421,758,425)
    x1=float(field("目标位置X").input_value())
    print("drag x",x0,x1,flush=True)
    check("TCP mouse drag",6<x1-x0<28)
    button("恢复所选点位").click()
    button("平移时锁定姿态").click()
    pg.wait_for_timeout(240)
    oldrpy=[field("目标姿态R"+k).input_value() for k in "XYZ"]
    fill("目标位置Z",168)
    check("Cartesian input",abs(float(field("目标位置Z").input_value())-168)<.08)
    check("Orientation lock",all(abs(float(field("目标姿态R"+k).input_value())-float(r))<.1 for k,r in zip("XYZ",oldrpy)))
    fill("目标位置X",1200)
    pg.locator(".danger").wait_for()
    check("Unreachable goal retained",float(field("目标位置X").input_value())<260)
    button("恢复所选点位").click()
    button("关节").click()
    box=pg.get_by_label("J1 滑杆",exact=True).bounding_box()
    drag(box["x"]+box["width"]*.5,box["y"]+15,box["x"]+box["width"]*.61,box["y"]+15)
    check("Joint slider",float(field("J1 角度").input_value())>20)
    fill("J1 角度",12)
    check("Joint input",float(field("J1 角度").input_value())==12)
    button("张开").click()
    check("Gripper",field("夹爪开口").input_value()=="55.0")
    pg.locator(".action-foot .primary").click()
    pg.locator(".knot").nth(4).wait_for()
    wait_plan()
    check("Record point",pg.locator(".knot").count()==5)
    button("撤销序列变更 · Ctrl+Z").click()
    check("Undo",pg.locator(".knot").count()==4)
    button("重做 · Ctrl+Y").click()
    check("Redo",pg.locator(".knot").count()==5)
    nav("示教")
    button("上移点位").click()
    check("Reorder",pg.locator(".item.selected b").first.inner_text()=="P04")
    button("删除点位").click()
    check("Delete",pg.locator(".item").count()==4)
    wait_plan()
    nav("调姿")
    button("跳到点位 1").click()
    button("播放").click()
    pg.wait_for_timeout(1150)
    check("Timed playback",float(pg.locator(".track").get_attribute("aria-valuenow"))>.2)
    button("暂停").click()
    v=float(pg.locator(".track").get_attribute("aria-valuenow"))
    pg.wait_for_timeout(400)
    check("Pause",abs(float(pg.locator(".track").get_attribute("aria-valuenow"))-v)<.1)
    b=pg.locator(".track").bounding_box()
    pg.mouse.click(b["x"]+b["width"]*.5,b["y"]+21)
    pg.wait_for_timeout(250)
    check("Timeline scrub",abs(float(pg.locator(".track").get_attribute("aria-valuenow"))-6.1875)<.1)
    button("跳到点位 1").click()
    button("预设姿态").click()
    button("原点 · Home").click()
    shot(pg,"checked-home")
    check("Firmware Home",field("J3 角度").input_value()=="90.0")
    button("恢复所选点位").click()
    pg.get_by_role('button',name='视图图层').click()
    button("起始姿态叠影").click()
    button("关闭工具菜单").click(position={"x":350,"y":120})
    button("跳到点位 2").click()
    shot(pg,"checked-ghost")
    button("跳到点位 1").click()
    nav("场景")
    button("方块").click()
    for label,value in zip("XYZ",[207,-45,180]):
        fill("物体中心"+label,value)
    pg.locator(".tl-message.error").wait_for(timeout=20000)
    check("Scene collision", "重叠" in pg.locator(".tl-message.error").inner_text())
    shot(pg,"checked-blocked")
    button("删除障碍物").click()
    wait_plan()
    check("Scene recovery",pg.locator(".tl-message.error").count()==0)
    nav("Python")
    code=pg.get_by_label("生成的 Python 脚本").input_value()
    check("Python export",code.count("arm.move_j")==4 and "arm.preview()" in code)
    with pg.expect_download() as download_py:
        button("导出 Python 文件").click()
    standalone=OUT/"standalone.py"
    download_py.value.save_as(standalone)
    subprocess.run([sys.executable,"-I","-S",str(standalone)],cwd=OUT,timeout=16,check=True)
    pg.locator(".play[aria-label='暂停']").wait_for()
    button("暂停").click()
    check("Standalone file without SDK installation",Dummy(port=port).info()["revision"]==1)
    pg.locator(".project").click()
    with pg.expect_download() as download:
        button("导出工程").click()
    file=OUT/"decoded.json"
    download.value.save_as(file)
    data=json.loads(file.read_text(encoding="utf-8"))
    check("JSON export",len(data['program']['points'])==4)
    pg.locator(".project").click();button("从当前姿态新建").click()
    pg.locator(".dialog .primary").click()
    check("New sequence",pg.locator(".knot").count()==1)
    pg.locator('input[type=file]').set_input_files(str(file))
    wait_plan()
    check("JSON import",pg.locator(".knot").count()==4)
    pg.get_by_label("轨迹算法").select_option("moveit")
    check("No automatic ROS connection",Dummy(port=port).info()["ros"]["phase"]=="idle")
    pg.get_by_label("轨迹算法").select_option("local")
    wait_plan()
    r=Dummy(port=port)
    r.move_j([21,-19,99,0,62,28]).move_j([32,-18,100,0,55,35])
    r.preview(play=False)
    pg.locator(".knot").nth(2).wait_for(state="detached")
    check("SDK to GUI",abs(float(field("J1 角度").input_value())-21)<.05)
    pg.wait_for_timeout(550)
    pg.reload()
    pg.locator('body[data-ready="yes"]').wait_for()
    wait_plan()
    check("Model reload",pg.locator(".knot").count()==2)
    pg.locator(".project").click()
    button("离线回放绕障").click()
    button("暂停").wait_for()
    button("暂停").click()
    track=pg.locator(".track").bounding_box()
    pg.mouse.click(track["x"]+track["width"]*.48,track["y"]+20)
    pg.wait_for_timeout(500)
    check("Saved MoveIt track offline",pg.get_by_label("轨迹算法").input_value()=="moveit" and Dummy(port=port).info()["ros"]["phase"]=="idle")
    shot(pg,"recorded-detour",3700)
    pg.locator(".project").click()
    with pg.expect_download() as dl:
        button("导出工程").click()
    file=OUT/"selfcontained.json"
    dl.value.save_as(file)
    check("Recording export",len(json.loads(file.read_text("utf8"))["recording"]["rows"])>10)
    pg.locator('input[type=file]').set_input_files(str(file))
    pg.get_by_text("已导入 selfcontained.json",exact=True).wait_for()
    check("Recording restored offline",Dummy(port=port).info()["ros"]["phase"]=="idle")
    return confirmed

def main():
    server=LocalServer(0)
    thread=threading.Thread(target=server.serve_forever,daemon=True)
    thread.start()
    try:
        with sync_playwright() as pw:
            b=browser(pw)
            ctx=b.new_context(viewport={"width":1390,"height":850},device_scale_factor=1,locale="zh-CN",accept_downloads=True)
            page=open_page(ctx,server.url+("?software=1" if "--software" in sys.argv else ""))
            errors=[]
            page.on("pageerror",lambda e:errors.append(str(e)))
            try:
                cases=check_ui(page,server.server_port)
                assert not errors,errors
                output="software_checks.json" if "--software" in sys.argv else "browser_checks.json"
                (ROOT/"review"/output).write_text(json.dumps(dict(checks=cases,errors=errors),indent=2),encoding="utf-8")
            except Exception:
                shot(page,"browser-failure")
                raise
            finally:
                b.close()
    finally:
        server.shutdown()
        server.server_close()
if __name__=="__main__":
    main()
