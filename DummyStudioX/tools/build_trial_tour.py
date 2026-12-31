"""把本次实际录屏、截图和本地验收数字编成无需服务器的导览。"""
from pathlib import Path
import html,json
ROOT=Path(__file__).resolve().parents[1]
REV=ROOT/"review"
def load(f):return json.loads((REV/f).read_text(encoding="utf8"))
def main():
    film=load("trial_video.json")
    metrics=load("act_metrics.json")
    grid=load("physics_grid.json")
    checks=load("selfcheck.json")
    report=load("ros_trial.json")
    assert film["decoded"] and not grid["issues"] and checks["passed"]==checks["count"]==10
    assert report["firmware"]["status"]=="success" and not report["large"]["accepted"]
    words=[
        "切到试验台，先跑一键自检。点红色峰值定位，再看只降速怎样保留原路径。",
        "选六轴往返，装载起点、唤醒并使能虚拟模型。切换关节或误差视图核对反馈。",
        "往返终点与起点相同。即使末端误差接近零，过程中反馈停滞也会被拦下。",
        "在抓取特写中对比标准组与低摩擦组。方块跟随接触力运动，开口和指尖力同步更新。",
        "查看顶视图标记残差、ACT 预测和分段回收。三个数据源都可离线查看。",
        "核对六轴历史偏差和故障锁定记录。历史姿态没有作为台架起点，也不能代表当前实机。"]
    buttons=[]
    pictures=[("轨迹预检","峰值定位"),("虚拟控制","六轴反馈"),("冻结拦截","冻结拦截"),("抓取特写","夹指接触"),("顶视复核","标定残差"),("真机前复核","回位限制")]
    for i,(c,ex) in enumerate(zip(film["chapters"],words)):
        s=int(c["start"])
        buttons.append('<button type="button" data-start="%.3f" data-note="%s"><em>%02d:%02d</em><span>%s</span><i>›</i></button>'%(
            c["start"],html.escape(ex),s//60,s%60,html.escape(c["title"])))
    assert len(buttons)==6
    thumbs="".join('<a href="%s.png" target="_blank" rel="noopener"><img src="%s.png" alt="%s" loading="lazy"><span>%s ↗</span></a>'%(n,n,n,k) for n,k in pictures)
    assert all((REV/(n+".png")).exists() for n,_ in pictures)
    active=[s for s in grid["samples"] if s["placed"]]
    values=[("保持基线",metrics["metrics"]["hold_deg"]),("只取最新",metrics["direct_metrics"]["mean_deg"]),
            ("近期加权",metrics["recent_metrics"]["mean_deg"]),("原时间集成",metrics["metrics"]["mean_deg"])]
    bars="".join('<div class="bar"><span>%s</span><i><b style="width:%.1f%%"></b></i><strong>%.2f°</strong></div>'%(n,v/5.*100,v) for n,v in values)
    template=(ROOT/"tools/trial-tour.html").read_text(encoding="utf8")
    replacements=dict(chapters="".join(buttons),thumbs=thumbs,bars=bars,
        duration=f"{int(film['duration_s'])//60:02d}:{int(film['duration_s'])%60:02d}",
        count=str(len(grid["samples"])),placed=str(len(active)),negative=str(len(grid["samples"])-len(active)),
        peak=f"{max(s['error'] for s in active):.3f}",frames=str(report["firmware"]["commands"]),
        points=str(report["after"]["count"]),warnings=str(report["large"]["groups"]))
    for k,v in replacements.items():template=template.replace("{{"+k+"}}",v)
    assert "{{" not in template
    (REV/"试验台导览.html").write_text(template,encoding="utf8")
if __name__=="__main__":main()
