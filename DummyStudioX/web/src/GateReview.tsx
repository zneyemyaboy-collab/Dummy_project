import React,{useEffect,useRef,useState} from "react";
import {Download,LockKeyhole,ShieldAlert,X,Check,ArrowRight,ClipboardCheck,LoaderCircle,RotateCcw} from "lucide-react";
import {Trial} from "./trial";
import {download} from "./model";
import "./gate.css";

export function GateReview({t}:{t:Trial}){
  const el=useRef<HTMLDialogElement>(null);
  const [faults,show]=useState(false);
  const close=()=>t.openReview(false);
  useEffect(()=>{const d=el.current;if(!d)return;d.showModal();return ()=>d.close()},[]);
  const g=t.gate,r=t.checkResult;
  if(t.checkOpen)return <dialog className="gate-sheet" ref={el} aria-label="离线自检" onCancel={close}>
    <div className="gate-title"><ClipboardCheck/><h2>离线自检</h2><span>独立内存模型</span><button aria-label="关闭自检" onClick={close}><X/></button></div>
    <div className="gate-body">
      {t.checking?<div className="check-pending"><LoaderCircle className="spin"/>正在重放固定用例和异常条件…</div>:
        t.checkError?<p className="check-error">{t.checkError}</p>:r&&<>
        <div className={"gate-summary"+(r.count===r.passed?" verified":"")}>
          {r.count===r.passed?<Check/>:<ShieldAlert/>}<div><strong>{r.count===r.passed?"离线功能自检通过":"部分离线检查未通过"}</strong>
            <p>Studio {r.version} · {r.ran_at.slice(0,19).replace("T"," ")} · 耗时 {r.elapsed.toFixed(2)} 秒</p></div>
          <div><b>{r.passed} / {r.count}</b><small>已通过</small></div>
        </div>
        <div className="gate-table-scroll"><table><thead><tr><th>检查项</th><th>结果</th><th>说明</th></tr></thead>
          <tbody>{r.items.map(i=><tr key={i.name}><th>{i.name}</th><td className={i.ok?"valid":"out"}>{i.ok?"符合预期":"未通过"}</td><td>{i.detail}</td></tr>)}</tbody>
        </table></div>
        <p className="gate-note">故障测试以拦截异常并停止为通过条件。错误应答、过期反馈和看门狗异常下，未确认退出时继续保持锁定。</p>
      </>}
      <div className="gate-conclusion"><LockKeyhole/><p>只检查本机软件。MoveIt 使用内置规划记录，实验数据核对关键结果。未连接机械臂、相机或 Ubuntu，不能据此放行真机。</p></div>
    </div>
    <div className="gate-actions">
      <button disabled={!r} onClick={()=>download("Dummy-offline-check.json",JSON.stringify(r,null,2),"application/json")}><Download/>导出结果</button>
      <button disabled={t.checking} onClick={()=>void t.check()}><RotateCcw/>重新检查</button>
      <button onClick={close}>回到试验台<ArrowRight/></button>
    </div>
  </dialog>;
  if(!g)return null;
  const visit=(n:number)=>n.toFixed(4)+"°";
  return <dialog className="gate-sheet" ref={el} aria-label="真机前复核" onCancel={close} onClick={e=>{
    const r=el.current?.getBoundingClientRect();
    if(r&&(e.clientX<r.left||e.clientX>r.right||e.clientY<r.top||e.clientY>r.bottom))close();
  }}>
    <div className="gate-title"><LockKeyhole/><h2>真机前复核</h2><span>离线证据</span><button aria-label="关闭复核" onClick={close}><X/></button></div>
    <div className="gate-body">
      <div className="gate-summary"><ShieldAlert/><div><strong>历史起点均未满足回位条件</strong>
        <p>100 + 40 条存档和 1 条休眠快照经原隔离回位判据复核。当前真机状态未知。</p></div>
        <div><b>{g.refused} / {g.checked}</b><small>姿态拒绝</small></div></div>
      <div className="gate-nav">
        <button aria-pressed={!faults} onClick={()=>show(false)}>六轴核对</button>
        <button aria-pressed={faults} onClick={()=>show(true)}>回位故障测试</button>
      </div>
      {!faults?<><div className="gate-table-scroll"><table><thead><tr><th>关节</th><th>最近快照</th><th>回位起始范围</th><th>超出起始范围</th><th>超模型行程</th></tr></thead>
        <tbody>{g.axis.map(a=><tr key={a.axis}><th>J{a.axis}</th><td>{visit(a.latest)}</td><td>{a.lo}° ～ {a.hi}°</td>
          <td className={a.denied?"out":""}>{a.denied?visit(Math.max(a.lo-a.latest,a.latest-a.hi)):"—"}</td>
          <td className={a.outside_model?"out":""}>{a.outside_model?"超限":"—"}</td></tr>)}</tbody>
      </table></div>
      <p className="gate-note">快照采于 {g.at.slice(0,19).replace("T"," ")}。J2、J3 的回位入口范围与正常模型行程不同。该快照仅用于离线诊断，不能作为预检起点。</p>
      <div className="gate-conclusion"><ClipboardCheck/><p>现场先只读核对六轴和机械零位，查清偏差来源。当前版本没有真机执行入口，虚拟复位不会改变实机或修改限位。</p></div></>:<>
        <div className="gate-table-scroll"><table><thead><tr><th>注入场景</th><th>锁定时刻</th><th>有效帧</th><th>检查结果</th></tr></thead>
          <tbody>{g.cases.map(v=><tr key={v.title}><th>{v.title}</th><td>{v.t.toFixed(3)} s</td><td>{v.valid}</td>
            <td className="valid">{v.latched?"保持锁定":"未通过"}</td></tr>)}</tbody>
        </table></div>
        <p className="gate-note">每个故障在隔离控制器中单独注入。锁定后继续输入 12 个周期并再次请求，确认未产生新目标。锁定时刻从本次模拟请求开始计时。</p>
        <div className="gate-conclusion"><Check/><p>合格对照来自独立虚拟台架，逐帧重算了 {g.traces} 帧，最大目标差 {g.peak_error_deg.toExponential(2)}°。这组对照未使用上面的历史起点。</p></div></>}
    </div>
    <div className="gate-actions">
      <button onClick={()=>download("Dummy-recovery-review.json",JSON.stringify(g,null,2),"application/json")}><Download/>导出复核数据</button>
      <button onClick={close}>回到试验台<ArrowRight/></button>
    </div>
  </dialog>
}
