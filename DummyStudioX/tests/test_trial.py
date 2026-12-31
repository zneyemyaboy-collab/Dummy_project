"""Studio 1.2 的台架回归，仅运行内存虚拟设备与隔离 HTTP 服务。"""
from __future__ import annotations
import hashlib,json,math,threading,time,unittest
import subprocess
from unittest.mock import patch
from pathlib import Path
import numpy as np

from dummy_studio import Dummy, StudioError
from dummy_studio.audit import analyze,at_rest_case,make_fixture,safe_rows,scan,CAPS
from dummy_studio.bench import Bench,Desk,FAULTS,ProgressWatch
from dummy_studio.motion import ASSETS,MODEL,LIMITS,PRESETS,pose
from dummy_studio.refsim import checks,ref_motion
from dummy_studio.refsim.twin import Model,HERE
from dummy_studio.server import LocalServer
from dummy_studio.lab import Lab
from dummy_studio.planner import Planner, SSH, WORKER

A=[0,-22,98,-15,63,68]
B=[.5,-22.3,98.2,-15.1,63.1,68.25]

def ready(source="cycle"):
    d=Desk()
    r=d.check(dict(source=source))
    d.action(dict(op="load",id=r["id"]))
    d.action(dict(op="wake"))
    d.action(dict(op="enable"))
    return d,r

class TrajectoryTests(unittest.TestCase):
    def test_boundaries(self):
        self.assertEqual(tuple(map(tuple,LIMITS)),checks.LIMITS)
        self.assertEqual((CAPS["velocity"],CAPS["acceleration"],CAPS["excursion"],CAPS["start"]),(5.,20.,3.,.1))
        self.assertEqual((CAPS["duration"],CAPS["watchdog_ms"],CAPS["period_ms"],CAPS["deadline_ms"]),(20.,250,20.,120.))

    def test_model_source(self):
        doc=json.loads((HERE/"manifest.json").read_text(encoding="utf-8"))
        self.assertFalse(doc["hardware"])
        for file in ("model.cpp","stream_controller.cpp","stream_controller.h"):
            self.assertEqual(hashlib.sha256((HERE/file).read_bytes()).hexdigest(),doc["files"][file])
        for source in HERE.glob("*.py"):
            text=source.read_text(encoding="utf-8")
            for term in ("import serial","import usb","import rclpy","import socket","import hid","import requests"):
                self.assertNotIn(term,text)
        d=Model(A)
        try:
            self.assertTrue(d.device().verified)
            self.assertNotIn(342,d.calls)
        finally:d.close()

    def test_retime(self):
        r=analyze(dict(source="fast"))
        self.assertFalse(r["ok"])
        self.assertIsNotNone(r["retime"])
        b=analyze(dict(source="fast",retime=True))
        self.assertTrue(b["ok"])
        self.assertLessEqual(b["speed"],5.00001)
        self.assertLessEqual(b["accel"],20.00001)
        self.assertNotEqual(b["id"],r["id"])
        self.assertAlmostEqual(b["duration"],r["candidate_seconds"],places=6)
        self.assertEqual([v[1:] for v in b["rows"]],[v[1:] for v in r["rows"]])
        self.assertEqual(r["id"],analyze(dict(source="fast"))["id"])

    def test_route_rejection(self):
        r=analyze(dict(source="detour"))
        self.assertFalse(r["ok"])
        self.assertTrue(r["driver_reason"])
        self.assertEqual(len(r["issues"]),11)
        self.assertEqual(r["first"]["axis"],4)
        excursion=next(v for v in r["issues"] if v["code"]=="excursion" and v["axis"]==4)
        self.assertAlmostEqual(excursion["first"],.4)
        self.assertGreater(excursion["peak"],93)
        self.assertAlmostEqual(excursion["peak_time"],6.5)
        self.assertIsNone(r["retime"])
        with self.assertRaises(ValueError):analyze(dict(source="detour",retime=True))

    def test_separate_intervals(self):
        r=scan([[i,*A,25+(i%2)] for i in range(5)],[])
        issue=next(v for v in r["issues"] if v["code"]=="gripper")
        self.assertEqual(issue["windows"],[[1,1],[3,3]])
        self.assertIsNone(r["retime"])

    def test_archived_values_never_loaded(self):
        h=at_rest_case()
        self.assertTrue(h["historical"])
        self.assertFalse(h["usable_as_start"])
        self.assertEqual(h["limit_axes"],[2,3])
        self.assertNotEqual(h["q"],Desk().q)
        with self.assertRaises(ValueError):analyze(dict(source="archive"))
        with self.assertRaises(ValueError):Desk().action(dict(op="load",q=h["q"]))

    def test_hard_and_soft(self):
        r=scan([[0,*A,25],[.8,A[0],-75.2,*A[2:],25]],[])
        self.assertTrue({"hard","soft","velocity","excursion"}.issubset({q["code"] for q in r["issues"]}))
        self.assertGreater(r["checked"],r["count"])
        a=list(checks.REST)
        inward=[a[0],a[1]+1,a[2]-1,*a[3:]]
        r=scan([[0,*a,25],[1,*inward,25]],[])
        self.assertNotIn("soft",{q["code"] for q in r["issues"]})
        r=scan([[0,*inward,25],[1,*a,25]],[])
        self.assertIn("soft",{q["code"] for q in r["issues"]})

    def test_input_shape(self):
        for t in (-1,0,1e-10,math.inf,math.nan,True,None,[]):
            with self.subTest(t=t):
                with self.assertRaises(ValueError):safe_rows([[0,*A,25],[t,*B,25]])
        with self.assertRaises(ValueError):safe_rows([[0,*A,25],[1,*B,61]])
        for field in ["enabled","execute","power","id","ok","rows","usb","device","serial","skip","speed_limit"]:
            with self.assertRaises(ValueError):analyze({"source":"cycle",field:True})
        with self.assertRaises(ValueError):analyze(dict(source="program",program={"engine":"moveit","points":[{"q":A},{"q":B}]}))

    def test_scene_blocked(self):
        data={"points":[dict(q=A),dict(q=B)],"speed":2,
              "boxes":[dict(name="fixture",center=pose(A)["xyz"],size=[85,85,85])]}
        result=analyze(dict(program=data))
        self.assertFalse(result["ok"])
        self.assertIsNone(result["retime"])
        self.assertTrue(any(a["code"]=="collision" and "fixture" in a["detail"] for a in result["issues"]))

    def test_both_valid_plans(self):
        for case in ("cycle","moveit"):
            r=analyze({"source":case})
            self.assertTrue(r["ok"])
            self.assertFalse(r["execution_allowed"])
            self.assertEqual(len(r["axes"]),6)
            self.assertEqual(r["first"],None)
            self.assertTrue(r["duration"]>0 and r["checked"]>=r["count"])

class FirmwareTests(unittest.TestCase):
    def test_permissions(self):
        d=Desk()
        for op in ["run","grip","jog","enable","origin","rest","home","calibrate","power","connect"]:
            with self.assertRaises(ValueError):d.action(dict(op=op))
        for field in ["port","q","enabled","usb","force","immediate"]:
            with self.assertRaises(ValueError):d.action({"op":"wake",field:True})
        self.assertEqual(d.phase,"sleep")

    def test_stale_precheck(self):
        d=Desk()
        r=d.check({"source":"cycle"})
        with self.assertRaises(ValueError):d.check(dict(source="missing"))
        with self.assertRaises(ValueError):d.action(dict(op="load",id=r["id"]))
        d.check(dict(source="moveit"))
        with self.assertRaises(ValueError):d.action(dict(op="load",id=r["id"]))

    def test_valid_firmware_runs(self):
        for source in ("cycle","moveit"):
            d,r=ready(source)
            s=d.action(dict(op="run",id=r["id"]),immediate=True)
            rec=s["receipt"]
            self.assertFalse(s["execution_allowed"])
            self.assertTrue(s["simulated"])
            self.assertTrue(rec["confirmed"])
            self.assertEqual(rec["status"],"success")
            self.assertEqual(rec["stop_requests"],1)
            self.assertEqual(rec["counters"],(0,0))
            self.assertGreater(rec["commands"],10)
            self.assertEqual(len(s["trace"]),rec["commands"]+2)
            self.assertTrue(rec["summary"]["stream_idle"])
            self.assertTrue(0<rec["peak"]<.5)
            self.assertLessEqual(max(abs(v-goal) for v,goal in zip(s["q"],r["rows"][-1][1:7])),.25)
            delta=d.snapshot({"run_id":s["run_id"],"since":s["total"]-3})
            self.assertEqual(delta["trace"],s["trace"][-3:])
            self.assertEqual(d.snapshot({"run_id":999,"since":1})["trace_start"],0)

    def test_fault_matrix_never_retries(self):
        for fault in FAULTS[1:]:
            with self.subTest(fault=fault):
                d,r=ready()
                s=d.action(dict(op="run",id=r["id"],fault=fault),immediate=True)
                rec=s["receipt"]
                self.assertEqual(s["phase"],"fault")
                self.assertEqual(rec["status"],"fault")
                self.assertTrue(rec["injected"])
                self.assertEqual(rec["stop_requests"],1)
                self.assertEqual(rec["commands"],dict(freeze=11,delay=6,watchdog=6,bad_ack=7,stale=7)[fault])
                if fault in ("bad_ack","stale","watchdog"):self.assertFalse(rec["confirmed"])
                if fault=="watchdog":self.assertEqual(rec["counters"][0],1)
                if fault=="freeze":self.assertIn("反馈停滞",rec["reason"])
                with self.assertRaises(ValueError):d.action(dict(op="run",id=r["id"]))
                self.assertEqual(d.action(dict(op="reset"))["phase"],"idle")
                self.assertFalse(d.snapshot()["enabled"])

    def test_return_to_start_not_enough(self):
        w=ProgressWatch()
        for i in range(40):w.inspect(.02*i,A,A)
        with self.assertRaisesRegex(Exception,"反馈停滞"):
            for i in range(40):w.inspect(.8+.02*i,[.01*i,*A[1:]],A)
        d,r=ready()
        self.assertEqual(r["rows"][0][1:7],r["rows"][-1][1:7])
        self.assertEqual(d.action(dict(op="run",id=r["id"],fault="freeze"),immediate=True)["phase"],"fault")

    def test_stop_disable_halt(self):
        for op,expected in [("stop","ready"),("disable","idle"),("halt","locked")]:
            d,r=ready()
            d.action(dict(op="run",id=r["id"]))
            limit=time.monotonic()+2.
            while d.snapshot()["total"]<3 and time.monotonic()<limit:time.sleep(.008)
            self.assertEqual(d.phase,"running")
            with self.assertRaises(ValueError):d.check(dict(source="moveit"))
            d.action(dict(op=op))
            self.assertTrue(d.stopped.wait(2.))
            self.assertEqual(d.phase,expected)
            self.assertEqual(d.receipt["stop_requests"],1)
            self.assertNotEqual(d.receipt["status"],"success")
            if op=="halt":
                with self.assertRaises(ValueError):d.action(dict(op="enable"))
            d.close()

    def test_jog_limits_and_grip(self):
        d,r=ready()
        for _ in range(3):d.action(dict(op="jog",axis=1,step=1),immediate=True)
        self.assertTrue(2.6<d.q[0]<=3)
        for step in [1.,0.,True,.7,1.2]:
            with self.assertRaises(ValueError):d.action(dict(op="jog",axis=1,step=step),immediate=True)
        with self.assertRaises(ValueError):d.action(dict(op="run",id=r["id"]))
        with self.assertRaises(ValueError):d.action(dict(op="home"))
        with self.assertRaises(ValueError):d.action(dict(op="rest"))
        self.assertEqual(d.action(dict(op="origin"),immediate=True)["phase"],"ready")
        d.action(dict(op="grip",gap=49))
        self.assertEqual(d.snapshot()["trace_gap"],25)
        with self.assertRaises(ValueError):d.action(dict(op="run",id=r["id"]))
        d.action(dict(op="disable"));d.action(dict(op="sleep"))
        self.assertEqual(d.phase,"sleep")

    def test_session_independence(self):
        b=Bench();a=b.handle("open",{});d=b.handle("open",{})
        self.assertNotEqual(a["key"],d["key"])
        b.handle("command",dict(key=a["key"],op="wake"))
        self.assertEqual(b.handle("status",dict(key=d["key"]))["phase"],"sleep")
        with self.assertRaises(ValueError):b.handle("command",dict(key="x",op="enable"))
        b.handle("close",dict(key=a["key"]))
        with self.assertRaises(ValueError):b.handle("status",dict(key=a["key"]))
        b.close()
        with self.assertRaises(RuntimeError):b.handle("open",{})

class ArchiveTests(unittest.TestCase):
    def test_selfcheck(self):
        lab=Lab()
        with self.assertRaises(ValueError):lab.handle("check",dict(engine="usb"))
        d=lab.handle("check",{})
        self.assertFalse(d["execution_allowed"])
        self.assertEqual(d["count"],10)
        self.assertEqual(d["count"],d["passed"],d["items"])

    def test_recovery_gate(self):
        g=Lab().handle("replay",dict(name="gate"))
        self.assertEqual((g["checked"],g["refused"]),(141,141))
        self.assertEqual([a["axis"] for a in g["axis"] if a["denied"]],[1,4,5,6])
        self.assertEqual([a["axis"] for a in g["axis"] if a["outside_model"]],[2,3])
        self.assertLess(g["peak_error_deg"],.00005)
        self.assertEqual(g["traces"],369)
        self.assertTrue(all(c["latched"] for c in g["cases"]) and len(g["cases"])==6)
        self.assertEqual([v["latest"] for v in g["axis"]],at_rest_case()["q"])

    def test_dynamic_contrast(self):
        data=Lab().handle("replay",{"name":"grasp"})
        self.assertTrue(data["replay"])
        self.assertFalse(data["execution_allowed"])
        g,o,s,*others=data["cases"]
        self.assertEqual(np.asarray(g["rows"]).shape,(516,25))
        self.assertEqual(g["steps"],5150)
        self.assertTrue(np.array_equal(np.asarray(g["rows"])[:,:7],np.asarray(o["rows"])[:,:7]))
        self.assertTrue(g["metrics"]["placed"])
        self.assertLess(g["metrics"]["error"],1.)
        self.assertGreater(g["metrics"]["bilateral_ms"],4900)
        self.assertFalse(o["metrics"]["placed"])
        self.assertLess(o["metrics"]["lift"],.1)
        self.assertFalse(s["metrics"]["placed"])
        self.assertTrue(0<s["metrics"]["lift"]<20)
        for demo in data["cases"]:
            self.assertTrue(demo["vision"]["synthetic"])
            self.assertLess(demo["vision"]["error"],.6)
            self.assertEqual(demo["metrics"]["unexpected"],[])
            self.assertTrue(np.allclose(np.linalg.norm(np.asarray(demo["rows"])[:,18:22],axis=1),1,atol=2.e-6))
            self.assertTrue(np.isfinite(demo["rows"]).all())
        self.assertTrue(all(d["metrics"]["placed"] for d in others))

    def test_records(self):
        lab=Lab()
        for name in ["../arm.bin","snapshot","camera","actual",""]:
            with self.assertRaises(ValueError):lab.handle("replay",{"name":name})
        plane=lab.handle("replay",{"name":"plane"})
        err=np.array([v[3] for f in plane["frames"] for v in f["marks"]])
        self.assertEqual(err.size,224)
        self.assertAlmostEqual(float((err**2).mean()**.5),plane["rms"],places=3)
        self.assertFalse(plane["images_stored"])
        h=lab.handle("replay",{"name":"recovery"})
        self.assertEqual(len(h["rows"]),369)
        self.assertTrue(h["simulated"])
        self.assertEqual(h["rows"][-1][-1],1)
        self.assertFalse(checks.in_range(h["rows"][0][7:13]))
        self.assertEqual(h["rows"][-1][7:13],list(checks.REST))

    def test_policy_metrics(self):
        p=Lab().handle("replay",dict(name="policy"))
        self.assertEqual(p["n"],1630)
        self.assertEqual(len(p["episodes"]),9)
        self.assertFalse(p["images_stored"])
        self.assertFalse(p["execution_allowed"])
        self.assertGreater(p["metrics"]["mean_deg"],p["metrics"]["hold_deg"])
        mat=np.vstack([v["rows"] for v in p["episodes"]])
        self.assertEqual(mat.shape,(p["n"],15))
        for key in ("metrics","recent_metrics","direct_metrics"):
            if key not in p:continue
            pred=mat[:,8:15] if key=="metrics" else np.vstack([v[key.split("_")[0]] for v in p["episodes"]])
            err=abs(pred-mat[:,1:8])
            self.assertAlmostEqual(float(err[:,:6].mean()),p[key]["mean_deg"],places=4)
            self.assertAlmostEqual(float(err[:,6].mean()),p[key]["gripper_mae"],places=4)

    def test_compute_unavailable(self):
        with patch("dummy_studio.lab.find_spec",return_value=None):
            lab=Lab()
            self.assertFalse(lab.handle("replay",dict(name="grasp"))["can_compute"])
            with self.assertRaises(RuntimeError):lab.handle("grasp",{})

class ClientTests(unittest.TestCase):
    def test_ssh_only_has_no_power_path(self):
        p=Planner();p.remote=True;p.attach_only=True
        with patch("dummy_studio.planner.vm_info",side_effect=AssertionError) as inventory, \
             patch("dummy_studio.planner.vbox",side_effect=AssertionError) as vbox, \
             patch("pathlib.Path.is_file",return_value=True), \
             patch("dummy_studio.planner.shutil.which",return_value="ssh"), \
             patch("dummy_studio.planner.subprocess.run",return_value=subprocess.CompletedProcess([],0,stdout=b"",stderr=b"")) as client:
            argv=p._command()
            self.assertEqual(argv[:-1],SSH)
            self.assertIn("StrictHostKeyChecking=yes",argv)
            self.assertIn("IdentitiesOnly=yes",argv)
            self.assertIn("127.0.0.1",argv[-2])
            self.assertIn("allow_motion:=false",argv[-1])
            self.assertIn("allow_gripper:=false",argv[-1])
            self.assertIn("options.plan_only=True",argv[-1])
            self.assertEqual(client.call_args.args[0][:-1],SSH)
            self.assertFalse(p.status()["owned"])
            p.close(release=True)
            inventory.assert_not_called()
            vbox.assert_not_called()
        p.remote=False
        with self.assertRaises(ValueError):p.start(attach=True)
        p.remote=True;p.started_vm=("id","time")
        with self.assertRaises(ValueError):p.start(attach=True)

    def test_existing_workspace_rejects_unverified_ssh(self):
        p=Planner();p.remote=True
        with patch("dummy_studio.planner.vm_info",side_effect=AssertionError), \
             patch("pathlib.Path.is_file",return_value=True), \
             patch("dummy_studio.planner.shutil.which",return_value="ssh"), \
             patch("dummy_studio.planner.subprocess.run",return_value=subprocess.CompletedProcess([],255,stderr=b"Host key verification failed")):
            with self.assertRaisesRegex(RuntimeError,"SSH"):p.start(attach=True)
            self.assertEqual(p.phase,"error")
            self.assertTrue(p.attach_only)
            self.assertIsNone(p.proc)
        p.close(release=True)

    def test_loopback(self):
        server=LocalServer(0)
        th=threading.Thread(target=server.serve_forever,daemon=True);th.start()
        try:
            with patch.object(server.studio.observation,"_launch",side_effect=AssertionError) as obs,patch.object(server.studio.planner,"start",side_effect=AssertionError) as ros:
                arm=Dummy(port=server.server_port,timeout=7)
                with self.assertRaises(StudioError):arm._request("ros/attach",{"host":"127.0.0.1"})
                with self.assertRaises(StudioError):Dummy("observe",port=server.server_port).bench()
                self.assertFalse(arm.experiment("plane")["execution_allowed"])
                with arm.bench() as b:
                    arm.move_j(A).move_j(B)
                    r=b.inspect()
                    if r["retime"]:r=b.inspect(retime=True)
                    self.assertTrue(r["ok"])
                    with self.assertRaises(StudioError):b.command("load",device="any")
                    b.command("load");b.command("wake");b.command("enable")
                    b.command("run")
                    state=b.wait()
                    self.assertEqual(state["receipt"]["status"],"success")
                    self.assertEqual(b.command("disable")["phase"],"idle")
                    b.command("sleep")
                with self.assertRaises(StudioError):b.status()
                self.assertFalse(server.studio.bench.clients)
                self.assertEqual(server.studio.revision,0)
                self.assertFalse(obs.called or ros.called)
        finally:
            server.shutdown();server.server_close();th.join(timeout=1.)
