"""不启动 VM 和串口的自动化回归。"""
import gzip
import importlib.util
import json
import math
import os
from pathlib import Path
import threading
import unittest
import urllib.error
import urllib.request
from unittest.mock import patch

import numpy as np
from dummy_studio import Dummy,StudioError
from dummy_studio.collision import Scene
from dummy_studio.motion import ASSETS,LIMITS,MODEL,PRESETS,angles,frames,interpolate,pose,rpy_matrix,solve_ik,task
from dummy_studio.planner import Planner, check_vm, validate_result
from dummy_studio.server import LocalServer

ROOT=Path(__file__).resolve().parents[1]
A=[0,-22,98,-15,63,68]
B=[-30,-20,108,-5,66,52]
C=[16,-14,109,8,70,75]
SAMPLE=task(dict(points=[dict(q=q) for q in [A,B,C,A]]))

def read_source(relative):
    path=ROOT.parent/relative
    spec=importlib.util.spec_from_file_location("math_only",path)
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module

class GeometryTest(unittest.TestCase):
    def test_asset_slices(self):
        data=gzip.decompress((ASSETS/"arm.bin.gz").read_bytes())
        self.assertEqual(len(data),MODEL["bytes"])
        for p in MODEL["parts"]:
            for obj in [p]+([p["lod"]] if "lod" in p else []):
                for key in ("xyz","normal","index"):
                    self.assertEqual(obj[key]%4,0)
                ids=np.frombuffer(data,offset=obj["index"],dtype="<u2" if obj["v"]<65536 else "<u4",count=obj["faces"]*3)
                self.assertLess(ids.max(),obj["v"])
        self.assertGreater(sum(p["faces"] for p in MODEL["parts"]),1000000)

    @unittest.skipUnless((ROOT.parent/"K230_Dummy_USB/canmv/dummy_kinematics.py").exists(),"不在原仓库中")
    def test_firmware_equivalence(self):
        fw=read_source("K230_Dummy_USB/canmv/dummy_kinematics.py")
        rng=np.random.default_rng(7741)
        for q in [*PRESETS.values(),A,B,C,*rng.uniform(LIMITS[:,0],LIMITS[:,1],(160,6))]:
            ref=fw.forward_kinematics(q)
            f=frames(q)
            np.testing.assert_allclose(ref["T_base_tcp"],f["tcp"],atol=1.e-5)
            np.testing.assert_allclose(ref["T_base_wrist_before_j6"],f["wrist_before_j6"],atol=1.e-5)
            np.testing.assert_allclose(f["gripper_center"][:3,3],f["tcp"][:3,3]+125.*f["tcp"][:3,2],atol=1.e-7)

    def test_frames(self):
        self.assertEqual(PRESETS["resting"],[0,-75,180,0,0,0])
        self.assertEqual(PRESETS["home"],[0,0,90,0,0,0])
        self.assertEqual(pose(PRESETS["home"],"tcp")["xyz"],[222,0,307])
        self.assertEqual(pose(PRESETS["home"])["xyz"],[347,0,307])
        cam=frames(A)["k230_camera_optical"]
        np.testing.assert_allclose(cam,frames(A[:5]+[286])["k230_camera_optical"],atol=1e-10)

    def test_joint_limits(self):
        for q in [A[:-1],[True,*A[1:]], [0]*6, [171,*A[1:]],[0,-76,*A[2:]],A[:5]+[math.inf],A[:5]+[math.nan],A[:5]+[721]]:
            with self.assertRaises(ValueError):angles(q)
        for q in [LIMITS[:,0],LIMITS[:,1],A]:
            np.testing.assert_allclose(angles(q),q)

    def test_ik_roundtrip(self):
        rng=np.random.default_rng(249)
        for _ in range(90):
            q=rng.uniform(LIMITS[:,0],LIMITS[:,1])
            seed=np.clip(q+rng.normal(0,2,6),LIMITS[:,0],LIMITS[:,1])
            expected=pose(q)
            sol=solve_ik(seed,expected["xyz"],expected["rpy"])
            out=pose(sol)
            self.assertLess(math.dist(out["xyz"],expected["xyz"]),.026)
            self.assertLess(np.linalg.norm(rpy_matrix(out["rpy"])-rpy_matrix(expected["rpy"])),.0006)

    def test_ik_drag(self):
        for tool in ["tcp","gripper_center"]:
            xyz=pose(A,tool)["xyz"]
            xyz[0]+=10
            q=solve_ik(A,xyz,tool=tool,quick=True)
            self.assertLess(math.dist(xyz,pose(q,tool)["xyz"]),.03)
        with self.assertRaises(ValueError):solve_ik(A,[1000,0,0])
        with self.assertRaises(ValueError):solve_ik(A,[0,0,0],tool="world")

    def test_collisions(self):
        sc=Scene([])
        for q in [A,B,C,*PRESETS.values()]:
            self.assertIsNone(sc.check(q))
        self.assertEqual(sc.check([0,40,140,0,25,0])[1],"桌面")
        self.assertIn("连杆 5",sc.check([-29.71,-8.85,160.43,135.61,-84.74,-422.86]))
        self.assertEqual(sc.check([-17.86,69.38,138.73,168.49,-96.35,-373.72]),["底座","夹爪"])
        block=dict(center=pose(A)["xyz"],size=[45,45,45],name="测试")
        self.assertIn("测试",Scene([block]).check(A))

    def test_trajectory(self):
        result=Planner().plan(SAMPLE)
        rows=np.array(result["rows"])
        self.assertEqual(result["source"],"local")
        self.assertAlmostEqual(result["marks"][-1],12.375)
        self.assertGreaterEqual(result["checked"],len(rows))
        dt=np.diff(rows[:,0])
        self.assertGreater(dt.min(),0)
        vel=np.diff(rows[:,1:7],axis=0)/dt[:,None]
        acc=np.diff(vel,axis=0)/((dt[1:]+dt[:-1])[:,None]*.5)
        self.assertLess(abs(vel).max(),15.002)
        self.assertLess(abs(acc).max(),80.01)
        for t,p in zip(result["marks"],SAMPLE["points"]):
            np.testing.assert_allclose(rows[rows[:,0]==t,1:7][0],p["q"],atol=1e-6)

    def test_gaps_and_invalid_obstacles(self):
        for data in [dict(engine="hardware"),dict(speed=0),dict(speed=25),dict(boxes=[dict(size=[1,-1,1],center=[1,2,3])]),
                     dict(points=[]),dict(points=[dict(q=A,gap=-2)]*2),dict(points=[dict(q=A)]*49)]:
            with self.assertRaises(ValueError):
                task({**SAMPLE,**data})
        req=task(dict(points=[dict(q=A,gap=25),dict(q=B,gap=32)],engine="moveit"))
        with patch.object(Planner,"start",side_effect=AssertionError("不应启动 VM")):
            with self.assertRaisesRegex(ValueError,"25 mm"):Planner().plan(req)

    def test_double_check_between_points(self):
        a,b=[*A],[*A]
        a[0],b[0]=-45,45
        obj=Scene([dict(name="障碍",center=pose(A)["xyz"],size=[46]*3)])
        self.assertIsNone(obj.check(a))
        self.assertIsNone(obj.check(b))
        with self.assertRaisesRegex(ValueError,"障碍"):obj.audit([[0,*a,25],[5,*b,25]])

    def test_ros_result_validation(self):
        request=task(dict(points=[dict(q=A),dict(q=B)],engine="moveit"))
        def base():
            return dict(source="moveit",marks=[0,2],rows=[[0,*A,25],[2,*B,25]])
        validate_result(base(),request)
        for idx,n,bad in [(1,0,math.inf),(1,0,-1),(1,1,-171),(1,1,1),(0,0,.5),(0,7,0),(1,4,math.nan)]:
            result=base()
            result["rows"][idx][n]=bad
            with self.assertRaises(ValueError):validate_result(result,request)

    def test_vm_rules(self):
        good={"VMState":"poweroff","USBFilterActive1":"off","Forwarding(0)":"SSH,tcp,127.0.0.1,6022,,22"}
        check_vm(good)
        for change in [{"VMState":"saved"},{"USBFilterActive2":"on"},{"Forwarding(0)":""}]:
            with self.assertRaises(RuntimeError):check_vm({**good,**change})
        p=Planner()
        with patch("dummy_studio.planner.vbox") as vbox:
            p.close(release=True)
            vbox.assert_not_called()
        vm={"VMState":"running","UUID":"uuid","VMStateChangeTime":"recent","SessionName":"headless"}
        with patch("dummy_studio.planner.vm_info",return_value=vm),patch("dummy_studio.planner.vbox") as vbox:
            p.started_vm=("uuid","old")
            p.close(release=True)
            vbox.assert_not_called()
            p.started_vm=("uuid","recent")
            p.close(release=True)
            vbox.assert_called_once_with("controlvm","SwitchPi_dummy","acpipowerbutton")

class LocalTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.server=LocalServer(0)
        cls.port=cls.server.server_port
        cls.worker=threading.Thread(target=cls.server.serve_forever,daemon=True)
        cls.worker.start()
    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.server.server_close()
        cls.worker.join(2.)
    def test_offline(self):
        with patch("subprocess.Popen",side_effect=AssertionError("离线模式不能启动子进程")):
            robot=Dummy(port=self.port)
            self.assertTrue(robot.info()["simulation"])
            robot.move_j(A).move_j(B)
            self.assertEqual(robot.plan()["source"],"local")
            state=robot.preview(play=False)
            event=robot._request("events")
            self.assertEqual(state["revision"],event["revision"])
            self.assertFalse(event["play"])
            self.assertEqual(event["task"]["points"][1]["q"],B)
            self.assertTrue(robot.home().fk()["xyz"][0]>300)

    def test_api_deny(self):
        with self.assertRaises(ValueError):Dummy(mode="live")
        with self.assertRaises(StudioError):Dummy(port=self.port)._request("enable",{})
        op=urllib.request.build_opener(urllib.request.ProxyHandler({}))
        for headers in [{},{"Origin":"https://example.invalid","X-Dummy-Studio":"1"},{"Host":"example.test","X-Dummy-Studio":"1"}]:
            req=urllib.request.Request(self.server.url+"api/ros/start",b"{}",headers={**headers,"Content-Type":"application/json"})
            with self.assertRaises(urllib.error.HTTPError) as ex:op.open(req,timeout=2)
            self.assertEqual(ex.exception.code,403)
        for path in ["../","assets/../planner.py","api/execute"]:
            with self.assertRaises(urllib.error.HTTPError):op.open(self.server.url+path,timeout=2)

    def test_move_l(self):
        r=Dummy(port=self.port).move_j(A)
        xyz=np.array(r.fk()["xyz"])
        r.move_l(*(xyz+[10,8,5]))
        self.assertLess(math.dist(r.fk()["xyz"],xyz+[10,8,5]),.03)
        self.assertEqual(len(r.points),4)
        old=r.snapshot()
        with self.assertRaises(ValueError):r.move_l(900,200,300)
        self.assertEqual(old,r.snapshot())
        r.gripper.open().gripper.close()
        self.assertEqual(r.points[-1]["gap"],0)
        self.assertTrue(r.preview()["simulation"])

    def test_invalid_pose(self):
        with self.assertRaisesRegex(StudioError,"J3"):Dummy(port=self.port).move_j([0]*6).preview()
        with self.assertRaisesRegex(StudioError,"可达"):Dummy(port=self.port).move_j(A).ik([1500,0,0])

if __name__=="__main__":
    unittest.main()
