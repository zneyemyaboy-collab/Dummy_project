"""仅从同机已有 URDF、存档标定批次及仿真生成可移植的实验数据。无设备或网络接口。"""
import os,sys,hashlib,json
from pathlib import Path
from xml.etree import ElementTree as ET

os.environ.update(OMP_NUM_THREADS="1",OPENBLAS_NUM_THREADS="1")
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
import numpy as np
import cv2
from dummy_studio.motion import ASSETS, MODEL

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def save(name,data):
    (ASSETS/name).write_text(json.dumps(data,separators=(",",":"),ensure_ascii=False,allow_nan=False),encoding="utf8")

def inertials():
    path=ROOT.parent/"ros2_ws/src/dummy_description/urdf/dummy_v2b_k230.urdf"
    assert sha(path)==MODEL["urdf"]
    data={}
    for link in ET.parse(path).getroot().findall("link"):
        d=link.find("inertial")
        if d is None:continue
        assert d.find("origin").get("rpy")=="0 0 0"
        data[link.get("name")]=dict(mass=float(d.find("mass").get("value")),
            center=list(map(float,d.find("origin").get("xyz").split())),
            full=[float(d.find("inertia").get("i"+k)) for k in ("xx","yy","zz","xy","xz","yz")])
    assert len(data)==7
    save("inertials.json",dict(urdf_sha256=sha(path),links=data))

def calibration():
    path=ROOT.parent/"K230_Dummy_USB/calibration_data/cam_top"
    batch=path/json.loads((path/"active_plane.json").read_text(encoding="utf8"))["version"]
    ref=json.loads((batch/"result.json").read_text(encoding="utf8"))
    board=ref["board"]
    detector=cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco,board["dictionary"])))
    H=np.array(ref["H_board_mm_from_pixel"],float)
    assert ref["kind"]=="plane" and ref["image_size"]==[640,480] and not ref["rotate_180"]
    err=[];samples=[];detail=[]
    def stats(a):
        return dict(rms=round(float(np.mean(np.square(a))**.5),4),p95=round(float(np.percentile(a,95)),4),peak=round(float(np.max(a)),4))
    used=set(i["sha256"] for i in ref["batches"]["fit"])
    for sample in ref["batches"]["verify"]:
        p=batch/sample["path"]
        assert sha(p)==sample["sha256"] and sha(p) not in used
        im=cv2.imdecode(np.frombuffer(p.read_bytes(),np.uint8),cv2.IMREAD_GRAYSCALE)
        assert im.shape==(480,640)
        corners,ids,_=detector.detectMarkers(im)
        assert ids is not None and len(ids)>=8
        residuals=[];marks=[]
        for box,uid in zip(corners,ids.ravel()):
            v=int(uid)-board["first_id"]
            if v<0 or v>=board["rows"]*board["columns"]:continue
            row,col=divmod(v,board["columns"])
            side=board["marker_length_mm"]
            expected=np.array([col,row])*(side+board["marker_separation_mm"])+side/2
            pixel=box[0].mean(axis=0)
            pts=H@np.r_[pixel,1.]
            mismatch=np.linalg.norm(expected-pts[:2]/pts[2])
            residuals.append(float(mismatch))
            marks.append([v,round(float(pixel[0]),3),round(float(pixel[1]),3),round(float(mismatch),4)])
        assert len(marks)>=8
        samples.append(dict(file=p.name,n=len(marks),**stats(residuals),marks=marks))
        err.extend(residuals)
    assert len(samples)==ref["verify_frames"]
    result=dict(version=ref["version"],sha256=sha(batch/"result.json"),frames=samples,n=len(err),**stats(err),
        board=board,size=ref["image_size"],opencv=cv2.__version__,coordinate="board_mm",method="tag_point_mean",images_stored=False)
    print("AprilTag",len(samples),len(err),stats(err),flush=True)
    save("plane_validation.json",result)

def demos():
    from dummy_studio.physics import experiment
    out=[]
    for opts in [{},{"mode":"open"},{"mode":"slip"},{"x":168,"y":-84,"grams":60},{"x":226,"y":-25,"grams":80}]:
        demo=experiment(opts)
        print(opts,demo["metrics"],flush=True)
        out.append(demo)
    assert out[0]["metrics"]["placed"] and out[0]["metrics"]["bilateral_ms"]>2000
    assert out[1]["metrics"]["lift"]<1 and out[1]["metrics"]["bilateral_ms"]==0
    assert not out[2]["metrics"]["placed"]
    assert np.array_equal(np.array(out[0]["rows"])[:,:7],np.array(out[1]["rows"])[:,:7])
    save("grasp.json",dict(cases=out))
    for demo in out:del demo["rows"]
    (ROOT/"review/grasp_metrics.json").write_text(json.dumps(out,ensure_ascii=False,indent=2),encoding="utf-8")

if __name__=="__main__":
    inertials();calibration()
    if "--calibration" not in sys.argv:demos()
