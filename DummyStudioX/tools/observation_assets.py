"""只导出观察标尺、已记录的关节角和标定数字。绝不读取或导出相机照片。"""
import json
from pathlib import Path
BASE=Path(__file__).resolve().parents[1]
ROOT=BASE.parent
def read(f):
    return json.loads(f.read_text(encoding="utf-8-sig"))
def build():
    p=ROOT/"K230_Dummy_USB/calibration_data"
    wrist=read(p/"results/vision_calibration_active.json")
    assert wrist["status"]=="accepted_for_read_only_projection"
    plane=p/"cam_top"
    version=read(plane/"active_plane.json")["version"]
    top=read(plane/version/"result.json")
    assert top["model"]=="plane_homography" and top["image_size"]==[640,480] and top["camera"]=="cam_top"
    assert not top["image"]["rotate_180"]
    ack,n,rows=read(ROOT/"ros2_ws/src/dummy_driver/data/rest_record.json")
    assert ack=="ACK" and n==len(rows) and n==193
    assert all(a[0]<b[0] for a,b in zip(rows,rows[1:]))
    board=top["board"]
    data=dict(wrist=dict(width=wrist["image"]["width"],height=wrist["image"]["height"],
              matrix=wrist["camera_matrix"],rotate=wrist["image"]["rotate_180"],reference_only=True),
              top=dict(board=[board["board_width_mm"],board["board_height_mm"]],version=version,
              pixel_to_board=top["H_board_mm_from_pixel"],board_to_pixel=top["H_pixel_from_board_mm"],
              reference_only=True),history=dict(name="REF 收纳位实测记录",source="rest_record.json",
              rows=[[r[0]-rows[0][0],*r[6],r[2],r[3],r[4],r[5]] for r in rows]))
    (BASE/"dummy_studio/assets/observation.json").write_text(
        json.dumps(data,ensure_ascii=False,allow_nan=False,separators=(",",":")),encoding="utf-8")
    print(len(rows),"samples",version)
if __name__=="__main__":build()
