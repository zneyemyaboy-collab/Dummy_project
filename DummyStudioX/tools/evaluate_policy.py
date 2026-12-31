"""仅用本地双视角验证集做开环比较。禁止采集、上传、下载、训练、运动或修改原数据。"""
from pathlib import Path
import os,sys,hashlib,json,time,math,re
os.environ.update(OMP_NUM_THREADS="2",OPENBLAS_NUM_THREADS="1",MKL_NUM_THREADS="2")
BASE=Path(__file__).resolve().parents[1]
PROJ=BASE.parent/"K230_Dummy_USB"
sys.path.insert(0,str(PROJ/"tools/imitation"))
import numpy as np
import torch
from torchvision import transforms
from PIL import Image
from act_model import ACTConfig,ACTPolicy,TemporalEnsembler

def metrics(pred,target,state):
    err=abs(pred-target)
    return dict(mae=[round(float(v),5) for v in err.mean(0)],p95=[round(float(v),5) for v in np.percentile(err,95,axis=0)],
                mean_deg=round(float(err[:,:6].mean()),5),peak_deg=round(float(err[:,:6].max()),5),
                hold_deg=round(float(abs(target[:,:6]-state[:,:6]).mean()),5),
                gripper_mae=round(float(err[:,6].mean()),5))

def run():
    torch.set_num_threads(2)
    torch.set_num_interop_threads(1)
    torch.manual_seed(179)
    weights=PROJ/"runs/pick_cube_v2_dual/best.pt"
    data_root=PROJ/"datasets/pick_cube_v2_dual"
    before=hashlib.sha256(weights.read_bytes()).hexdigest()
    ck=torch.load(weights,map_location="cpu",weights_only=True)
    cfg=ACTConfig.from_dict(ck["config"])
    cfg.pretrained_backbone=False
    assert list(cfg.camera_names)==["cam_top","cam_wrist"] and cfg.state_dim==7 and cfg.action_dim==7
    model=ACTPolicy(cfg)
    model.load_state_dict(ck["model_state"],strict=True)
    model.eval()
    extra=ck["extra"]
    print('setup',extra,cfg.img_size,flush=True)
    norm={k:np.asarray(v,dtype=np.float32) for k,v in ck["norm_stats"].items()}
    tf=transforms.Compose([transforms.Resize(tuple(cfg.img_size),interpolation=transforms.InterpolationMode.BICUBIC),
        transforms.ToTensor(),transforms.Normalize([.485,.456,.406],[.229,.224,.225])])
    lead=int(extra["target_lead"]) if extra["target_mode"]=="obs_next" else 0
    assert extra["target_mode"] in ("obs_next","action")
    summary=dict(model="ACT",kind="offline_validation",weights_sha256=before,epoch=extra["epoch"],fps=float(extra["fps"]),
        dimensions=list(cfg.img_size),chunk=cfg.chunk_size,mode=extra["target_mode"],lead=lead,images_stored=False,episodes=[])
    yhat=[];recent=[];direct=[];truth=[];observed=[];clock=[]
    summary['weights']={'default_order':'oldest_first','default_k':.01,'recent_half_life_frames':1.5}
    with torch.inference_mode():
        for name in extra["val_episodes"]:
            assert re.fullmatch(r"episode_\d{4}",name)
            episode=data_root/name
            with np.load(episode/"data.npz",allow_pickle=False) as data:
                states=np.array(data["obs_state"],dtype=np.float32)
                targets=np.array(data["action"],dtype=np.float32)
                stamps=np.array(data["timestamps"],dtype=float)
            assert states.shape==targets.shape and len(stamps)==len(states) and np.all(np.diff(stamps)>0)
            expected=targets.copy()
            if lead:
                expected[:,:6]=states[np.minimum(np.arange(len(states))+lead,len(states)-1),:6]
            assert all(len(list((episode/c).glob("*.jpg")))>=len(states) for c in cfg.camera_names)
            ensemble=TemporalEnsembler(cfg.chunk_size,7)
            # 原实现按旧到新的顺序加权。额外对照固定为 1.5 帧半衰期，只在此实验中使用。
            recent_filter=TemporalEnsembler(cfg.chunk_size,7,k=-math.log(2.)/1.5)
            out=[];seq=[];newest=[];first=[]
            for i,state in enumerate(states):
                img={}
                for cam in cfg.camera_names:
                    with Image.open(episode/cam/f"{i:06d}.jpg") as im:
                        img[cam]=tf(im.convert("RGB")).unsqueeze(0)
                normed=torch.from_numpy((state-norm["state_mean"])/norm["state_std"]).unsqueeze(0)
                t0=time.perf_counter()
                pred=model(img,normed,actions=None)["pred_actions"][0].numpy()
                clock.append(1000*(time.perf_counter()-t0))
                chunk=pred*norm["action_std"]+norm["action_mean"]
                a=ensemble.update(chunk)
                newest.append(recent_filter.update(chunk))
                first.append(chunk[0].copy())
                assert np.isfinite(a).all()
                out.append(a.copy())
                seq.append([round(float(stamps[i]-stamps[0]),6),*[round(float(x),5) for x in expected[i]],*[round(float(x),5) for x in a]])
            results=metrics(np.asarray(out),expected,states)
            recent_metrics=metrics(np.asarray(newest),expected,states)
            direct_metrics=metrics(np.asarray(first),expected,states)
            recent.append(np.asarray(newest));direct.append(np.asarray(first))
            print(name,len(states),results["mean_deg"],"hold",results["hold_deg"],"recent",recent_metrics["mean_deg"],"direct",direct_metrics["mean_deg"],flush=True)
            yhat.append(np.array(out));truth.append(expected);observed.append(states)
            userinfo=json.loads((episode/"info.json").read_text(encoding="utf8"))
            summary["episodes"].append(dict(name=name,n=len(states),info_steps=int(userinfo["num_steps"]),
                seconds=seq[-1][0],metrics=results,rows=seq,recent_metrics=recent_metrics,direct_metrics=direct_metrics,
                recent=np.round(np.array(newest,dtype=float),5).tolist(),direct=np.round(np.array(first,dtype=float),5).tolist()))
    summary["metrics"]=metrics(np.vstack(yhat),np.vstack(truth),np.vstack(observed))
    summary["recent_metrics"]=metrics(np.vstack(recent),np.vstack(truth),np.vstack(observed))
    summary["direct_metrics"]=metrics(np.vstack(direct),np.vstack(truth),np.vstack(observed))
    summary["n"]=len(clock)
    summary["latency_ms"]=[round(float(v),2) for v in np.percentile(clock,[50,95])]
    assert hashlib.sha256(weights.read_bytes()).hexdigest()==before
    (BASE/"dummy_studio/assets/policy.json").write_text(json.dumps(summary,allow_nan=False,separators=(",",":")),encoding="utf-8")
    for ep in summary["episodes"]:del ep["rows"],ep["recent"],ep["direct"]
    (BASE/"review/act_metrics.json").write_text(json.dumps(summary,allow_nan=False,indent=2),encoding="utf-8")
    print(summary["n"],summary["metrics"],flush=True)
if __name__=="__main__":run()
