from pathlib import Path
import json,sys,statistics,math,collections
def summarize(path):
 d=json.loads(Path(path).read_text(encoding='utf-8'))
 pairs=d["pairs"]
 good=[p for p in pairs if p["q_deg"] is not None]
 for k in ["top","wrist"]:
    seq=[p[k+"_seq"] for p in pairs];assert seq==sorted(set(seq))
 assert all(not p["execution_allowed"] and not p["hardware_synced"] and p['skew_ns']<=30000000 for p in pairs)
 assert all(p["joint_span_ns"]<=80000000 and p["left_joint_received_ns"]<=p["mid_ns"]<=p["right_joint_received_ns"] for p in good)
 skews=sorted(p['skew_ns']/1e6 for p in pairs)
 return dict(total=len(pairs),aligned=len(good),unpaired_joint=len(pairs)-len(good),reasons=dict(collections.Counter(p['reason'] for p in pairs)),skew_p50_ms=statistics.median(skews),skew_p95_ms=skews[math.ceil(len(skews)*.95)-1],skew_max_ms=max(skews),enabled_values=list(set(p['enabled'] for p in good)),q_range=[[min(p['q_deg'][i] for p in good),max(p['q_deg'][i] for p in good)] for i in range(6)],ms_max_joint_span=max(p['joint_span_ns']/1e6 for p in good),counts={k:len(v) for k,v in d["images"].items()})
if __name__=="__main__":
 for arg in sys.argv[1:]: print(json.dumps(summarize(arg),ensure_ascii=False))