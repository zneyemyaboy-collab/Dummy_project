"""Only one physical trajectory: J1 0 to +1 degree, hold, back to zero."""
from pathlib import Path
import math, sys, json

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"src/dummy_driver"))
from dummy_driver.checks import NAMES,REST
from dummy_driver.ref_motion import Plan


def approved():
    times=[k*.05 for k in range(101)]
    points=[]
    for t in times:
        a=min(1., t/2.,(5.-t)/2.)
        q1=round(.5*(1.-math.cos(math.pi*a)),6)
        points.append([q1,*REST[1:]])
    return Plan.from_dict(dict(names=list(NAMES),seconds=times,degrees=points,
                    goal_deg=[.09]*6,path_deg=[.45,.15,.15,.15,.15,.15],settle_s=2.))

if __name__=="__main__":
    print(json.dumps(approved().as_dict(),indent=2))
