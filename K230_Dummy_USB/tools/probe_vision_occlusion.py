"""短时视觉诊断：记录候选被拒的元数据，不取新帧、不改变判断或控制机械臂。"""

import argparse
import json
import serial
from verify_vision_pipeline import remote, state


INSTALL = '''def _occ_install(color):
 import color_detect
 from vision_pipeline import ticks_diff
 detector=color_detect._active_detector
 if detector is None:
  raise RuntimeError('vision not running')
 original=detector._candidate_from_feature
 records=[]
 def probe(img,name,feature,roi,allow_statistics=True):
  if name!=color:
   return original(img,name,feature,roi,allow_statistics)
  reference=detector.tracker.partial_reference(name,feature,detector._frame_timestamp_ms)
  anchors=[{'id':t['id'],'state':t['state'],'age':ticks_diff(detector._frame_timestamp_ms,t['last_seen']),'box':tuple(t['full_reference'][k] for k in ('x','y','w','h')),'pixels':t['full_reference']['pixels'],'lab':t['full_reference']['lab']} for t in detector.tracker.tracks if t['full_reference'] is not None and t['data']['color']==name]
  record={k:feature.get(k) for k in ('x','y','w','h','cx','cy','pixels','solidity','fill_ratio','components')}
  result=original(img,name,feature,roi,allow_statistics)
  samples=[]
  if feature['w']>=24 and feature['h']>=12:
   for px in (feature['x']+4,feature['x']+feature['w']//2-4,feature['x']+feature['w']-12):
    region=(px,feature['y']+3,8,6)
    st=img.get_statistics(roi=region)
    samples.append({'roi':region,'lab':(st.l_mean(),st.a_mean(),st.b_mean()),'sd':(st.l_stdev(),st.a_stdev(),st.b_stdev())})
  record.update(color=name,frame=detector._frame_index,reference_id=reference['track_id'] if reference is not None else None,anchors=anchors,result=None if result is None else {k:result.get(k) for k in ('color','confidence','is_partial','occlusion_reason')},reason=detector.candidate_judge.last_rejection,lab=feature.get('lab'),probes=feature.get('probes'),upper_samples=samples)
  if len(records)>=6:
   del records[0]
  records.append(record)
  return result
 detector._candidate_from_feature=probe
 def read():
  return list(records)
 def restore():
  if detector._candidate_from_feature is probe:
   detector._candidate_from_feature=original
 return read,restore
_occ_read,_occ_restore=_occ_install(%r)
del _occ_install
print('CHECK=',True)
'''


def main():
    import time
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='COM11')
    parser.add_argument('--color', default='YELLOW', choices=('RED','BLUE','SKIN','YELLOW','GREEN'))
    args = parser.parse_args()
    port = serial.Serial(port=None, baudrate=115200, timeout=.1, write_timeout=2)
    port.dtr = False
    port.rts = False
    port.port = args.port
    with port:
        print('STATE', json.dumps(state(port), ensure_ascii=False))
        try:
            remote(port, 'exec(' + ascii(INSTALL % args.color) + ')')
            time.sleep(2)
            records = remote(port, "print('CHECK=',_occ_read())")
            print('CANDIDATES', json.dumps(records, ensure_ascii=False))
        finally:
            cleanup = "_occ_restore() if '_occ_restore' in globals() else None\nglobals().pop('_occ_read',None)\nglobals().pop('_occ_restore',None)\nprint('CHECK=',True)"
            remote(port, 'exec(' + ascii(cleanup) + ')')


if __name__ == '__main__':
    main()
