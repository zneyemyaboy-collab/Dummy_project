"""Build only in a separate workspace. Never flashes or accesses a board."""
from motor_model import *
from stage import SRC,OUT,BIN,CURRENT,invoke,source_check
import shutil
import difflib

INCLUDE='#include "instances/rest_hold.h"'
GATE="""    // Revalidate in REF before the normal activation edge.
    // This is an extra refusal condition, never a new way to enable.
    if (_enable && isEnabled)
        return;
    if (_enable)
    {
        taskENTER_CRITICAL();
        const uint32_t now = StreamClockUs();
        uint32_t ages[6];
        bool gearOK = true;
        for (unsigned i = 0; i < 6; ++i)
        {
            gearOK = gearOK && motorJ[i+1]->reduction == (i == 5 ? 1 : 50);
            ages[i] = idle_can::diag.axis[i].age(now, motorJ[i+1]->lastReplyUs);
        }
        const bool qualified = gearOK && standbyPower.status() == StandbyPower::Awake &&
            commandMode == DEFAULT_COMMAND_MODE && streamCtrl.GetState() == stream::STATE_IDLE &&
            streamCtrl.GetFault() == stream::FAULT_NONE && !streamWatchdog && !streamClamped &&
            rest_start::checkAndReduce(currentJoints.a, REST_POSE.a, targetJoints.a,
                                       ages, dynamicJointSpeeds.a);
        taskEXIT_CRITICAL();
        if (!qualified)
            return;
    }
"""

def patch():
    source_check()
    assert read(WORK/'base.json')['image']==CURRENT
    p=REF/'Robot/instances/dummy_robot.cpp'
    assert sha(p)==read(WORK/'base.json')['source']
    orig=p.read_text(encoding='utf8')
    assert orig.count(INCLUDE)==1
    s=orig.replace(INCLUDE,INCLUDE+'\n#include "instances/rest_start.h"')
    anchor='    if (!_enable && commandMode == COMMAND_STREAM)'
    assert s.count(anchor)==1
    s=s.replace(anchor,GATE+anchor)
    return orig,s

def build_candidate():
    orig,text=patch()
    target=SRC/'Robot/instances'
    assert target.resolve().is_relative_to(WORK.resolve()) and not target.resolve().is_relative_to(REF.resolve())
    (target/'dummy_robot.cpp').write_text(text,encoding='utf8')
    shutil.copy2(HERE/'rest_start.h',target/'rest_start.h')
    (HERE/'candidate.diff').write_text(''.join(difflib.unified_diff(orig.splitlines(True),text.splitlines(True),
        fromfile='installed/dummy_robot.cpp',tofile='candidate/dummy_robot.cpp')),encoding='utf8')
    invoke(['cmake','--build',str(OUT),'-j','3'],'candidate.log')
    assert sha(BIN)!=CURRENT
    assert sha(REF/'Robot/instances/dummy_robot.cpp')==read(WORK/'base.json')['source']
    out={'scope':'isolated bench build only; no deployment',
         'baseline_sha256':CURRENT, 'candidate_sha256':sha(BIN),'bytes':BIN.stat().st_size,
         'overlay':sha(HERE/'rest_start.h'),'cpp':sha(target/'dummy_robot.cpp'),
         'installed_source_unchanged':True}
    write(HERE/'candidate_build.json',out)
    print(out)
if __name__=='__main__': build_candidate()
