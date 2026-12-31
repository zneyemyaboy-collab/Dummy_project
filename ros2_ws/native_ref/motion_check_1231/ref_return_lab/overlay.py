"""Generate a no-actuation copy of the REF application. Only touches the bench build."""
from build_lab import FW, SRC, HERE, PREV, WORK, ADDED, need, protect, digest
import difflib
import shutil

def once(s, old, new):
    need(s.count(old)==1, "unexpected reference source: "+old[:88])
    return s.replace(old,new)

def replace_body(s, signature, body):
    need(s.count(signature)==1,"function differs: "+signature)
    start=s.index('\n{',s.index(signature))+2
    end=s.index('\n}',start)
    return s[:start]+'\n'+body+s[end:]

def transform(path,s):
    if path=="CMakeLists.txt":
        return s+"\n# Permanently isolated laboratory build, with no drive transport.\ntarget_compile_definitions(Core-STM32F4-fw.elf PRIVATE REF_RETURN_LAB=1)\ntarget_compile_options(Core-STM32F4-fw.elf PRIVATE -fstack-usage)\ntarget_link_options(Core-STM32F4-fw.elf PRIVATE -Wl,-u,ref_return_lab_marker)\n"
    if path=="Robot/instances/dummy_robot.h":
        s=once(s,'#include "instances/stream_controller.h"',
             '#include "instances/stream_controller.h"\n#include "instances/return_shadow.hpp"')
        return once(s,"    void StreamTick();","    void StreamTick();\n    ref_lab::Sample ReturnSample() const;\n    void ReturnTick();")
    if path=="Robot/instances/dummy_robot.cpp":
        s=once(s,'#include "task.h"','''#include "task.h"
#if !defined(REF_RETURN_LAB) || !defined(DUMMY_DIRECTED_IDLE_CAN) || !defined(DUMMY_STANDBY_POWER)
#error This overlay requires the isolated REF test configuration.
#endif
static void RejectBenchConflict();''')
        begin=s.index("void DummyRobot::SetEnable(bool _enable)")
        end=s.index("void DummyRobot::SetRGBEnable",begin)
        s=s[:begin]+(HERE/"adapter.inc").read_text("utf8")+"\n"+s[end:]
        s=once(s," : StandbyPower::Denied);"," : static_cast<uint8_t>(StandbyPower::Denied));")
        s=once(s,'const bool busy = commandMode == COMMAND_STREAM ||',
               'const bool busy = ref_lab::shadow.active() || commandMode == COMMAND_STREAM ||')
        s=once(s,'    snapshot.timestampUs = now;', '''    snapshot.timestampUs = now;
    // Only valid status reads count. An exchange or a malformed request cannot keep us alive.
    if (_inLen == 0 && _out && _outCap >= stream::kStateBytes)
        ref_lab::shadow.heartbeat(now);''')
        s=replace_body(s,'void DummyRobot::CommandHandler::EmergencyStop()', '''    taskENTER_CRITICAL();
    ref_lab::shadow.stop();
    taskEXIT_CRITICAL();
    ClearFifo();''')
        for name in ["Reboot","Homing","Resting","CalibrateHomeOffset","SetJointSpeed","SetJointAcceleration",
                     "SetCommandMode","StreamEnd","StreamTick","MoveJoints","UpdateJointAngles"]:
            s=replace_body(s,'void DummyRobot::'+name+'(', '    RejectBenchConflict();')
        for name in ['MoveJ','MoveL','StreamBegin']:
            s=replace_body(s,'bool DummyRobot::'+name+'(', '    RejectBenchConflict();\n    return false;')
        s=replace_body(s,'uint32_t DummyRobot::CommandHandler::ParseCommand(',
                       '    RejectBenchConflict();\n    return 0xFF;')
        s=replace_body(s,'size_t DummyRobot::StreamExchange(','    RejectBenchConflict();\n    return 0;')
        return s
    if path=="UserApp/main.cpp":
        begin=s.index('        const TickType_t wait = poller.pending()')
        end=s.index('#else',begin)
        s=s[:begin]+'''        // Passive inputs only. Never poll a real drive or replay missed timer ticks.
        if (!ulTaskNotifyTake(pdTRUE, portMAX_DELAY)) continue;
        taskENTER_CRITICAL();
        const uint32_t now = StreamClockUs();
        for (unsigned j=0;j<idle_can::kJoints;++j)
            idle_can::diag.axis[j].sample(now, dummy.motorJ[j+1]->lastReplyUs, stream::Config{}.staleUs);
        taskEXIT_CRITICAL();
'''+s[end:]
        s=once(s,'    idle_can::Poller poller;','    // Read-only lab target has no idle CAN sender.')
        begin=s.index("        if (dummy.IsEnabled())",s.index('void ThreadControlLoopFixUpdate('))
        end=s.index("\n    }\n}",begin)
        return s[:begin]+'''        dummy.ReturnTick();
        if (!dummy.standbyPower.requested)
            dummy.UpdateJointPose6D();'''+s[end:]
    if path=="UserApp/protocols/ascii_protocol.cpp":
        # Do not acknowledge motion as successful. STOP and DISABLE may only cancel a bench trace.
        for fn in ('OnUsbAsciiCmd','OnUart4AsciiCmd','OnUart5AsciiCmd'):
            s=replace_body(s,'void '+fn+'(','''    if (_cmd && _len >= 5 && !memcmp(_cmd,"!STOP",5))
        dummy.commandHandler.EmergencyStop();
    else if (_cmd && _len >= 8 && !memcmp(_cmd,"!DISABLE",8))
        dummy.SetEnable(false);
    Respond(_responseChannel, "REF LAB - DRIVE OUTPUT INHIBITED");''')
        return '#include <cstring>\n'+s
    if path=="UserApp/protocols/can_protocol.cpp":
        return once(s,'(cmd == 0x23 && rxHeader->DLC < 5)',
                    '(cmd == 0x23 && (rxHeader->DLC < 5 || data[4] > 1))')
    if path=="Bsp/communication/interface_can.cpp":
        s=replace_body(s,'void HAL_CAN_ErrorCallback(','''    CAN_context* ctx=get_can_ctx(hcan);
    if (ctx) ++ctx->unexpected_errors; // never resubmit a mailbox in the lab''')
        s=replace_body(s,'bool TrySendIdleAngle(', '    (void) node;\n    return false;')
        return replace_body(s,'void CanSendMessage(','''    (void) txData; (void) txHeader;
    if (canCtx) ++canCtx->unexpected_errors; // an attempted TX is a fault, never a transmission''')
    if path=="Core/Src/can.c":
        need(s.count('Init.Mode = CAN_MODE_NORMAL;')==2,'CAN mode drift')
        s=s.replace('Init.Mode = CAN_MODE_NORMAL;','Init.Mode = CAN_MODE_SILENT;')
        for pin in (9,13):
            start=s.index('    GPIO_InitStruct.Pin = GPIO_PIN_'+str(pin)+';')
            end=s.index('    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);',start)
            s=s[:start]+f'''    GPIO_InitStruct.Pin = GPIO_PIN_{pin};
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Alternate = 0;
'''+s[end:]
        return s
    if path=="Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c":
        return replace_body(s,'HAL_StatusTypeDef HAL_CAN_AddTxMessage(','''  (void) hcan; (void) pHeader; (void) aData; (void) pTxMailbox;
  return HAL_ERROR;''')
    raise RuntimeError(path)

CHANGED=('CMakeLists.txt','Robot/instances/dummy_robot.h','Robot/instances/dummy_robot.cpp','UserApp/main.cpp',
         'UserApp/protocols/ascii_protocol.cpp','UserApp/protocols/can_protocol.cpp',
         'Bsp/communication/interface_can.cpp','Core/Src/can.c',
         'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c')

def materialize():
    protect()
    diff=[]
    for name in CHANGED:
        # Preserve the original bytes on the reference side, including legacy 8-bit comments.
        before=(FW/name).read_bytes().decode('utf8','surrogateescape')
        text=before.replace('\r\n','\n')
        after=transform(name,text)
        dest=SRC/name
        need(dest.resolve()==dest.absolute() and dest.is_file(),'non-local output')
        diff.extend(difflib.unified_diff(text.splitlines(True),after.splitlines(True),
                    fromfile='installed/'+name,tofile='shadow/'+name,n=2))
        if '\r\n' in before:after=after.replace('\n','\r\n')
        data=after.encode('utf8','surrogateescape')
        if dest.read_bytes()!=data:dest.write_bytes(data)
    for name in ADDED:
        p=(PREV if name=='rest_start.h' else HERE)/name
        dest=SRC/'Robot/instances'/name
        need(dest.resolve()==dest.absolute(),'aliased header')
        if not dest.is_file() or digest(p)!=digest(dest):shutil.copyfile(p,dest)
    (HERE/'isolation.diff').write_bytes(''.join(diff).encode('utf8','replace'))
