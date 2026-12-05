#include "common_inc.h"

extern DummyRobot dummy;


// 夹爪 V3 文本指令（只在 USB 口）。不经过 Fibre，不改变协议描述，K230 照常认固件。
//   #HAND_GET                → ok <开口 mm> <目标 mm> <电流 A> <走完 0/1> <回包年龄 ms> <使能 0/1>
//                              回包年龄一直是 60000 说明夹爪不在线
//   #HAND_MOVE <mm> [mm/s]   → 开口给定 0～66 mm；给了速度就先改速度（5～300 mm/s）
//   #HAND_CURRENT <A>        → 电流上限 0～1.8 A（= 夹持力上限，1 A 约单侧 8 N），不写 EEPROM
//   #HAND_ENABLE <0|1>
//   #HAND_SET_ZERO           → 当前位置存成零点（= 开口 33 mm），夹爪失能时才接受；会写驱动板 EEPROM
static void OnHandAsciiCmd(const char* _cmd, StreamSink &_responseChannel)
{
    DummyHand* hand = dummy.hand;
    std::string s(_cmd);
    float a = 0, b = 0;

    if (s.rfind("#HAND_GET", 0) == 0)
    {
        Respond(_responseChannel, "ok %.2f %.2f %.3f %lu %lu %d",
                hand->link.opening, hand->link.target, hand->link.current,
                hand->link.finished, hand->link.replyAgeMs, hand->IsEnabled() ? 1 : 0);
    } else if (s.rfind("#HAND_MOVE", 0) == 0)
    {
        int n = sscanf(_cmd, "#HAND_MOVE %f %f", &a, &b);
        if (n < 1)
            Respond(_responseChannel, "error HAND_MOVE needs <mm> [mm/s]");
        else if (n == 2 && !hand->SetSpeed(b))
            Respond(_responseChannel, "error HAND_MOVE bad speed");
        else if (!hand->SetOpening(a))
            Respond(_responseChannel, "error HAND_MOVE bad opening");
        else
            Respond(_responseChannel, "ok HAND_MOVE %.2f %.1f", hand->link.target, hand->link.speed);
    } else if (s.rfind("#HAND_CURRENT", 0) == 0)
    {
        if (sscanf(_cmd, "#HAND_CURRENT %f", &a) != 1 || !handv3::IsFinite(a))
            Respond(_responseChannel, "error HAND_CURRENT needs <A>");
        else
        {
            hand->SetMaxCurrent(a);
            Respond(_responseChannel, "ok HAND_CURRENT %.2f", hand->link.maxCurrent);
        }
    } else if (s.rfind("#HAND_ENABLE", 0) == 0)
    {
        unsigned long en = 0;
        if (sscanf(_cmd, "#HAND_ENABLE %lu", &en) != 1)
            Respond(_responseChannel, "error HAND_ENABLE needs 0 or 1");
        else
        {
            hand->SetEnable(en != 0);
            Respond(_responseChannel, "ok HAND_ENABLE %d", hand->IsEnabled() ? 1 : 0);
        }
    } else if (s.rfind("#HAND_SET_ZERO", 0) == 0)
    {
        if (hand->ApplyHome())
            Respond(_responseChannel, "ok HAND_SET_ZERO");
        else
            Respond(_responseChannel, "error HAND_SET_ZERO hand is enabled, send #HAND_ENABLE 0 first");
    } else
        Respond(_responseChannel, "error unknown HAND command");
}


void OnUsbAsciiCmd(const char* _cmd, size_t _len, StreamSink &_responseChannel)
{
    uint8_t  i;
    /*---------------------------- ↓ Add Your CMDs Here ↓ -----------------------------*/
    if (_cmd[0] == '!' )
    {
        std::string s(_cmd);
        if (s.find("STOP") != std::string::npos)
        {
            dummy.commandHandler.EmergencyStop();
            Respond(_responseChannel, "Stopped ok");
        } else if (s.find("START") != std::string::npos)
        {
            dummy.SetEnable(true);
            Respond(_responseChannel, "Started ok");
        } else if (s.find("HOME") != std::string::npos)
        {
            dummy.Homing();
            Respond(_responseChannel, "Started ok");
        } else if (s.find("CALIBRATION") != std::string::npos)
        {
            dummy.CalibrateHomeOffset();
            Respond(_responseChannel, "calibration ok");
        } else if (s.find("RESET") != std::string::npos)
        {
            dummy.Resting();
            Respond(_responseChannel, "Started ok");
        } else if (s.find("DISABLE") != std::string::npos)
        {
            dummy.SetEnable(false);
            Respond(_responseChannel, "Disabled ok");
        } else if (s.find("OPEN") != std::string::npos)
        {
            dummy.hand->SetAngle(30);
            Respond(_responseChannel, "30 ok");
        } else if (s.find("CLOSE") != std::string::npos)
        {
            dummy.hand->SetAngle(0);
            Respond(_responseChannel, "0 ok");
        }
    } else if (_cmd[0] == '#')
    {
        std::string s(_cmd);
        if (s.rfind("#HAND_", 0) == 0)
        {
            OnHandAsciiCmd(_cmd, _responseChannel);
        } else if (s.find("GETJPOS") != std::string::npos)
        {
            Respond(_responseChannel, "ok %.2f %.2f %.2f %.2f %.2f %.2f",
                    dummy.currentJoints.a[0], dummy.currentJoints.a[1],
                    dummy.currentJoints.a[2], dummy.currentJoints.a[3],
                    dummy.currentJoints.a[4], dummy.currentJoints.a[5]);
        } else if (s.find("GETLPOS") != std::string::npos)
        {
            dummy.UpdateJointPose6D();
            Respond(_responseChannel, "ok %.2f %.2f %.2f %.2f %.2f %.2f",
                    dummy.currentPose6D.X, dummy.currentPose6D.Y,
                    dummy.currentPose6D.Z, dummy.currentPose6D.A,
                    dummy.currentPose6D.B, dummy.currentPose6D.C);
        } else if (s.find("SET_DCE_KP") != std::string::npos)
        {
            uint32_t kp;
            uint32_t node;
            sscanf(_cmd, "#SET_DCE_KP %lu %lu", &node, &kp);
            if (node >= 1 & node <= 6){
                dummy.motorJ[node]->SetDceKp(kp);
                Respond(_responseChannel, "ok SET MOTOR [%lu] DCE_KP [%lu]", node, kp);
            }
            else {
                Respond(_responseChannel, "error SET MOTOR [%lu] DCE_KP [%lu] is wrong", node, kp);
            }
        } else if (s.find("SET_DCE_KI") != std::string::npos)
        {
            uint32_t kp;
            uint32_t node;
            sscanf(_cmd, "#SET_DCE_KI %lu %lu", &node, &kp);
            if (node >= 1 & node <= 6){
                dummy.motorJ[node]->SetDceKi(kp);
                Respond(_responseChannel, "ok SET MOTOR [%lu] DCE_KI [%lu]", node, kp);
            }
            else {
                Respond(_responseChannel, "error SET MOTOR [%lu] DCE_KI [%lu] is wrong", node, kp);
            }
        } else if (s.find("SET_DCE_KD") != std::string::npos)
        {
            uint32_t kp;
            uint32_t node;
            sscanf(_cmd, "#SET_DCE_KD %lu %lu", &node, &kp);
            if (node >= 1 & node <= 6){
                dummy.motorJ[node]->SetDceKd(kp);
                Respond(_responseChannel, "ok SET MOTOR [%lu] DCE_KD [%lu]", node, kp);
            }
            else {
                Respond(_responseChannel, "error SET MOTOR [%lu] DCE_KD [%lu] is wrong", node, kp);
            }
        } else if (s.find("REBOOT") != std::string::npos)
        {
            uint32_t node;
            sscanf(_cmd, "#REBOOT %lu", &node);
            if (node >= 1 & node <= 6){
                dummy.motorJ[node]->Reboot();
                Respond(_responseChannel, "ok REBOOT MOTOR [%lu]", node);
            }
            else {
                Respond(_responseChannel, "error REBOOT MOTOR [%lu] is wrong", node);
            }
        }else if (s.find("CMDMODE") != std::string::npos)
        {
            uint32_t mode;
            sscanf(_cmd, "#CMDMODE %lu", &mode);
            dummy.SetCommandMode(mode);
            Respond(_responseChannel, "ok Set command mode to [%lu]", mode);
        } else
            Respond(_responseChannel, "ok");
    } else if (_cmd[0] == '>' || _cmd[0] == '@' || _cmd[0] == '&')
    {
        uint32_t freeSize = dummy.commandHandler.Push(_cmd);
        Respond(_responseChannel, "%d", freeSize);
    }

/*---------------------------- ↑ Add Your CMDs Here ↑ -----------------------------*/
}


void OnUart4AsciiCmd(const char* _cmd, size_t _len, StreamSink &_responseChannel)
{
    /*---------------------------- ↓ Add Your CMDs Here ↓ -----------------------------*/
    if (_cmd[0] == '!' || !dummy.IsEnabled())
    {
        std::string s(_cmd);
        if (s.find("STOP") != std::string::npos)
        {
            dummy.commandHandler.EmergencyStop();
            Respond(_responseChannel, "Stopped ok");
        } else if (s.find("START") != std::string::npos)
        {
            dummy.SetEnable(true);
            Respond(_responseChannel, "Started ok");
        } else if (s.find("HOME") != std::string::npos)
        {
            dummy.Homing();
            Respond(_responseChannel, "Started ok");
        } else if (s.find("CALIBRATION") != std::string::npos)
        {
            dummy.CalibrateHomeOffset();
            Respond(_responseChannel, "calibration ok");
        } else if (s.find("RESET") != std::string::npos)
        {
            dummy.Resting();
            Respond(_responseChannel, "Started ok");
        } else if (s.find("DISABLE") != std::string::npos)
        {
            dummy.SetEnable(false);
            Respond(_responseChannel, "Disabled ok");
        }
    } else if (_cmd[0] == '#')
    {
        std::string s(_cmd);
        if (s.find("GETJPOS") != std::string::npos)
        {
            Respond(_responseChannel, "ok %.2f %.2f %.2f %.2f %.2f %.2f",
                    dummy.currentJoints.a[0], dummy.currentJoints.a[1],
                    dummy.currentJoints.a[2], dummy.currentJoints.a[3],
                    dummy.currentJoints.a[4], dummy.currentJoints.a[5]);
        } else if (s.find("GETLPOS") != std::string::npos)
        {
            dummy.UpdateJointPose6D();
            Respond(_responseChannel, "ok %.2f %.2f %.2f %.2f %.2f %.2f",
                    dummy.currentPose6D.X, dummy.currentPose6D.Y,
                    dummy.currentPose6D.Z, dummy.currentPose6D.A,
                    dummy.currentPose6D.B, dummy.currentPose6D.C);
        } else if (s.find("CMDMODE") != std::string::npos)
        {
            uint32_t mode;
            sscanf(_cmd, "#CMDMODE %lu", &mode);
            dummy.SetCommandMode(mode);
            Respond(_responseChannel, "Set command mode to [%lu]", mode);
        } else
            Respond(_responseChannel, "ok");
    } else if (_cmd[0] == '>' || _cmd[0] == '@' || _cmd[0] == '&')
    {
        uint32_t freeSize = dummy.commandHandler.Push(_cmd);
        Respond(_responseChannel, "%d", freeSize);
    }
/*---------------------------- ↑ Add Your CMDs Here ↑ -----------------------------*/
}


void OnUart5AsciiCmd(const char* _cmd, size_t _len, StreamSink &_responseChannel)
{
    /*---------------------------- ↓ Add Your CMDs Here ↓ -----------------------------*/

/*---------------------------- ↑ Add Your CMDs Here ↑ -----------------------------*/
}
