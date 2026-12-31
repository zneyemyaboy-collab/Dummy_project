#include "common_inc.h"
#ifdef DUMMY_DIRECTED_IDLE_CAN
#include "instances/idle_can_poll.h"
#include <cstring>
#endif


// Used for response CAN message.
static CAN_TxHeaderTypeDef txHeader =
    {
        .StdId = 0,
        .ExtId = 0,
        .IDE = CAN_ID_STD,
        .RTR = CAN_RTR_DATA,
        .DLC = 8,
        .TransmitGlobalTime = DISABLE
    };

extern DummyRobot dummy;

void OnCanMessage(CAN_context* canCtx, CAN_RxHeaderTypeDef* rxHeader, uint8_t* data)
{
    // Common CAN message callback, uses ID 32~0x7FF.
    if (canCtx->handle->Instance == CAN1)
    {
        uint8_t id = rxHeader->StdId >> 7; // 4Bits ID & 7Bits Msg
        uint8_t cmd = rxHeader->StdId & 0x7F; // 4Bits ID & 7Bits Msg
#ifdef DUMMY_DIRECTED_IDLE_CAN
        // Only the six motor nodes can refresh joint telemetry. Never index
        // motorJ with the gripper ID or treat remote/truncated frames as data.
        if (rxHeader->IDE != CAN_ID_STD || rxHeader->RTR != CAN_RTR_DATA ||
            rxHeader->StdId > 0x7ff || id < 1 || id > idle_can::kJoints ||
            rxHeader->DLC > 8 || (cmd == 0x23 && rxHeader->DLC < 5) ||
            (cmd == 0x25 && rxHeader->DLC < 4)) {
            ++idle_can::diag.invalidRx;
            return;
        }
#endif

        /*----------------------- ↓ Add Your CAN1 Packet Protocol Here ↓ ------------------------*/
        switch (cmd)
        {
            case 0x23:
#ifdef DUMMY_DIRECTED_IDLE_CAN
            {
                uint32_t bits;
                std::memcpy(&bits, data, sizeof(bits));
                if ((bits & 0x7f800000u) == 0x7f800000u) {
                    ++idle_can::diag.invalidRx;
                    return;
                }
                float position;
                std::memcpy(&position, data, sizeof(position));
                dummy.motorJ[id]->UpdateAngleCallback(position, data[4]);
                idle_can::diag.axis[id - 1].onReply();
            }
#else
                dummy.motorJ[id]->UpdateAngleCallback(*(float*) (data), data[4]);
#endif
                break;
            case 0x25:
                 memcpy(&dummy.motorJ[id]->temperature, data, sizeof(uint32_t));//(uint32_t) (data);
                break;
            default:
                break;
        }

        dummy.UpdateJointAnglesCallback();

    } else if (canCtx->handle->Instance == CAN2)
    {
        /*----------------------- ↓ Add Your CAN2 Packet Protocol Here ↓ ------------------------*/
    }
    /*----------------------- ↑ Add Your Packet Protocol Here ↑ ------------------------*/
}
