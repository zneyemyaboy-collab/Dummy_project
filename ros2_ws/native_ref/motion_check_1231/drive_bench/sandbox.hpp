// Stub peripheral interface for a CPU-only test, linked on a desktop or in
// a vectorless ARM unit ELF. No HAL, no port, no real CAN driver.
#pragma once
#include <cstdint>
#include <cstring>
#include "configurations.h"
struct CAN_TxHeaderTypeDef {
    uint32_t StdId;
};
struct EncoderCalibrator { bool isTriggered=false; };
extern Motor motor;
extern EncoderCalibrator encoderCalibrator;
extern uint8_t RxData[8];
extern CAN_TxHeaderTypeDef txHeader;
void CAN_Send(CAN_TxHeaderTypeDef*,uint8_t*);
void HAL_NVIC_SystemReset();
void OnCanCmd(uint8_t,uint8_t*,uint32_t);
