#ifndef INC_DRIVE_SIGNAL_H_
#define INC_DRIVE_SIGNAL_H_

#include "main.h"
#include <stdint.h>

HAL_StatusTypeDef DriveSignal_Init(void);
HAL_StatusTypeDef DriveSignal_Process(uint8_t motion_allowed);
void DriveSignal_CaptureCallback(TIM_HandleTypeDef *htim);

uint32_t DriveSignal_GetInputPwmUs(void);
uint16_t DriveSignal_GetDacValue(void);
uint8_t DriveSignal_IsSignalValid(void);
HAL_StatusTypeDef DriveSignal_GetLastStatus(void);

#endif /* INC_DRIVE_SIGNAL_H_ */
