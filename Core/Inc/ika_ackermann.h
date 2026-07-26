#ifndef INC_IKA_ACKERMANN_H_
#define INC_IKA_ACKERMANN_H_

#include "main.h"
#include <stdint.h>

void ika_init(void);
void ika_loop(void);
void ika_capture_callback(TIM_HandleTypeDef *htim);

void ika_confirm_center(void);
void ika_fault_clear(void);

uint8_t ika_fault(void);
uint8_t ika_is_ready(void);
uint8_t ika_is_steering_signal_valid(void);
uint8_t ika_motion_allowed(void);
uint16_t ika_steering_pwm_us(void);
float ika_stroke_L(void);
float ika_stroke_R(void);
float ika_curvature(void);

#endif /* INC_IKA_ACKERMANN_H_ */
