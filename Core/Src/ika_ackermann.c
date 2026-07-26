/* ============================================================
 * IKA Ackermann direksiyon kontrolu
 * STM32F407 / HAL / FPU
 *
 * Bu dosya ika_ackermann_and_signal_converter projesindeki Ackermann geometrisini,
 * iki lineer aktuator kapali cevrimini, encoder geri beslemesini,
 * stall ve sapma korumalarini korur.
 *
 * Surus/gaz PWM -> MCP4728 donusumu drive_signal.c dosyasindadir.
 * Boylece daha once arac uzerinde calistigi belirtilen DAC mantigi
 * Ackermann direksiyon kodundan bagimsiz ve degistirilmeden kullanilir.
 *
 * PIN HARITASI
 *  TIM3_CH1  PA6   <- Pixhawk direksiyon PWM
 *  TIM4_CH1  PB6   <- Pixhawk gaz PWM
 *  TIM2_CH1  PA15  <- Sol aktuator encoder H1
 *  TIM2_CH2  PB3   <- Sol aktuator encoder H2
 *  TIM8_CH1  PC6   <- Sag aktuator encoder H1
 *  TIM8_CH2  PC7   <- Sag aktuator encoder H2
 *  TIM1_CH1  PE9   -> Sol BTS7960 RPWM
 *  TIM1_CH2  PE11  -> Sol BTS7960 LPWM
 *  TIM1_CH3  PE13  -> Sag BTS7960 RPWM
 *  TIM1_CH4  PE14  -> Sag BTS7960 LPWM
 *  I2C1      PB8/PB9 -> MCP4728
 *  GPIO in   PC13  <- Direksiyon merkez onay butonu
 * ============================================================ */

#include "ika_ackermann.h"
#include "ika_config.h"
#include "tim.h"
#include <math.h>
#include <stdlib.h>

#define WHEELBASE_SQ  (IKA_WHEELBASE_M * IKA_WHEELBASE_M)

#define FAULT_NONE          0x00U
#define FAULT_STALL_L       0x01U
#define FAULT_STALL_R       0x02U
#define FAULT_DIVERGENCE    0x04U
#define FAULT_NOT_CENTERED  0x08U
#define FAULT_RC_LOST       0x10U

#define LUT_N 41

typedef struct
{
    TIM_HandleTypeDef *enc;
    volatile uint32_t *ccr_r;
    volatile uint32_t *ccr_l;
    int32_t zero;
    int32_t last_cnt;
    uint32_t stall_ms;
    int8_t dir_sign;
    float ppmm;
    float meas_mm;
    uint8_t fault;
} Actuator;

static Actuator act[2];
static uint8_t g_fault = FAULT_NOT_CENTERED;
static uint8_t g_ready = 0U;

static volatile uint16_t rc_steer = (uint16_t)IKA_STEER_PWM_CENTER_US;
static volatile uint32_t rc_steer_last_ms = 0U;
static volatile uint8_t rc_steer_valid = 0U;

static float lut_K[LUT_N];
static float lut_yL_mm[LUT_N];

static float clampf(float value, float low, float high)
{
    return (value < low) ? low : (value > high) ? high : value;
}

static float pwm_to_curvature(uint16_t pwm)
{
    float curvature =
        ((float)pwm - IKA_STEER_PWM_CENTER_US) / IKA_STEER_PWM_DIV_US;

    if (fabsf(curvature) < IKA_CURVATURE_DEADBAND)
    {
        return 0.0f;
    }

    return clampf(curvature,
                  -IKA_MAX_CURVATURE,
                  IKA_MAX_CURVATURE);
}

static void actuator_lengths_m(float curvature, float *left, float *right)
{
    const float abs_k = fabsf(curvature);
    const float base = 0.1058f - 0.02018f * abs_k;
    const float term = 0.386f * curvature;

    const float wl = 1.0f + IKA_TRACK_HALF_M * curvature;
    const float wr = 1.0f - IKA_TRACK_HALF_M * curvature;
    const float k2 = WHEELBASE_SQ * curvature * curvature;

    const float dl = sqrtf(k2 + wl * wl);
    const float dr = sqrtf(k2 + wr * wr);

    *left = sqrtf(0.112f - 0.16f * ((base - term) / dl));
    *right = sqrtf(0.112f - 0.16f * ((base + term) / dr));
}

static void actuator_strokes_mm(float curvature, float *left, float *right)
{
    float y_left;
    float y_right;

    actuator_lengths_m(curvature, &y_left, &y_right);

    *left = clampf((y_left - IKA_CENTER_LENGTH_M) * 1000.0f,
                   -IKA_STROKE_LIMIT_MM,
                   IKA_STROKE_LIMIT_MM);
    *right = clampf((y_right - IKA_CENTER_LENGTH_M) * 1000.0f,
                    -IKA_STROKE_LIMIT_MM,
                    IKA_STROKE_LIMIT_MM);
}

static void build_inverse_lut(void)
{
    for (int i = 0; i < LUT_N; ++i)
    {
        const float curvature =
            -IKA_MAX_CURVATURE
            + (2.0f * IKA_MAX_CURVATURE) * (float)i / (float)(LUT_N - 1);

        float y_left;
        float y_right;
        actuator_lengths_m(curvature, &y_left, &y_right);

        lut_K[i] = curvature;
        lut_yL_mm[i] = (y_left - IKA_CENTER_LENGTH_M) * 1000.0f;
    }
}

static float stroke_to_curvature(float left_stroke_mm)
{
    if (left_stroke_mm <= lut_yL_mm[0])
    {
        return lut_K[0];
    }

    if (left_stroke_mm >= lut_yL_mm[LUT_N - 1])
    {
        return lut_K[LUT_N - 1];
    }

    int low = 0;
    int high = LUT_N - 1;

    while ((high - low) > 1)
    {
        const int middle = (low + high) >> 1;
        if (lut_yL_mm[middle] <= left_stroke_mm)
        {
            low = middle;
        }
        else
        {
            high = middle;
        }
    }

    const float span = lut_yL_mm[high] - lut_yL_mm[low];
    const float ratio = (span > 1.0e-6f)
        ? (left_stroke_mm - lut_yL_mm[low]) / span
        : 0.0f;

    return lut_K[low] + ratio * (lut_K[high] - lut_K[low]);
}

static void actuator_motor_set(Actuator *actuator, float duty, int8_t direction)
{
    duty = clampf(duty, 0.0f, 1.0f);
    const uint32_t compare =
        (uint32_t)(duty * (float)IKA_ACTUATOR_PWM_ARR);
    const int8_t signed_direction = direction * actuator->dir_sign;

    if ((duty <= 0.0f) || (signed_direction == 0))
    {
        *actuator->ccr_r = 0U;
        *actuator->ccr_l = 0U;
    }
    else if (signed_direction > 0)
    {
        *actuator->ccr_l = 0U;
        *actuator->ccr_r = compare;
    }
    else
    {
        *actuator->ccr_r = 0U;
        *actuator->ccr_l = compare;
    }
}

static void actuator_update(Actuator *actuator,
                            float target_mm,
                            float speed_scale,
                            uint8_t stall_fault_bit)
{
    const int32_t count =
        (int32_t)__HAL_TIM_GET_COUNTER(actuator->enc);
    actuator->meas_mm =
        (float)(count - actuator->zero) / actuator->ppmm;

    if (actuator->fault != 0U)
    {
        actuator_motor_set(actuator, 0.0f, 0);
        return;
    }

    const float error = target_mm - actuator->meas_mm;
    const float abs_error = fabsf(error);
    float duty;
    const int8_t direction = (error > 0.0f) ? +1 : -1;

    if (abs_error < IKA_POSITION_DEADBAND_MM)
    {
        duty = 0.0f;
    }
    else if (abs_error < IKA_APPROACH_DISTANCE_MM)
    {
        duty = IKA_APPROACH_DUTY;
    }
    else
    {
        duty = IKA_FULL_DUTY;
    }

    if (duty > 0.0f)
    {
        duty *= clampf(speed_scale, 0.0f, 1.0f);
        if (duty < IKA_APPROACH_DUTY)
        {
            duty = IKA_APPROACH_DUTY;
        }
    }

    if (duty > 0.0f)
    {
        if (abs(count - actuator->last_cnt) < 2)
        {
            actuator->stall_ms += IKA_CONTROL_PERIOD_MS;
            if (actuator->stall_ms > IKA_STALL_TIMEOUT_MS)
            {
                actuator->fault = 1U;
                g_fault |= stall_fault_bit;
                actuator_motor_set(actuator, 0.0f, 0);
                return;
            }
        }
        else
        {
            actuator->stall_ms = 0U;
        }
    }
    else
    {
        actuator->stall_ms = 0U;
    }

    actuator->last_cnt = count;
    actuator_motor_set(actuator, duty, direction);
}

void ika_capture_callback(TIM_HandleTypeDef *htim)
{
    if ((htim == NULL) ||
        (htim->Instance != TIM3) ||
        (htim->Channel != HAL_TIM_ACTIVE_CHANNEL_2))
    {
        return;
    }

    const uint32_t pulse_width_us =
        HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);

    if ((pulse_width_us >= DRIVE_PWM_VALID_MIN_US) &&
        (pulse_width_us <= DRIVE_PWM_VALID_MAX_US))
    {
        rc_steer = (uint16_t)pulse_width_us;
        rc_steer_last_ms = HAL_GetTick();
        rc_steer_valid = 1U;
        g_fault &= (uint8_t)~FAULT_RC_LOST;
    }
}

void ika_init(void)
{
    act[0].enc = &htim2;
    act[0].ccr_r = &TIM1->CCR1;
    act[0].ccr_l = &TIM1->CCR2;
    act[0].dir_sign = IKA_DIRECTION_SIGN_LEFT;
    act[0].ppmm = IKA_PULSES_PER_MM_LEFT;

    act[1].enc = &htim8;
    act[1].ccr_r = &TIM1->CCR3;
    act[1].ccr_l = &TIM1->CCR4;
    act[1].dir_sign = IKA_DIRECTION_SIGN_RIGHT;
    act[1].ppmm = IKA_PULSES_PER_MM_RIGHT;

    if (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_TIM_Encoder_Start(&htim8, TIM_CHANNEL_ALL) != HAL_OK)
    {
        Error_Handler();
    }

    __HAL_TIM_SET_COUNTER(&htim8, 32768U);

    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_TIM_IC_Start(&htim3, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_IC_Start_IT(&htim3, TIM_CHANNEL_2) != HAL_OK)
    {
        Error_Handler();
    }

    for (int i = 0; i < 2; ++i)
    {
        actuator_motor_set(&act[i], 0.0f, 0);
        act[i].zero = (int32_t)__HAL_TIM_GET_COUNTER(act[i].enc);
        act[i].last_cnt = act[i].zero;
        act[i].stall_ms = 0U;
        act[i].fault = 0U;
        act[i].meas_mm = 0.0f;
    }

    build_inverse_lut();
    g_fault = FAULT_NOT_CENTERED;
    g_ready = 0U;
    rc_steer_valid = 0U;
    rc_steer_last_ms = HAL_GetTick();
}

void ika_confirm_center(void)
{
    for (int i = 0; i < 2; ++i)
    {
        act[i].zero = (int32_t)__HAL_TIM_GET_COUNTER(act[i].enc);
        act[i].last_cnt = act[i].zero;
        act[i].stall_ms = 0U;
        act[i].meas_mm = 0.0f;
    }

    g_ready = 1U;
    g_fault &= (uint8_t)~FAULT_NOT_CENTERED;
}

void ika_loop(void)
{
    static uint32_t next_control_ms = 0U;
    static uint32_t divergence_ms = 0U;

    const uint32_t now_ms = HAL_GetTick();
    if ((int32_t)(now_ms - next_control_ms) < 0)
    {
        return;
    }
    next_control_ms = now_ms + IKA_CONTROL_PERIOD_MS;

    if ((rc_steer_valid == 0U) ||
        ((now_ms - rc_steer_last_ms) > IKA_RC_TIMEOUT_MS))
    {
        rc_steer_valid = 0U;
        g_fault |= FAULT_RC_LOST;
    }

    if ((g_ready == 0U) || (g_fault != FAULT_NONE))
    {
        actuator_motor_set(&act[0], 0.0f, 0);
        actuator_motor_set(&act[1], 0.0f, 0);
        return;
    }

    const float curvature = pwm_to_curvature(rc_steer);
    float target_left;
    float target_right;
    actuator_strokes_mm(curvature, &target_left, &target_right);

    /* Once guncel encoder konumlarini oku. */
    const int32_t left_count =
        (int32_t)__HAL_TIM_GET_COUNTER(act[0].enc);
    const int32_t right_count =
        (int32_t)__HAL_TIM_GET_COUNTER(act[1].enc);
    act[0].meas_mm = (float)(left_count - act[0].zero) / act[0].ppmm;
    act[1].meas_mm = (float)(right_count - act[1].zero) / act[1].ppmm;

    const float error_left = fabsf(target_left - act[0].meas_mm);
    const float error_right = fabsf(target_right - act[1].meas_mm);
    const float max_error =
        (error_left > error_right) ? error_left : error_right;

    float scale_left = 1.0f;
    float scale_right = 1.0f;
    if (max_error > IKA_POSITION_DEADBAND_MM)
    {
        scale_left = error_left / max_error;
        scale_right = error_right / max_error;
    }

    actuator_update(&act[0], target_left, scale_left, FAULT_STALL_L);
    actuator_update(&act[1], target_right, scale_right, FAULT_STALL_R);

    const float expected_difference = fabsf(target_left - target_right);
    const float actual_difference =
        fabsf(act[0].meas_mm - act[1].meas_mm);

    if (fabsf(actual_difference - expected_difference)
        > IKA_DIVERGENCE_LIMIT_MM)
    {
        divergence_ms += IKA_CONTROL_PERIOD_MS;
        if (divergence_ms > IKA_DIVERGENCE_TIME_MS)
        {
            g_fault |= FAULT_DIVERGENCE;
            actuator_motor_set(&act[0], 0.0f, 0);
            actuator_motor_set(&act[1], 0.0f, 0);
        }
    }
    else
    {
        divergence_ms = 0U;
    }
}

uint8_t ika_fault(void)
{
    return g_fault;
}

uint8_t ika_is_ready(void)
{
    return g_ready;
}

uint8_t ika_is_steering_signal_valid(void)
{
    return rc_steer_valid;
}

uint8_t ika_motion_allowed(void)
{
    return ((g_ready != 0U) &&
            (g_fault == FAULT_NONE) &&
            (rc_steer_valid != 0U)) ? 1U : 0U;
}

uint16_t ika_steering_pwm_us(void)
{
    return rc_steer;
}

float ika_stroke_L(void)
{
    return act[0].meas_mm;
}

float ika_stroke_R(void)
{
    return act[1].meas_mm;
}

float ika_curvature(void)
{
    return stroke_to_curvature(act[0].meas_mm);
}

void ika_fault_clear(void)
{
    act[0].fault = 0U;
    act[1].fault = 0U;
    act[0].stall_ms = 0U;
    act[1].stall_ms = 0U;

    g_fault = (g_ready != 0U) ? FAULT_NONE : FAULT_NOT_CENTERED;

    if ((rc_steer_valid == 0U) ||
        ((HAL_GetTick() - rc_steer_last_ms) > IKA_RC_TIMEOUT_MS))
    {
        g_fault |= FAULT_RC_LOST;
    }
}
