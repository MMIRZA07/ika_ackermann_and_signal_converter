#include "drive_signal.h"
#include "ika_config.h"
#include "i2c.h"
#include "tim.h"

#define MCP4728_MULTI_WRITE_BASE  0x40U
#define MCP4728_CHANNEL_COUNT     4U

static volatile uint32_t input_pwm_us = DRIVE_PWM_OUTPUT_MIN_US;
static volatile uint32_t last_valid_capture_ms = 0U;
static volatile uint8_t signal_valid = 0U;

static uint16_t last_dac_value = 0U;
static HAL_StatusTypeDef last_status = HAL_OK;
static uint32_t next_update_ms = 0U;
static uint8_t last_motion_allowed = 0U;

static uint16_t pwm_to_dac(uint32_t pwm_us)
{
    if (pwm_us <= DRIVE_PWM_OUTPUT_MIN_US)
    {
        return 0U;
    }

    if (pwm_us >= DRIVE_PWM_OUTPUT_MAX_US)
    {
        return DRIVE_DAC_OUTPUT_MAX;
    }

    const uint32_t pwm_range =
        DRIVE_PWM_OUTPUT_MAX_US - DRIVE_PWM_OUTPUT_MIN_US;

    const uint32_t scaled =
        ((pwm_us - DRIVE_PWM_OUTPUT_MIN_US) * DRIVE_DAC_OUTPUT_MAX)
        + (pwm_range / 2U);

    return (uint16_t)(scaled / pwm_range);
}

static HAL_StatusTypeDef write_all_dac_channels(uint16_t dac_value)
{
    if (dac_value > 4095U)
    {
        dac_value = 4095U;
    }

    /* Calisan signal-and-ackermann-converter projesindeki
     * MCP4728 Multi-Write paketi aynen korunmustur. */
    uint8_t data[MCP4728_CHANNEL_COUNT * 3U] = {0U};

    for (uint8_t channel = 0U;
         channel < MCP4728_CHANNEL_COUNT;
         ++channel)
    {
        const uint8_t index = (uint8_t)(channel * 3U);

        data[index] = (uint8_t)(
            MCP4728_MULTI_WRITE_BASE | (uint8_t)(channel << 1U)
        );
        data[index + 1U] = (uint8_t)((dac_value >> 8U) & 0x0FU);
        data[index + 2U] = (uint8_t)(dac_value & 0xFFU);
    }

    return HAL_I2C_Master_Transmit(
        &hi2c1,
        DRIVE_MCP4728_ADDRESS,
        data,
        (uint16_t)sizeof(data),
        10U
    );
}

HAL_StatusTypeDef DriveSignal_Init(void)
{
    input_pwm_us = DRIVE_PWM_OUTPUT_MIN_US;
    last_valid_capture_ms = HAL_GetTick();
    signal_valid = 0U;
    last_dac_value = 0U;
    next_update_ms = HAL_GetTick();
    last_motion_allowed = 0U;

    last_status = write_all_dac_channels(0U);
    if (last_status != HAL_OK)
    {
        return last_status;
    }

    /* TIM4 PWM Input Mode:
     * CH1 periyodu olcer ve sayaci resetler,
     * CH2 high pulse genisligini mikro-saniye olarak yakalar. */
    if (HAL_TIM_IC_Start(&htim4, TIM_CHANNEL_1) != HAL_OK)
    {
        last_status = HAL_ERROR;
        return last_status;
    }

    last_status = HAL_TIM_IC_Start_IT(&htim4, TIM_CHANNEL_2);
    return last_status;
}

HAL_StatusTypeDef DriveSignal_Process(uint8_t motion_allowed)
{
    const uint32_t now_ms = HAL_GetTick();
    const uint8_t permission_changed =
        (motion_allowed != last_motion_allowed) ? 1U : 0U;

    if ((permission_changed == 0U) &&
        ((int32_t)(now_ms - next_update_ms) < 0))
    {
        return last_status;
    }

    next_update_ms = now_ms + DRIVE_UPDATE_PERIOD_MS;
    last_motion_allowed = motion_allowed;

    uint32_t pwm_us = DRIVE_PWM_OUTPUT_MIN_US;

    if ((motion_allowed != 0U) &&
        (signal_valid != 0U) &&
        ((now_ms - last_valid_capture_ms) <= DRIVE_SIGNAL_TIMEOUT_MS))
    {
        pwm_us = input_pwm_us;
    }
    else if ((now_ms - last_valid_capture_ms) > DRIVE_SIGNAL_TIMEOUT_MS)
    {
        signal_valid = 0U;
    }

    const uint16_t dac_value = pwm_to_dac(pwm_us);
    last_status = write_all_dac_channels(dac_value);

    if (last_status == HAL_OK)
    {
        last_dac_value = dac_value;
    }

    return last_status;
}

void DriveSignal_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if ((htim == NULL) ||
        (htim->Instance != TIM4) ||
        (htim->Channel != HAL_TIM_ACTIVE_CHANNEL_2))
    {
        return;
    }

    const uint32_t pulse_width_us =
        HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);

    if ((pulse_width_us >= DRIVE_PWM_VALID_MIN_US) &&
        (pulse_width_us <= DRIVE_PWM_VALID_MAX_US))
    {
        input_pwm_us = pulse_width_us;
        last_valid_capture_ms = HAL_GetTick();
        signal_valid = 1U;
    }
}

uint32_t DriveSignal_GetInputPwmUs(void)
{
    return input_pwm_us;
}

uint16_t DriveSignal_GetDacValue(void)
{
    return last_dac_value;
}

uint8_t DriveSignal_IsSignalValid(void)
{
    if (signal_valid == 0U)
    {
        return 0U;
    }

    return ((HAL_GetTick() - last_valid_capture_ms)
            <= DRIVE_SIGNAL_TIMEOUT_MS) ? 1U : 0U;
}

HAL_StatusTypeDef DriveSignal_GetLastStatus(void)
{
    return last_status;
}
