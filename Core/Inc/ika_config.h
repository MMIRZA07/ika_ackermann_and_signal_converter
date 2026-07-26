#ifndef INC_IKA_CONFIG_H_
#define INC_IKA_CONFIG_H_

/* ============================================================
 * Birlesik IKA projesi kullanici ayarlari
 * ============================================================ */

/* Direksiyon geometrisi */
#define IKA_TRACK_HALF_M          0.348f
#define IKA_WHEELBASE_M           1.17f
#define IKA_MAX_CURVATURE         0.25f
#define IKA_CURVATURE_DEADBAND    0.016f

/* Pixhawk direksiyon PWM kalibrasyonu */
#define IKA_STEER_PWM_CENTER_US   1498.0f
#define IKA_STEER_PWM_DIV_US      1592.0f

/* Lineer aktuator kalibrasyonu */
#define IKA_CENTER_LENGTH_M       0.3083376f
#define IKA_STROKE_LIMIT_MM       28.0f
#define IKA_PULSES_PER_MM_LEFT    20.0f
#define IKA_PULSES_PER_MM_RIGHT   20.0f
#define IKA_DIRECTION_SIGN_LEFT   (+1)
#define IKA_DIRECTION_SIGN_RIGHT  (+1)

/* Aktuator kontrol ayarlari */
#define IKA_POSITION_DEADBAND_MM  0.5f
#define IKA_APPROACH_DISTANCE_MM  3.0f
#define IKA_APPROACH_DUTY         0.40f
#define IKA_FULL_DUTY             1.00f
#define IKA_ACTUATOR_PWM_ARR      8399U
#define IKA_DIVERGENCE_LIMIT_MM   6.0f
#define IKA_DIVERGENCE_TIME_MS    400U
#define IKA_STALL_TIMEOUT_MS      600U
#define IKA_CONTROL_PERIOD_MS     5U
#define IKA_RC_TIMEOUT_MS         150U

/* Calisan signal-converter projesinden aynen alinan gaz/DAC araligi. */
#define DRIVE_PWM_OUTPUT_MIN_US   1100U
#define DRIVE_PWM_OUTPUT_MAX_US   1896U
#define DRIVE_PWM_VALID_MIN_US    800U
#define DRIVE_PWM_VALID_MAX_US    2200U
#define DRIVE_SIGNAL_TIMEOUT_MS   100U
#define DRIVE_UPDATE_PERIOD_MS    10U
#define DRIVE_DAC_OUTPUT_MAX      3276U

/* MCP4728 varsayilan I2C adresi: 0x60 */
#define DRIVE_MCP4728_ADDRESS     (0x60U << 1U)

/* 1: Direksiyon hazir/fault yokken gaz cikisi aktif.
 * 0: Gaz sistemi Ackermann merkez onayindan bagimsiz calisir.
 * Arac uzerinde ilk test icin 1 tavsiye edilir. */
#define DRIVE_REQUIRE_STEERING_READY  1U

#endif /* INC_IKA_CONFIG_H_ */
