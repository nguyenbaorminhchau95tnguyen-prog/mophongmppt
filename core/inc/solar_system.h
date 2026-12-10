#ifndef INC_SOLAR_SYSTEM_H_
#define INC_SOLAR_SYSTEM_H_

#include "stm32f1xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/* ================= CAU HINH DE CHINH NHANH ================= */
/* So do: 3.3V -> LDR -> Chan ADC -> 10k -> GND => cang sang ADC cang TANG */
#define LDR_BRIGHT_IS_HIGH   1
/* Map dung 4 chan quang tro hinh vuong */
#define LDR_CH_TREN_PHAI     ADC_CHANNEL_0   /* PA0 - Tren ben phai */
#define LDR_CH_TREN_TRAI     ADC_CHANNEL_1   /* PA1 - Tren ben trai */
#define LDR_CH_DUOI_PHAI     ADC_CHANNEL_2   /* PA2 - Duoi ben phai */
#define LDR_CH_DUOI_TRAI     ADC_CHANNEL_3   /* PA3 - Duoi ben trai */

/* 1: PA7 = Quay ngang (Pan), PA6 = Nang len (Tilt) theo so do giay
   0: PA6 = Quay ngang (Pan), PA7 = Nang len (Tilt)                 */
#define PAN_ON_PA7           1

/* Chieu quay Servo: doi giua (1) va (-1) neu truc do quay NE anh sang */
#define PAN_DIR              (1)
#define TILT_DIR             (1)

/* Gioi han goc an toan cho khung co khi (do) */
#define PAN_MIN_DEG          15
#define PAN_MAX_DEG          165
#define PAN_INIT_DEG         45

#define TILT_MIN_DEG         25
#define TILT_MAX_DEG         145
#define TILT_INIT_DEG        45

/* Vung chet tranh servo rung lac (don vi ADC 0..4095) */
#define LDR_DEADBAND         150
#define SERVO_STEP_DEG       2

/* Thong so MPPT (Perturb & Observe) */
#define MPPT_DUTY_MIN_PCT    5.0f
#define MPPT_DUTY_MAX_PCT    90.0f
#define MPPT_DUTY_INIT_PCT   35.0f
#define MPPT_STEP_PCT        1.5f
#define MPPT_MIN_VOLT        0.5f

/* Dien tro Shunt tren module INA219 (mac dinh 0.1 Ohm - ghi R100) */
#define INA219_SHUNT_OHM     0.1f

/* Chu ky chay tung tac vu (ms) */
#define TRACK_INTERVAL_MS    60
#define MPPT_INTERVAL_MS     120
#define DISPLAY_INTERVAL_MS  300
/* =========================================================== */

typedef struct {
    uint16_t ldr_tp;      /* PA0 - Tren ben phai */
    uint16_t ldr_tt;      /* PA1 - Tren ben trai */
    uint16_t ldr_dp;      /* PA2 - Duoi ben phai */
    uint16_t ldr_dt;      /* PA3 - Duoi ben trai */

    /* Cac bien pan_deg, tilt_deg, bus_v... phia duoi giu nguyen */

    int16_t  pan_deg;     /* Goc quay ngang */
    int16_t  tilt_deg;    /* Goc nang len */

    float    bus_v;       /* Dien ap pin (V) */
    float    current_ma;  /* Dong dien (mA) */
    float    power_mw;    /* Cong suat (mW) */
    float    pmax_mw;     /* Cong suat cuc dai ghi nhan */
    float    mppt_duty;   /* Duty cycle PWM tren PB8 (%) */

    uint8_t  oled_addr;   /* 0x3C hoac 0x3D (0 = khong tim thay) */
    bool     ina_ok;
} SolarState_t;

void Solar_Init(I2C_HandleTypeDef *hi2c,
                ADC_HandleTypeDef *hadc,
                UART_HandleTypeDef *huart,
                TIM_HandleTypeDef *htim_servo,
                TIM_HandleTypeDef *htim_mppt);

void Solar_Loop(void);

#endif /* INC_SOLAR_SYSTEM_H_ */
