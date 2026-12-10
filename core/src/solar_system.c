#include "solar_system.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#define INA219_ADDR_7BIT     0x40
#define OLED_WIDTH           128
#define OLED_PAGES           8

static I2C_HandleTypeDef  *g_hi2c       = NULL;
static ADC_HandleTypeDef  *g_hadc       = NULL;
static UART_HandleTypeDef *g_huart      = NULL;
static TIM_HandleTypeDef  *g_htim_servo = NULL;
static TIM_HandleTypeDef  *g_htim_mppt  = NULL;

static SolarState_t g_state;
static uint8_t g_oled_buf[OLED_WIDTH * OLED_PAGES];

static uint32_t g_last_track = 0;
static uint32_t g_last_mppt  = 0;
static uint32_t g_last_disp  = 0;

static float  g_prev_power_mw = 0.0f;
static int8_t g_mppt_dir      = 1;

/* ----------------- TIEN ICH UART ----------------- */
static void uart_print(const char *s)
{
    if (g_huart != NULL) {
        HAL_UART_Transmit(g_huart, (uint8_t *)s, (uint16_t)strlen(s), 100);
    }
}

/* ----------------- FONT 5x7 GOC ----------------- */
static void get_glyph_5x7(char c, uint8_t out[5])
{
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    static const uint8_t sp[5] = {0x00,0x00,0x00,0x00,0x00};
    memcpy(out, sp, 5);

    switch (c) {
        case '0': { const uint8_t g[5]={0x3E,0x51,0x49,0x45,0x3E}; memcpy(out,g,5); break; }
        case '1': { const uint8_t g[5]={0x00,0x42,0x7F,0x40,0x00}; memcpy(out,g,5); break; }
        case '2': { const uint8_t g[5]={0x42,0x61,0x51,0x49,0x46}; memcpy(out,g,5); break; }
        case '3': { const uint8_t g[5]={0x21,0x41,0x45,0x4B,0x31}; memcpy(out,g,5); break; }
        case '4': { const uint8_t g[5]={0x18,0x14,0x12,0x7F,0x10}; memcpy(out,g,5); break; }
        case '5': { const uint8_t g[5]={0x27,0x45,0x45,0x45,0x39}; memcpy(out,g,5); break; }
        case '6': { const uint8_t g[5]={0x3C,0x4A,0x49,0x49,0x30}; memcpy(out,g,5); break; }
        case '7': { const uint8_t g[5]={0x01,0x71,0x09,0x05,0x03}; memcpy(out,g,5); break; }
        case '8': { const uint8_t g[5]={0x36,0x49,0x49,0x49,0x36}; memcpy(out,g,5); break; }
        case '9': { const uint8_t g[5]={0x06,0x49,0x49,0x29,0x1E}; memcpy(out,g,5); break; }
        case 'A': { const uint8_t g[5]={0x7E,0x11,0x11,0x11,0x7E}; memcpy(out,g,5); break; }
        case 'B': { const uint8_t g[5]={0x7F,0x49,0x49,0x49,0x36}; memcpy(out,g,5); break; }
        case 'C': { const uint8_t g[5]={0x3E,0x41,0x41,0x41,0x22}; memcpy(out,g,5); break; }
        case 'D': { const uint8_t g[5]={0x7F,0x41,0x41,0x22,0x1C}; memcpy(out,g,5); break; }
        case 'E': { const uint8_t g[5]={0x7F,0x49,0x49,0x49,0x41}; memcpy(out,g,5); break; }
        case 'F': { const uint8_t g[5]={0x7F,0x09,0x09,0x09,0x01}; memcpy(out,g,5); break; }
        case 'G': { const uint8_t g[5]={0x3E,0x41,0x49,0x49,0x7A}; memcpy(out,g,5); break; }
        case 'H': { const uint8_t g[5]={0x7F,0x08,0x08,0x08,0x7F}; memcpy(out,g,5); break; }
        case 'I': { const uint8_t g[5]={0x00,0x41,0x7F,0x41,0x00}; memcpy(out,g,5); break; }
        case 'J': { const uint8_t g[5]={0x20,0x40,0x41,0x3F,0x01}; memcpy(out,g,5); break; }
        case 'K': { const uint8_t g[5]={0x7F,0x08,0x14,0x22,0x41}; memcpy(out,g,5); break; }
        case 'L': { const uint8_t g[5]={0x7F,0x40,0x40,0x40,0x40}; memcpy(out,g,5); break; }
        case 'M': { const uint8_t g[5]={0x7F,0x02,0x0C,0x02,0x7F}; memcpy(out,g,5); break; }
        case 'N': { const uint8_t g[5]={0x7F,0x04,0x08,0x10,0x7F}; memcpy(out,g,5); break; }
        case 'O': { const uint8_t g[5]={0x3E,0x41,0x41,0x41,0x3E}; memcpy(out,g,5); break; }
        case 'P': { const uint8_t g[5]={0x7F,0x09,0x09,0x09,0x06}; memcpy(out,g,5); break; }
        case 'Q': { const uint8_t g[5]={0x3E,0x41,0x51,0x21,0x5E}; memcpy(out,g,5); break; }
        case 'R': { const uint8_t g[5]={0x7F,0x09,0x19,0x29,0x46}; memcpy(out,g,5); break; }
        case 'S': { const uint8_t g[5]={0x46,0x49,0x49,0x49,0x31}; memcpy(out,g,5); break; }
        case 'T': { const uint8_t g[5]={0x01,0x01,0x7F,0x01,0x01}; memcpy(out,g,5); break; }
        case 'U': { const uint8_t g[5]={0x3F,0x40,0x40,0x40,0x3F}; memcpy(out,g,5); break; }
        case 'V': { const uint8_t g[5]={0x1F,0x20,0x40,0x20,0x1F}; memcpy(out,g,5); break; }
        case 'W': { const uint8_t g[5]={0x3F,0x40,0x38,0x40,0x3F}; memcpy(out,g,5); break; }
        case 'X': { const uint8_t g[5]={0x63,0x14,0x08,0x14,0x63}; memcpy(out,g,5); break; }
        case 'Y': { const uint8_t g[5]={0x07,0x08,0x70,0x08,0x07}; memcpy(out,g,5); break; }
        case 'Z': { const uint8_t g[5]={0x61,0x51,0x49,0x45,0x43}; memcpy(out,g,5); break; }
        case ':': { const uint8_t g[5]={0x00,0x36,0x36,0x00,0x00}; memcpy(out,g,5); break; }
        case '.': { const uint8_t g[5]={0x00,0x60,0x60,0x00,0x00}; memcpy(out,g,5); break; }
        case '-': { const uint8_t g[5]={0x08,0x08,0x08,0x08,0x08}; memcpy(out,g,5); break; }
        case '+': { const uint8_t g[5]={0x08,0x08,0x3E,0x08,0x08}; memcpy(out,g,5); break; }
        case '%': { const uint8_t g[5]={0x23,0x13,0x08,0x64,0x62}; memcpy(out,g,5); break; }
        case '/': { const uint8_t g[5]={0x20,0x10,0x08,0x04,0x02}; memcpy(out,g,5); break; }
        case '!': { const uint8_t g[5]={0x00,0x00,0x5F,0x00,0x00}; memcpy(out,g,5); break; }
        default: break;
    }
}

/* ----------------- DRIVER OLED SSD1306 ----------------- */
static void oled_cmd(uint8_t cmd)
{
    if (g_state.oled_addr == 0) return;
    HAL_I2C_Mem_Write(g_hi2c, (uint16_t)(g_state.oled_addr << 1),
                      0x00, I2C_MEMADD_SIZE_8BIT, &cmd, 1, 50);
}

static void oled_init(void)
{
    g_state.oled_addr = 0;
    if (HAL_I2C_IsDeviceReady(g_hi2c, (uint16_t)(0x3C << 1), 3, 50) == HAL_OK) {
        g_state.oled_addr = 0x3C;
    } else if (HAL_I2C_IsDeviceReady(g_hi2c, (uint16_t)(0x3D << 1), 3, 50) == HAL_OK) {
        g_state.oled_addr = 0x3D;
    } else {
        return;
    }

    static const uint8_t init_seq[] = {
        0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
        0x8D, 0x14, 0x20, 0x02, 0xA1, 0xC8, 0xDA, 0x12,
        0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6,
        0x2E, 0xAF
    };
    for (uint16_t i = 0; i < sizeof(init_seq); i++) {
        oled_cmd(init_seq[i]);
    }
    memset(g_oled_buf, 0, sizeof(g_oled_buf));
}

static void oled_clear(void)
{
    memset(g_oled_buf, 0, sizeof(g_oled_buf));
}

static void oled_draw_line(uint8_t page, uint8_t col_char, const char *str)
{
    if (page >= OLED_PAGES) return;
    uint16_t x = (uint16_t)col_char * 6;
    while (*str && (x + 5) < OLED_WIDTH) {
        uint8_t glyph[5];
        get_glyph_5x7(*str++, glyph);
        for (uint8_t i = 0; i < 5; i++) {
            g_oled_buf[page * OLED_WIDTH + x + i] = glyph[i];
        }
        g_oled_buf[page * OLED_WIDTH + x + 5] = 0x00;
        x += 6;
    }
}

static void oled_flush(void)
{
    if (g_state.oled_addr == 0) return;
    for (uint8_t p = 0; p < OLED_PAGES; p++) {
        oled_cmd((uint8_t)(0xB0 | p));
        oled_cmd(0x00);
        oled_cmd(0x10);
        HAL_I2C_Mem_Write(g_hi2c, (uint16_t)(g_state.oled_addr << 1),
                          0x40, I2C_MEMADD_SIZE_8BIT,
                          &g_oled_buf[p * OLED_WIDTH], OLED_WIDTH, 50);
    }
}

/* ----------------- DRIVER INA219 ----------------- */
static void ina219_init(void)
{
    g_state.ina_ok = (HAL_I2C_IsDeviceReady(g_hi2c, (uint16_t)(INA219_ADDR_7BIT << 1), 3, 50) == HAL_OK);
    if (!g_state.ina_ok) return;

    uint8_t cfg[2] = {0x09, 0x9F};
    HAL_I2C_Mem_Write(g_hi2c, (uint16_t)(INA219_ADDR_7BIT << 1),
                      0x00, I2C_MEMADD_SIZE_8BIT, cfg, 2, 50);
}

static void ina219_read(void)
{
    if (!g_state.ina_ok) {
        g_state.bus_v = 0.0f;
        g_state.current_ma = 0.0f;
        g_state.power_mw = 0.0f;
        return;
    }

    uint8_t raw[2];
    if (HAL_I2C_Mem_Read(g_hi2c, (uint16_t)(INA219_ADDR_7BIT << 1),
                         0x02, I2C_MEMADD_SIZE_8BIT, raw, 2, 50) == HAL_OK) {
        uint16_t bus_reg = (uint16_t)((raw[0] << 8) | raw[1]);
        g_state.bus_v = (float)(bus_reg >> 3) * 0.004f;
    }

    if (HAL_I2C_Mem_Read(g_hi2c, (uint16_t)(INA219_ADDR_7BIT << 1),
                         0x01, I2C_MEMADD_SIZE_8BIT, raw, 2, 50) == HAL_OK) {
        int16_t shunt_reg = (int16_t)((raw[0] << 8) | raw[1]);
        float shunt_mv = (float)shunt_reg * 0.01f;
        g_state.current_ma = shunt_mv / INA219_SHUNT_OHM;
        if (g_state.current_ma < 0.0f) g_state.current_ma = 0.0f;
    }

    g_state.power_mw = g_state.bus_v * g_state.current_ma;
    if (g_state.power_mw > g_state.pmax_mw) {
        g_state.pmax_mw = g_state.power_mw;
    }
}

/* ----------------- DOC 4 KENH ADC QUANG TRO ----------------- */
static uint16_t adc_read_channel(uint32_t channel)
{
    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel = channel;
    sConfig.Rank = ADC_REGULAR_RANK_1;
    sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
    HAL_ADC_ConfigChannel(g_hadc, &sConfig);

    uint32_t sum = 0;
    const uint8_t samples = 8;
    for (uint8_t i = 0; i < samples; i++) {
        HAL_ADC_Start(g_hadc);
        if (HAL_ADC_PollForConversion(g_hadc, 10) == HAL_OK) {
            sum += HAL_ADC_GetValue(g_hadc);
        }
        HAL_ADC_Stop(g_hadc);
    }
    return (uint16_t)(sum / samples);
}

/* ----------------- DIEU KHIEN SERVO & MPPT PWM ----------------- */
static uint16_t deg_to_pulse_us(int16_t deg)
{
    if (deg < 0) deg = 0;
    if (deg > 180) deg = 180;
    return (uint16_t)(500 + ((int32_t)deg * 2000) / 180);
}

static void servo_apply(void)
{
    if (g_htim_servo == NULL) return;
#if (PAN_ON_PA7 == 1)
    /* PA6 (CH1) = Nang len (Tilt), PA7 (CH2) = Quay ngang (Pan) */
    __HAL_TIM_SET_COMPARE(g_htim_servo, TIM_CHANNEL_1, deg_to_pulse_us(g_state.tilt_deg));
    __HAL_TIM_SET_COMPARE(g_htim_servo, TIM_CHANNEL_2, deg_to_pulse_us(g_state.pan_deg));
#else
    /* PA6 (CH1) = Quay ngang (Pan), PA7 (CH2) = Nang len (Tilt) */
    __HAL_TIM_SET_COMPARE(g_htim_servo, TIM_CHANNEL_1, deg_to_pulse_us(g_state.pan_deg));
    __HAL_TIM_SET_COMPARE(g_htim_servo, TIM_CHANNEL_2, deg_to_pulse_us(g_state.tilt_deg));
#endif
}

static void mppt_apply_duty(float duty_pct)
{
    if (duty_pct < MPPT_DUTY_MIN_PCT) duty_pct = MPPT_DUTY_MIN_PCT;
    if (duty_pct > MPPT_DUTY_MAX_PCT) duty_pct = MPPT_DUTY_MAX_PCT;
    g_state.mppt_duty = duty_pct;

    if (g_htim_mppt == NULL) return;
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(g_htim_mppt);
    uint32_t ccr = (uint32_t)((duty_pct * (float)(arr + 1U)) / 100.0f);
    __HAL_TIM_SET_COMPARE(g_htim_mppt, TIM_CHANNEL_3, ccr);
}

/* ----------------- THUAT TOAN TRACKING HINH VUONG 4 GOC ----------------- */
static void task_tracking(void)
{
    g_state.ldr_tp = adc_read_channel(LDR_CH_TREN_PHAI); /* PA0 - Tren Phai */
    g_state.ldr_tt = adc_read_channel(LDR_CH_TREN_TRAI); /* PA1 - Tren Trai */
    g_state.ldr_dp = adc_read_channel(LDR_CH_DUOI_PHAI); /* PA2 - Duoi Phai */
    g_state.ldr_dt = adc_read_channel(LDR_CH_DUOI_TRAI); /* PA3 - Duoi Trai */

    int32_t avg_top   = ((int32_t)g_state.ldr_tt + (int32_t)g_state.ldr_tp) / 2;
    int32_t avg_bot   = ((int32_t)g_state.ldr_dt + (int32_t)g_state.ldr_dp) / 2;
    int32_t avg_left  = ((int32_t)g_state.ldr_tt + (int32_t)g_state.ldr_dt) / 2;
    int32_t avg_right = ((int32_t)g_state.ldr_tp + (int32_t)g_state.ldr_dp) / 2;

    int32_t diff_h = avg_left - avg_right;
    int32_t diff_v = avg_top  - avg_bot;

#if (LDR_BRIGHT_IS_HIGH == 0)
    diff_h = -diff_h;
    diff_v = -diff_v;
#endif

    if (diff_h > LDR_DEADBAND) {
        g_state.pan_deg += (PAN_DIR * SERVO_STEP_DEG);
    } else if (diff_h < -LDR_DEADBAND) {
        g_state.pan_deg -= (PAN_DIR * SERVO_STEP_DEG);
    }

    if (diff_v > LDR_DEADBAND) {
        g_state.tilt_deg += (TILT_DIR * SERVO_STEP_DEG);
    } else if (diff_v < -LDR_DEADBAND) {
        g_state.tilt_deg -= (TILT_DIR * SERVO_STEP_DEG);
    }

    if (g_state.pan_deg < PAN_MIN_DEG)   g_state.pan_deg = PAN_MIN_DEG;
    if (g_state.pan_deg > PAN_MAX_DEG)   g_state.pan_deg = PAN_MAX_DEG;
    if (g_state.tilt_deg < TILT_MIN_DEG) g_state.tilt_deg = TILT_MIN_DEG;
    if (g_state.tilt_deg > TILT_MAX_DEG) g_state.tilt_deg = TILT_MAX_DEG;

    servo_apply();
}

/* ----------------- THUAT TOAN MPPT PERTURB & OBSERVE ----------------- */
static void task_mppt(void)
{
    ina219_read();

    if (!g_state.ina_ok || g_state.bus_v < MPPT_MIN_VOLT) {
        mppt_apply_duty(MPPT_DUTY_INIT_PCT);
        g_prev_power_mw = g_state.power_mw;
        return;
    }

    float dp = g_state.power_mw - g_prev_power_mw;
    if (dp < -0.5f) {
        g_mppt_dir = (int8_t)(-g_mppt_dir);
    }

    float next_duty = g_state.mppt_duty + ((float)g_mppt_dir * MPPT_STEP_PCT);
    if (next_duty <= MPPT_DUTY_MIN_PCT) {
        next_duty = MPPT_DUTY_MIN_PCT;
        g_mppt_dir = 1;
    } else if (next_duty >= MPPT_DUTY_MAX_PCT) {
        next_duty = MPPT_DUTY_MAX_PCT;
        g_mppt_dir = -1;
    }

    mppt_apply_duty(next_duty);
    g_prev_power_mw = g_state.power_mw;
}

/* ----------------- HIEN THI OLED + LOG UART ----------------- */
static void task_display_and_log(void)
{
    int32_t v_c  = (int32_t)(g_state.bus_v * 100.0f);
    int32_t i_d  = (int32_t)(g_state.current_ma * 10.0f);
    int32_t p_d  = (int32_t)(g_state.power_mw * 10.0f);
    int32_t pm_d = (int32_t)(g_state.pmax_mw * 10.0f);
    int32_t d_i  = (int32_t)(g_state.mppt_duty + 0.5f);

    char line[32];
    oled_clear();
    oled_draw_line(0, 0, "SOLAR TRACKER + MPPT");

    snprintf(line, sizeof(line), "INA:%s  OLED:0X%02X",
             g_state.ina_ok ? "OK" : "NO", g_state.oled_addr);
    oled_draw_line(1, 0, line);

    snprintf(line, sizeof(line), "V:%ld.%02ldV I:%ld.%ldMA",
             (long)(v_c / 100), (long)labs(v_c % 100),
             (long)(i_d / 10),  (long)labs(i_d % 10));
    oled_draw_line(2, 0, line);

    snprintf(line, sizeof(line), "P:%ld.%ldMW D:%ld%%",
             (long)(p_d / 10), (long)labs(p_d % 10), (long)d_i);
    oled_draw_line(3, 0, line);

    snprintf(line, sizeof(line), "PAN:%03d  TILT:%03d",
             g_state.pan_deg, g_state.tilt_deg);
    oled_draw_line(4, 0, line);

    /* Hien thi dung bo cuc 4 goc: Trai o ben trai, Phai o ben phai */
    snprintf(line, sizeof(line), "TT:%04u TP:%04u", g_state.ldr_tt, g_state.ldr_tp);
        oled_draw_line(5, 0, line);

        snprintf(line, sizeof(line), "DT:%04u DP:%04u", g_state.ldr_dt, g_state.ldr_dp);
        oled_draw_line(6, 0, line);

    snprintf(line, sizeof(line), "PMAX:%ld.%ldMW",
             (long)(pm_d / 10), (long)labs(pm_d % 10));
    oled_draw_line(7, 0, line);

    oled_flush();

    char logbuf[150];
    snprintf(logbuf, sizeof(logbuf),
                 "V=%ld.%02ldV I=%ld.%ldmA P=%ld.%ldmW D=%ld%% | PAN=%d TILT=%d | TT=%u TP=%u DT=%u DP=%u\r\n",
                 (long)(v_c / 100), (long)labs(v_c % 100),
                 (long)(i_d / 10),  (long)labs(i_d % 10),
                 (long)(p_d / 10),  (long)labs(p_d % 10),
                 (long)d_i,
                 g_state.pan_deg, g_state.tilt_deg,
                 g_state.ldr_tt, g_state.ldr_tp, g_state.ldr_dt, g_state.ldr_dp);
    uart_print(logbuf);
}

/* ----------------- HAM CHINH GOI TU MAIN.C ----------------- */
void Solar_Init(I2C_HandleTypeDef *hi2c,
                ADC_HandleTypeDef *hadc,
                UART_HandleTypeDef *huart,
                TIM_HandleTypeDef *htim_servo,
                TIM_HandleTypeDef *htim_mppt)
{
    g_hi2c       = hi2c;
    g_hadc       = hadc;
    g_huart      = huart;
    g_htim_servo = htim_servo;
    g_htim_mppt  = htim_mppt;

    memset(&g_state, 0, sizeof(g_state));
    g_state.pan_deg   = PAN_INIT_DEG;
    g_state.tilt_deg  = TILT_INIT_DEG;
    g_state.mppt_duty = MPPT_DUTY_INIT_PCT;

    HAL_Delay(150);
    HAL_ADCEx_Calibration_Start(g_hadc);

    oled_init();
    ina219_init();

    HAL_TIM_PWM_Start(g_htim_servo, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(g_htim_servo, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(g_htim_mppt,  TIM_CHANNEL_3);

    servo_apply();
    mppt_apply_duty(MPPT_DUTY_INIT_PCT);
}

void Solar_Loop(void)
{
    uint32_t now = HAL_GetTick();

    if ((now - g_last_track) >= TRACK_INTERVAL_MS) {
        g_last_track = now;
        task_tracking();
    }

    if ((now - g_last_mppt) >= MPPT_INTERVAL_MS) {
        g_last_mppt = now;
        task_mppt();
    }

    if ((now - g_last_disp) >= DISPLAY_INTERVAL_MS) {
        g_last_disp = now;
        task_display_and_log();
    }
}
