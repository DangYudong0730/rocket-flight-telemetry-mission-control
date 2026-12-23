/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Rocket avionics main program for STM32F103C8T6.
  *
  * Hardware used:
  *   LoRa : USART1 PA9/PA10, AUX PA12, MD0/AD0 PA11
  *   GPS  : USART2 PA2/PA3
  *   TTL  : USART3 PB10/PB11
  *   OLED : I2C1 remap PB8/PB9
  *   GY91 : SPI1 PA5/PA6/PA7, IMU CS PA4, BARO CS PB0
  *   Servo: PB6 TIM4_CH1, PB7 TIM4_CH2
  *   Lamp : PB4/PB5
  *   Launch switch: PB12/PB13, connected = launch mode
  *   NC button B7: PC14/PC15, pressed/open = toggle PB7 servo
  *   NC button B6: PA0/PA1, pressed/open = toggle PB6 servo
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"
#include "i2c.h"
#include "atk_mw1278d.h"
#include "gps_uart2.h"
#include "gy91_spi.h"
#include "oled.h"

#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <stdint.h>

/* Private variables ---------------------------------------------------------*/
SPI_HandleTypeDef hspi1;
TIM_HandleTypeDef htim4;
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART3_UART_Init(void);
void Error_Handler(void);

/* ===================== Parameters you may change ===================== */
#define LORA_ADDR                 0x1920U
#define LORA_FREQ_MHZ             434U
#define LORA_CHANNEL              ((uint8_t)(LORA_FREQ_MHZ - 410U))

#define GPS_UART2_BAUDRATE        38400U
#define TTL_UART3_BAUDRATE        115200U
#define LORA_UART1_BAUDRATE       115200U

#define TELEMETRY_PACKET_LEN      38U

/*产生数据包＆发送数据包频率参数*/
/* 每 20ms 生成 1 个新信息包：1000 / 20 = 50 包/秒 */
#define TELEMETRY_PERIOD_MS       50U
/* 每个信息包重复发送 2 次 */
#define TELEMETRY_REPEAT_COUNT    1U
/* 同一个包两次发送之间间隔 5ms */
#define TELEMETRY_REPEAT_GAP_MS   5U



/*卫星抛出高度修改*/
#define B7_PAYLOAD_RELEASE_ALT_M  40.0f

/*火箭最高高度至少达到过多少米，B6 自动开伞判断才开始工作*/
#define B6_DESCENT_ARM_ALT_M      10.0f

/*从最高点下降多少米才允许开伞*/
#define DESCENT_TOTAL_DROP_M      1.0f

/*每次采样至少下降多少米*/
#define DESCENT_STEP_DROP_M       0.01f

/*连续/累计下降次数*/
#define DESCENT_NEED_COUNT        1U


#define SENSOR_PERIOD_MS          50U
#define BUTTON_DEBOUNCE_MS        35U
#define OLED_LAUNCH_REFRESH_MS    300U

#define SERVO_MID_DEG             90.0f
#define SERVO_ACTIVE_DEG          180.0f

/* B7 舵机方向反过来：原来激活是 180°，现在激活是 0° */
#define SERVO_B7_ACTIVE_DEG       0.0f

/* B4/B5 指示灯：测试舵机时 0.5s 翻转一次 */
#define LED_BLINK_HALF_MS         500U

#define SERVO_MIN_US              500U
#define SERVO_MAX_US              2500U

#define PROTO_SOF0                0x55U
#define PROTO_SOF1                0xAAU
#define PROTO_VER                 0x01U
#define PROTO_TYPE_ROCKET         0x01U
#define PROTO_PAYLOAD_LEN         0x1FU
#define STATE_OFF                 0x01U
#define STATE_ON                  0x02U

/* ===================== Global runtime data ===================== */
static atk_mw1278d_boot_cfg_t g_lora_cfg;
static uint8_t g_lora_ok = 0;
static uint8_t g_gy91_init_ok = 0;
static uint8_t g_imu_ok = 0;
static uint8_t g_baro_ok = 0;

static GY91_IMU_t  g_imu;
static GY91_BARO_t g_baro;

static uint8_t g_launch_mode = 0;
static uint8_t g_b6_active = 0;
static uint8_t g_b7_active = 0;
/*闪烁代码*/
static uint8_t  g_led_blink_state = 0;
static uint32_t g_led_blink_tick = 0;

static uint8_t  g_seq = 0;
static uint8_t  g_tx_packet[TELEMETRY_PACKET_LEN];
static uint8_t  g_tx_repeat_left = 0;
static uint32_t g_tx_next_tick = 0;
static uint32_t g_last_packet_tick = 0;
static uint32_t g_last_sensor_tick = 0;
static uint8_t  g_baro_new_sample = 0;
static uint32_t g_oled_runtime_tick = 0;

static float g_peak_alt_m = -100000.0f;
static float g_last_alt_m = 0.0f;
static uint8_t g_alt_inited = 0;
static uint8_t g_descent_count = 0;

/* ===================== Debounce helper ===================== */
typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
    GPIO_PinState active_state;
    uint8_t raw_active;
    uint8_t stable_active;
    uint32_t last_change_tick;
} DebounceInput_t;

static DebounceInput_t g_launch_sw;
static DebounceInput_t g_btn_b7;
static DebounceInput_t g_btn_b6;

static uint8_t TimeReached(uint32_t now, uint32_t target)
{
    return ((int32_t)(now - target) >= 0) ? 1U : 0U;
}

static void Debounce_Init(DebounceInput_t *in, GPIO_TypeDef *port, uint16_t pin, GPIO_PinState active_state)
{
    uint8_t active;
    in->port = port;
    in->pin = pin;
    in->active_state = active_state;
    active = (HAL_GPIO_ReadPin(port, pin) == active_state) ? 1U : 0U;
    in->raw_active = active;
    in->stable_active = active;
    in->last_change_tick = HAL_GetTick();
}

static uint8_t Debounce_Update(DebounceInput_t *in)
{
    uint32_t now = HAL_GetTick();
    uint8_t raw = (HAL_GPIO_ReadPin(in->port, in->pin) == in->active_state) ? 1U : 0U;
    uint8_t rising_edge = 0U;

    if (raw != in->raw_active)
    {
        in->raw_active = raw;
        in->last_change_tick = now;
    }

    if ((raw != in->stable_active) && ((now - in->last_change_tick) >= BUTTON_DEBOUNCE_MS))
    {
        in->stable_active = raw;
        if (in->stable_active)
        {
            rising_edge = 1U;
        }
    }

    return rising_edge;
}

static uint8_t Debounce_IsActive(const DebounceInput_t *in)
{
    return in->stable_active;
}

/* ===================== Utility functions ===================== */
static int32_t FloatToInt32Scaled(float v, float scale)
{
    float x = v * scale;
    return (x >= 0.0f) ? (int32_t)(x + 0.5f) : (int32_t)(x - 0.5f);
}

static int16_t FloatToInt16ScaledClamp(float v, float scale)
{
    int32_t x = FloatToInt32Scaled(v, scale);
    if (x > 32767) x = 32767;
    if (x < -32768) x = -32768;
    return (int16_t)x;
}

static uint16_t HeadingCdegFromYaw(float yaw_deg)
{
    while (yaw_deg < 0.0f) yaw_deg += 360.0f;
    while (yaw_deg >= 360.0f) yaw_deg -= 360.0f;
    return (uint16_t)FloatToInt32Scaled(yaw_deg, 100.0f);
}

static void PutU16LE(uint8_t *buf, uint8_t index, uint16_t v)
{
    buf[index + 0U] = (uint8_t)(v & 0xFFU);
    buf[index + 1U] = (uint8_t)((v >> 8) & 0xFFU);
}

static void PutI16LE(uint8_t *buf, uint8_t index, int16_t v)
{
    PutU16LE(buf, index, (uint16_t)v);
}

static void PutU32LE(uint8_t *buf, uint8_t index, uint32_t v)
{
    buf[index + 0U] = (uint8_t)(v & 0xFFU);
    buf[index + 1U] = (uint8_t)((v >> 8) & 0xFFU);
    buf[index + 2U] = (uint8_t)((v >> 16) & 0xFFU);
    buf[index + 3U] = (uint8_t)((v >> 24) & 0xFFU);
}

static void PutI32LE(uint8_t *buf, uint8_t index, int32_t v)
{
    PutU32LE(buf, index, (uint32_t)v);
}

static uint16_t CRC16_CCITT_FALSE(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFU;

    for (uint16_t i = 0; i < len; i++)
    {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t bit = 0; bit < 8; bit++)
        {
            if (crc & 0x8000U)
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            else
                crc <<= 1;
        }
    }
    return crc;
}

static uint8_t IsDigitChar(char c)
{
    return (c >= '0' && c <= '9') ? 1U : 0U;
}

static uint32_t GPS_UTC_ToMs(const char *utc)
{
    uint32_t fallback = HAL_GetTick() % 86400000UL;
    uint32_t ms = 0;
    uint8_t hh, mm, ss;

    if (utc == NULL) return fallback;
    if (!IsDigitChar(utc[0]) || !IsDigitChar(utc[1]) ||
        !IsDigitChar(utc[2]) || !IsDigitChar(utc[3]) ||
        !IsDigitChar(utc[4]) || !IsDigitChar(utc[5]))
    {
        return fallback;
    }

    hh = (uint8_t)((utc[0] - '0') * 10 + (utc[1] - '0'));
    mm = (uint8_t)((utc[2] - '0') * 10 + (utc[3] - '0'));
    ss = (uint8_t)((utc[4] - '0') * 10 + (utc[5] - '0'));

    if (hh > 23U || mm > 59U || ss > 59U) return fallback;

    ms = ((uint32_t)hh * 3600UL + (uint32_t)mm * 60UL + (uint32_t)ss) * 1000UL;

    if (utc[6] == '.')
    {
        if (IsDigitChar(utc[7])) ms += (uint32_t)(utc[7] - '0') * 100UL;
        if (IsDigitChar(utc[8])) ms += (uint32_t)(utc[8] - '0') * 10UL;
        if (IsDigitChar(utc[9])) ms += (uint32_t)(utc[9] - '0');
    }
    return ms;
}

/* ===================== GPIO / LED / Servo ===================== */
static void App_ExtraGPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    __HAL_AFIO_REMAP_SWJ_NOJTAG();

    /* PB4/PB5 lamp: ON = PB4 high and PB5 low. */
    GPIO_InitStruct.Pin = GPIO_PIN_4 | GPIO_PIN_5;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4 | GPIO_PIN_5, GPIO_PIN_RESET);

    /* Output-low sides of three switch pairs. */
    GPIO_InitStruct.Pin = GPIO_PIN_13;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);

    GPIO_InitStruct.Pin = GPIO_PIN_15;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, GPIO_PIN_RESET);

    GPIO_InitStruct.Pin = GPIO_PIN_1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);

    /* Input sides. */
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    GPIO_InitStruct.Pin = GPIO_PIN_12;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_14;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_0;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    Debounce_Init(&g_launch_sw, GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
    Debounce_Init(&g_btn_b7,    GPIOC, GPIO_PIN_14, GPIO_PIN_SET);
    Debounce_Init(&g_btn_b6,    GPIOA, GPIO_PIN_0,  GPIO_PIN_SET);
}

static void Led_Set(uint8_t on)
{
    if (on)
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4 | GPIO_PIN_5, GPIO_PIN_RESET);
    }
}


/*灯状态任务*/
static void Led_StatusTask(void)
{
    uint32_t now = HAL_GetTick();

    /*
       发射状态：B4/B5 灯恒亮
       说明：LED 接在 PB4 和 PB5 之间时，
       PB4 = 高电平，PB5 = 低电平，灯亮。
    */
    if (g_launch_mode)
    {
        Led_Set(1U);
        g_led_blink_state = 1U;
        g_led_blink_tick = now;
        return;
    }

    /*
       非发射状态下，如果 B6 或 B7 舵机被手动打开，
       认为正在测试舵机，灯 0.5s 频闪。
    */
    if (g_b6_active || g_b7_active)
    {
        if ((now - g_led_blink_tick) >= LED_BLINK_HALF_MS)
        {
            g_led_blink_tick = now;
            g_led_blink_state = g_led_blink_state ? 0U : 1U;
            Led_Set(g_led_blink_state);
        }
    }
    else
    {
        g_led_blink_state = 0U;
        Led_Set(0U);
    }
}


static void Servo_SetAngle(uint32_t channel, float deg)
{
    uint32_t pulse;
    if (deg < 0.0f) deg = 0.0f;
    if (deg > 180.0f) deg = 180.0f;
    pulse = SERVO_MIN_US + (uint32_t)(((SERVO_MAX_US - SERVO_MIN_US) * deg) / 180.0f + 0.5f);
    __HAL_TIM_SET_COMPARE(&htim4, channel, pulse);
}

static void ServoB6_SetActive(uint8_t active)
{
    g_b6_active = active ? 1U : 0U;
    Servo_SetAngle(TIM_CHANNEL_1, g_b6_active ? SERVO_ACTIVE_DEG : SERVO_MID_DEG);
}

static void ServoB7_SetActive(uint8_t active)
{
    g_b7_active = active ? 1U : 0U;

    /*
       B7 舵机方向反过来：
       未激活：90°
       激活：0°
       原来是激活到 180°
    */
    Servo_SetAngle(TIM_CHANNEL_2, g_b7_active ? SERVO_B7_ACTIVE_DEG : SERVO_MID_DEG);
}

static void Debug_Print(const char *fmt, ...)
{
    char buf[160];
    va_list ap;
    int len;

    va_start(ap, fmt);
    len = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    if (len <= 0) return;
    if (len >= (int)sizeof(buf)) len = sizeof(buf) - 1;
    HAL_UART_Transmit(&huart3, (uint8_t *)buf, (uint16_t)len, 100);
}

static void OLED_ShowSelfCheck(void)
{
    char line[22];

    OLED_Fill(OLED_COLOR_BLACK);

    snprintf(line, sizeof(line), "LORA:%s", g_lora_ok ? "OK" : "FAIL");
    OLED_ShowString(0, 0, line);

    snprintf(line, sizeof(line), "CH:%luMHZ", (unsigned long)LORA_FREQ_MHZ);
    OLED_ShowString(0, 16, line);

    snprintf(line, sizeof(line), "ADDR:%04X", (unsigned int)LORA_ADDR);
    OLED_ShowString(0, 32, line);

    snprintf(line, sizeof(line), "GY:I%d B%d", g_imu_ok ? 1 : 0, g_baro_ok ? 1 : 0);
    OLED_ShowString(0, 48, line);

    OLED_Refresh();
}

static void FormatMeterLine(char *line, size_t len, const char *name, float value_m)
{
    int32_t cm = FloatToInt32Scaled(value_m, 100.0f);
    char sign = '+';

    if (cm < 0)
    {
        sign = '-';
        cm = -cm;
    }

    snprintf(line, len, "%s:%c%ld.%02ldm",
             name,
             sign,
             (long)(cm / 100),
             (long)(cm % 100));
}

static void OLED_LaunchStatusTask(void)
{
    uint32_t now = HAL_GetTick();
    char line[22];
    static uint8_t last_launch_mode = 0xFFU;
    uint8_t mode_changed = (last_launch_mode != g_launch_mode) ? 1U : 0U;

    if ((!mode_changed) && ((now - g_oled_runtime_tick) < OLED_LAUNCH_REFRESH_MS))
    {
        return;
    }

    g_oled_runtime_tick = now;

    if (!g_launch_mode)
    {
        if (mode_changed)
        {
            OLED_ShowSelfCheck();
        }

        last_launch_mode = g_launch_mode;
        return;
    }

    last_launch_mode = g_launch_mode;

    OLED_Fill(OLED_COLOR_BLACK);

    OLED_ShowString(0, 0, "MODE:LAUNCH");

    snprintf(line, sizeof(line), "B6:%s B7:%s",
             g_b6_active ? "ON" : "OFF",
             g_b7_active ? "ON" : "OFF");
    OLED_ShowString(0, 16, line);

    if (g_baro_ok)
    {
        FormatMeterLine(line, sizeof(line), "ALT", g_baro.relative_altitude_m);
        OLED_ShowString(0, 32, line);

        if (g_alt_inited)
        {
            FormatMeterLine(line, sizeof(line), "MAX", g_peak_alt_m);
            OLED_ShowString(0, 48, line);
        }
        else
        {
            OLED_ShowString(0, 48, "MAX:WAIT");
        }
    }
    else
    {
        OLED_ShowString(0, 32, "ALT:BARO FAIL");
        OLED_ShowString(0, 48, "MAX:--");
    }

    OLED_Refresh();
}

/* ===================== LoRa / Telemetry ===================== */
static void Lora_SendRaw(const uint8_t *data, uint16_t len)
{
    uint32_t start = HAL_GetTick();

    if (!g_lora_ok) return;

    while ((atk_mw1278d_free() != ATK_MW1278D_EOK) && ((HAL_GetTick() - start) < 50U))
    {
    }

    HAL_UART_Transmit(&huart1, (uint8_t *)data, len, 100);
}

static void Telemetry_BuildPacket(uint8_t *p)
{
    GPS_Data_t gps = GPS_UART2_GetData();
    uint32_t utc_ms;
    int32_t lon_e7 = 0;
    int32_t lat_e7 = 0;
    int32_t gps_alt_mm = 0;
    int16_t roll_cdeg;
    int16_t pitch_cdeg;
    int16_t yaw_cdeg;
    int32_t baro_alt_mm = 0;
    uint16_t head_cdeg;
    uint16_t crc;

    memset(p, 0, TELEMETRY_PACKET_LEN);

    utc_ms = gps.valid ? GPS_UTC_ToMs(gps.utc) : (HAL_GetTick() % 86400000UL);
    if (gps.valid)
    {
        lon_e7 = FloatToInt32Scaled(gps.longitude, 10000000.0f);
        lat_e7 = FloatToInt32Scaled(gps.latitude,  10000000.0f);
        gps_alt_mm = FloatToInt32Scaled(gps.altitude, 1000.0f);
    }

    roll_cdeg  = FloatToInt16ScaledClamp(g_imu.roll,  100.0f);
    pitch_cdeg = FloatToInt16ScaledClamp(g_imu.pitch, 100.0f);
    yaw_cdeg   = FloatToInt16ScaledClamp(g_imu.yaw,   100.0f);
    if (g_baro_ok) baro_alt_mm = FloatToInt32Scaled(g_baro.relative_altitude_m, 1000.0f);
    head_cdeg = HeadingCdegFromYaw(g_imu.yaw);

    p[0] = PROTO_SOF0;
    p[1] = PROTO_SOF1;
    p[2] = PROTO_VER;
    p[3] = PROTO_TYPE_ROCKET;
    p[4] = PROTO_PAYLOAD_LEN;
    p[5] = g_seq++;

    PutU32LE(p,  6, utc_ms);
    PutI32LE(p, 10, lon_e7);
    PutI32LE(p, 14, lat_e7);
    PutI32LE(p, 18, gps_alt_mm);
    PutI16LE(p, 22, roll_cdeg);
    PutI16LE(p, 24, pitch_cdeg);
    PutI16LE(p, 26, yaw_cdeg);
    PutI32LE(p, 28, baro_alt_mm);
    PutU16LE(p, 32, head_cdeg);

    p[34] = g_b6_active ? STATE_ON : STATE_OFF;
    p[35] = g_b7_active ? STATE_ON : STATE_OFF;

    crc = CRC16_CCITT_FALSE(&p[2], 34U);
    PutU16LE(p, 36, crc);
}

static void Telemetry_StartTripleSend(void)
{
    Telemetry_BuildPacket(g_tx_packet);
    g_tx_repeat_left = TELEMETRY_REPEAT_COUNT;
    g_tx_next_tick = HAL_GetTick();
}

static void Telemetry_SendTask(void)
{
    uint32_t now = HAL_GetTick();

    if ((g_tx_repeat_left > 0U) && TimeReached(now, g_tx_next_tick))
    {
        Lora_SendRaw(g_tx_packet, TELEMETRY_PACKET_LEN);
        g_tx_repeat_left--;
        g_tx_next_tick = now + TELEMETRY_REPEAT_GAP_MS;
    }
}

static void Telemetry_PeriodTask(void)
{
    uint32_t now = HAL_GetTick();

    if (!g_launch_mode) return;

    if ((g_tx_repeat_left == 0U) && ((now - g_last_packet_tick) >= TELEMETRY_PERIOD_MS))
    {
        g_last_packet_tick = now;
        Telemetry_StartTripleSend();
    }
}

static void Telemetry_SendInitHeartbeat(void)
{
    Telemetry_BuildPacket(g_tx_packet);
    for (uint8_t i = 0; i < TELEMETRY_REPEAT_COUNT; i++)
    {
        Lora_SendRaw(g_tx_packet, TELEMETRY_PACKET_LEN);
        HAL_Delay(TELEMETRY_REPEAT_GAP_MS);
    }
}

/* ===================== Sensors / Flight logic ===================== */
static void Sensor_Task(void)
{
    uint32_t now = HAL_GetTick();

    GPS_UART2_Task();
    if (GPS_UART2_HasNewData()) GPS_UART2_ClearNewFlag();

    if ((now - g_last_sensor_tick) < SENSOR_PERIOD_MS) return;
    g_last_sensor_tick = now;

    if (GY91_UpdateIMU(&g_imu) == HAL_OK) g_imu_ok = 1U;

    g_baro_new_sample = 0U;

    g_baro_ok = GY91_IsBaroOnline();
    if (g_baro_ok)
    {
        if (GY91_ReadBaro(&g_baro) == HAL_OK)
        {
            g_baro_new_sample = 1U;
        }
        else
        {
            g_baro_ok = 0U;
        }
    }
}

static void Flight_AutoControlTask(void)
{
    float alt;

    if (!g_launch_mode) return;
    if (!g_baro_ok) return;
    if (!g_baro_new_sample) return;

    g_baro_new_sample = 0U;

    alt = g_baro.relative_altitude_m;

    if (!g_alt_inited)
    {
        g_alt_inited = 1U;
        g_last_alt_m = alt;
        g_peak_alt_m = alt;
    }

    if (alt > g_peak_alt_m) g_peak_alt_m = alt;

    if ((!g_b7_active) && (alt >= B7_PAYLOAD_RELEASE_ALT_M))
    {
        ServoB7_SetActive(1U);
        Debug_Print("B7 AUTO ALT=%.2f\r\n", alt);
    }

    if ((!g_b6_active) && (g_peak_alt_m >= B6_DESCENT_ARM_ALT_M))
    {
        if (((g_last_alt_m - alt) >= DESCENT_STEP_DROP_M) && ((g_peak_alt_m - alt) >= DESCENT_TOTAL_DROP_M))
        {
            if (g_descent_count < 255U) g_descent_count++;
        }
        else if (alt >= g_last_alt_m)
        {
            g_descent_count = 0U;
        }

        if (g_descent_count >= DESCENT_NEED_COUNT)
        {
            ServoB6_SetActive(1U);
            Debug_Print("B6 DESC ALT=%.2f PEAK=%.2f\r\n", alt, g_peak_alt_m);
        }
    }

    g_last_alt_m = alt;
}

static void Input_Task(void)
{
	static uint8_t last_launch_mode = 0U;
	uint8_t now_launch_mode;

	Debounce_Update(&g_launch_sw);
	now_launch_mode = Debounce_IsActive(&g_launch_sw);

	if ((now_launch_mode == 1U) && (last_launch_mode == 0U))
	{
	    g_alt_inited = 0U;
	    g_peak_alt_m = -100000.0f;
	    g_last_alt_m = 0.0f;
	    g_descent_count = 0U;

	    g_last_packet_tick = HAL_GetTick();
	    g_tx_repeat_left = 0U;

	    Debug_Print("LAUNCH MODE ENTER\r\n");
	}

	g_launch_mode = now_launch_mode;
	last_launch_mode = now_launch_mode;

    if (Debounce_Update(&g_btn_b7))
    {
        ServoB7_SetActive(g_b7_active ? 0U : 1U);
        Debug_Print("B7 MANUAL:%d\r\n", g_b7_active);
    }

    if (Debounce_Update(&g_btn_b6))
    {
        ServoB6_SetActive(g_b6_active ? 0U : 1U);
        Debug_Print("B6 MANUAL:%d\r\n", g_b6_active);
    }

    Led_StatusTask();
}

static void App_SelfCheckInit(void)
{
    HAL_StatusTypeDef gy_ret;
    uint8_t lora_ret;
    char line[22];

    OLED_Init();
    OLED_Fill(OLED_COLOR_BLACK);

    OLED_ShowString(0, 0, "LORA:CHK");

    snprintf(line, sizeof(line), "CH:%luMHZ", (unsigned long)LORA_FREQ_MHZ);
    OLED_ShowString(0, 16, line);

    snprintf(line, sizeof(line), "ADDR:%04X", (unsigned int)LORA_ADDR);
    OLED_ShowString(0, 32, line);

    OLED_ShowString(0, 48, "GY:CHK");
    OLED_Refresh();

    GPS_UART2_Init();

    gy_ret = GY91_Init(&hspi1);
    g_gy91_init_ok = (gy_ret == HAL_OK) ? 1U : 0U;
    g_imu_ok = g_gy91_init_ok;
    g_baro_ok = GY91_IsBaroOnline();

    atk_mw1278d_bind_lora_uart(&huart1);
    atk_mw1278d_bind_debug_uart(&huart3);
    atk_mw1278d_boot_cfg_default(&g_lora_cfg);

    g_lora_cfg.addr = LORA_ADDR;
    g_lora_cfg.channel = LORA_CHANNEL;
    g_lora_cfg.wlrate = ATK_MW1278D_WLRATE_19K2;
    g_lora_cfg.tpower = ATK_MW1278D_TPOWER_20DBM;
    g_lora_cfg.workmode = ATK_MW1278D_WORKMODE_NORMAL;
    g_lora_cfg.tmode = ATK_MW1278D_TMODE_TT;
    g_lora_cfg.uart_baud = ATK_MW1278D_UARTRATE_115200BPS;
    g_lora_cfg.uart_parity = ATK_MW1278D_UARTPARI_NONE;
    g_lora_cfg.save_to_flash = ATK_MW1278D_ENABLE;
    g_lora_cfg.echo_enable = ATK_MW1278D_DISABLE;

    lora_ret = atk_mw1278d_boot_auto_config(&g_lora_cfg);
    g_lora_ok = (lora_ret == ATK_MW1278D_EOK) ? 1U : 0U;

    OLED_ShowSelfCheck();
    Debug_Print("SELF LORA=%d IMU=%d BARO=%d CH=%d ADDR=%04X\r\n",
                g_lora_ok, g_imu_ok, g_baro_ok, LORA_CHANNEL, LORA_ADDR);

    Telemetry_SendInitHeartbeat();
    g_last_packet_tick = HAL_GetTick();
}

/* ===================== Main ===================== */
int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    App_ExtraGPIO_Init();

    MX_USART1_UART_Init();
    MX_USART2_UART_Init();
    MX_USART3_UART_Init();
    MX_SPI1_Init();
    MX_I2C1_Init();
    MX_TIM4_Init();

    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);

    ServoB6_SetActive(0U);
    ServoB7_SetActive(0U);
    Led_Set(0U);

    App_SelfCheckInit();

    while (1)
    {
        Sensor_Task();
        Input_Task();
        Flight_AutoControlTask();
        OLED_LaunchStatusTask();

        atk_mw1278d_poll();
        Telemetry_PeriodTask();
        Telemetry_SendTask();

    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    GPS_UART2_RxCpltCallback(huart);
    atk_mw1278d_rx_cplt_callback(huart);
}

/* ===================== Peripheral initialization ===================== */
static void MX_USART1_UART_Init(void)
{
    __HAL_RCC_USART1_CLK_ENABLE();
    huart1.Instance = USART1;
    huart1.Init.BaudRate = LORA_UART1_BAUDRATE;
    huart1.Init.WordLength = UART_WORDLENGTH_8B;
    huart1.Init.StopBits = UART_STOPBITS_1;
    huart1.Init.Parity = UART_PARITY_NONE;
    huart1.Init.Mode = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart1) != HAL_OK) Error_Handler();
}

static void MX_USART2_UART_Init(void)
{
    __HAL_RCC_USART2_CLK_ENABLE();
    huart2.Instance = USART2;
    huart2.Init.BaudRate = GPS_UART2_BAUDRATE;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart2) != HAL_OK) Error_Handler();
}

static void MX_USART3_UART_Init(void)
{
    __HAL_RCC_USART3_CLK_ENABLE();
    huart3.Instance = USART3;
    huart3.Init.BaudRate = TTL_UART3_BAUDRATE;
    huart3.Init.WordLength = UART_WORDLENGTH_8B;
    huart3.Init.StopBits = UART_STOPBITS_1;
    huart3.Init.Parity = UART_PARITY_NONE;
    huart3.Init.Mode = UART_MODE_TX_RX;
    huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart3.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart3) != HAL_OK) Error_Handler();
}

static void MX_SPI1_Init(void)
{
    __HAL_RCC_SPI1_CLK_ENABLE();
    hspi1.Instance = SPI1;
    hspi1.Init.Mode = SPI_MODE_MASTER;
    hspi1.Init.Direction = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi1.Init.NSS = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_128;
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial = 10;
    if (HAL_SPI_Init(&hspi1) != HAL_OK) Error_Handler();
}

static void MX_TIM4_Init(void)
{
    TIM_ClockConfigTypeDef sClockSourceConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    TIM_OC_InitTypeDef sConfigOC = {0};

    __HAL_RCC_TIM4_CLK_ENABLE();
    htim4.Instance = TIM4;
    htim4.Init.Prescaler = 72 - 1;
    htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim4.Init.Period = 20000 - 1;
    htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim4) != HAL_OK) Error_Handler();

    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK) Error_Handler();
    if (HAL_TIM_PWM_Init(&htim4) != HAL_OK) Error_Handler();

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK) Error_Handler();

    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 1500;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
    if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_2) != HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    __HAL_AFIO_REMAP_SWJ_NOJTAG();

    /* USART1: PA9 TX, PA10 RX */
    GPIO_InitStruct.Pin = GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* USART2: PA2 TX, PA3 RX */
    GPIO_InitStruct.Pin = GPIO_PIN_2;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* USART3: PB10 TX, PB11 RX */
    GPIO_InitStruct.Pin = GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_11;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* SPI1: PA5 SCK, PA6 MISO, PA7 MOSI */
    GPIO_InitStruct.Pin = GPIO_PIN_5 | GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_6;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* GY91 chip selects: PA4 IMU CS, PB0 BARO CS, both idle high. */
    GPIO_InitStruct.Pin = GPIO_PIN_4;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);

    GPIO_InitStruct.Pin = GPIO_PIN_0;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);

    /* TIM4 PWM: PB6 CH1, PB7 CH2. */
    GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                  RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) Error_Handler();
}

void Error_Handler(void)
{
    __disable_irq();
    while (1)
    {
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
}
#endif
