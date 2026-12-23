#ifndef __LORA01_H
#define __LORA01_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* ========== 你现在的接线 ========== */
#define LORA01_MD0_GPIO_Port      GPIOA
#define LORA01_MD0_Pin            GPIO_PIN_0

#define LORA01_AUX_GPIO_Port      GPIOA
#define LORA01_AUX_Pin            GPIO_PIN_1

/* ========== 频率相关 ========== */
#define LORA01_FREQ_BASE_MHZ      410U
#define LORA01_FREQ_MIN_MHZ       410U
#define LORA01_FREQ_MAX_MHZ       441U
#define LORA01_FREQ_DEFAULT_MHZ   433U

#define LORA01_FREQ_TO_CHANNEL(freq_mhz)   ((uint8_t)((freq_mhz) - LORA01_FREQ_BASE_MHZ))
#define LORA01_CHANNEL_TO_FREQ(ch)         ((uint16_t)(LORA01_FREQ_BASE_MHZ + (ch)))

/* 433MHz 默认信道 = 23 */
#define LORA01_DEFAULT_CHANNEL    LORA01_FREQ_TO_CHANNEL(LORA01_FREQ_DEFAULT_MHZ)

/* 接收缓存 */
#define LORA01_RX_BUF_SIZE        256U
#define LORA01_FRAME_GAP_MS       5U      /* 串口帧间隔判帧 */

/* 错误码 */
typedef enum
{
    LORA01_OK = 0,
    LORA01_ERROR,
    LORA01_TIMEOUT,
    LORA01_BUSY,
    LORA01_INVALID_PARAM
} LORA01_Status_t;

/* 发射功率 */
typedef enum
{
    LORA01_TPOWER_11DBM = 0,
    LORA01_TPOWER_14DBM = 1,
    LORA01_TPOWER_17DBM = 2,
    LORA01_TPOWER_20DBM = 3
} LORA01_TPower_t;

/* 工作模式 */
typedef enum
{
    LORA01_WORKMODE_NORMAL   = 0,
    LORA01_WORKMODE_WAKEUP   = 1,
    LORA01_WORKMODE_LOWPOWER = 2,
    LORA01_WORKMODE_SIGNAL   = 3
} LORA01_WorkMode_t;

/* 传输模式 */
typedef enum
{
    LORA01_TMODE_TRANSPARENT = 0,   /* 透明传输 */
    LORA01_TMODE_DIRECTED    = 1    /* 定向传输 */
} LORA01_TMode_t;

/* 空中速率 */
typedef enum
{
    LORA01_WLRATE_0K3  = 0,
    LORA01_WLRATE_1K2  = 1,
    LORA01_WLRATE_2K4  = 2,
    LORA01_WLRATE_4K8  = 3,
    LORA01_WLRATE_9K6  = 4,
    LORA01_WLRATE_19K2 = 5
} LORA01_WlRate_t;

/* 串口波特率配置值（AT+UART 用） */
typedef enum
{
    LORA01_UARTRATE_1200   = 0,
    LORA01_UARTRATE_2400   = 1,
    LORA01_UARTRATE_4800   = 2,
    LORA01_UARTRATE_9600   = 3,
    LORA01_UARTRATE_19200  = 4,
    LORA01_UARTRATE_38400  = 5,
    LORA01_UARTRATE_57600  = 6,
    LORA01_UARTRATE_115200 = 7
} LORA01_UartRate_t;

/* 串口校验位 */
typedef enum
{
    LORA01_UARTPARI_NONE = 0,
    LORA01_UARTPARI_EVEN = 1,
    LORA01_UARTPARI_ODD  = 2
} LORA01_UartParity_t;

/* 配置结构体 */
typedef struct
{
    uint16_t addr;                  /* 模块地址 */
    uint8_t channel;                /* 信道 0~31 */
    LORA01_WlRate_t air_rate;       /* 空中速率 */
    LORA01_TPower_t tx_power;       /* 发射功率 */
    LORA01_WorkMode_t work_mode;    /* 一般用 NORMAL */
    LORA01_TMode_t tx_mode;         /* 一般用 TRANSPARENT */
    LORA01_UartRate_t uart_rate;    /* 一般用 115200 */
    LORA01_UartParity_t uart_parity;
} LORA01_Config_t;

/* 初始化 */
void LORA01_GPIO_Init(void);
void LORA01_DefaultConfig(LORA01_Config_t *cfg);
LORA01_Status_t LORA01_Init(UART_HandleTypeDef *huart);

/* 模式控制 */
void LORA01_EnterConfigMode(void);
void LORA01_ExitConfigMode(void);
uint8_t LORA01_IsBusy(void);
LORA01_Status_t LORA01_WaitIdle(uint32_t timeout_ms);

/* AT配置 */
LORA01_Status_t LORA01_SendAT(const char *cmd, const char *ack, uint32_t timeout_ms);
LORA01_Status_t LORA01_ApplyConfig(const LORA01_Config_t *cfg);
LORA01_Status_t LORA01_SetAddress(uint16_t addr);
LORA01_Status_t LORA01_SetChannelAndAirRate(uint8_t channel, LORA01_WlRate_t air_rate);
LORA01_Status_t LORA01_SetFreqMHz(uint16_t freq_mhz, LORA01_WlRate_t air_rate);
LORA01_Status_t LORA01_SetPower(LORA01_TPower_t power);
LORA01_Status_t LORA01_SetWorkMode(LORA01_WorkMode_t mode);
LORA01_Status_t LORA01_SetTxMode(LORA01_TMode_t mode);
LORA01_Status_t LORA01_SetUart(LORA01_UartRate_t rate, LORA01_UartParity_t parity);
LORA01_Status_t LORA01_SaveConfig(void);

/* 透明传输收发 */
LORA01_Status_t LORA01_SendBytes(const uint8_t *data, uint16_t len, uint32_t timeout_ms);
LORA01_Status_t LORA01_SendString(const char *str, uint32_t timeout_ms);

/* 接收相关 */
void LORA01_Poll(void);
uint8_t LORA01_FrameAvailable(void);
uint16_t LORA01_ReadFrame(uint8_t *dst, uint16_t max_len);
void LORA01_ClearRx(void);

/* 中断回调对接 */
void LORA01_StartReceiveIT(void);
void LORA01_RxCpltCallback(UART_HandleTypeDef *huart);

#endif
