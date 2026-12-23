#ifndef __WH102_LORA_H__
#define __WH102_LORA_H__

#include "stm32f1xx_hal.h"
#include "wh102_lora_port.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WH102_LORA_OK                HAL_OK
#define WH102_LORA_ERROR             HAL_ERROR
#define WH102_LORA_BUSY              HAL_BUSY
#define WH102_LORA_TIMEOUT           HAL_TIMEOUT

#define WH102_LORA_MAX_APP_PAYLOAD   512U
#define WH102_LORA_FIXED_HEAD_SIZE   3U
#define WH102_LORA_PACKET_38_SIZE    38U

typedef enum
{
    WH102_MODE_NORMAL       = 0,   /* M1=0, M0=0 */
    WH102_MODE_WAKE_UP      = 1,   /* M1=0, M0=1 */
    WH102_MODE_POWER_SAVE   = 2,   /* M1=1, M0=0 */
    WH102_MODE_SLEEP        = 3    /* M1=1, M0=1 */
} WH102_LoRaMode_t;

typedef enum
{
    WH102_PARITY_8N1 = 0,
    WH102_PARITY_8O1 = 1,
    WH102_PARITY_8E1 = 2,
    WH102_PARITY_8N1_ALIAS = 3
} WH102_LoRaParity_t;

typedef enum
{
    WH102_UART_BAUD_1200   = 0,
    WH102_UART_BAUD_2400   = 1,
    WH102_UART_BAUD_4800   = 2,
    WH102_UART_BAUD_9600   = 3,
    WH102_UART_BAUD_19200  = 4,
    WH102_UART_BAUD_38400  = 5,
    WH102_UART_BAUD_57600  = 6,
    WH102_UART_BAUD_115200 = 7
} WH102_LoRaUartBaud_t;

typedef enum
{
    WH102_AIR_RATE_0K3  = 0,
    WH102_AIR_RATE_1K2  = 1,
    WH102_AIR_RATE_2K4  = 2,
    WH102_AIR_RATE_4K8  = 3,
    WH102_AIR_RATE_9K6  = 4,
    WH102_AIR_RATE_19K2 = 5
} WH102_LoRaAirRate_t;

typedef enum
{
    WH102_POWER_MAX = 0,   /* 20dBm 级别模块通常 0 为最大功率 */
    WH102_POWER_MID_HIGH = 1,
    WH102_POWER_MID_LOW  = 2,
    WH102_POWER_LOW      = 3
} WH102_LoRaTxPower_t;

typedef struct
{
    uint16_t address;
    uint8_t  channel;
    WH102_LoRaParity_t   parity;
    WH102_LoRaUartBaud_t uart_baud;
    WH102_LoRaAirRate_t  air_rate;
    uint8_t  fixed_mode;       /* 0=透明传输, 1=定点传输 */
    uint8_t  io_push_pull;     /* 1=推挽输出 */
    uint8_t  wakeup_time;      /* 0~7 */
    uint8_t  fec_enable;       /* 0/1 */
    WH102_LoRaTxPower_t tx_power;
} WH102_LoRaConfig_t;

/* 基础初始化：默认切普通模式，并等待 AUX 就绪 */
HAL_StatusTypeDef WH102_LoRa_Begin(void);

/* 模式控制 */
HAL_StatusTypeDef WH102_LoRa_SetMode(WH102_LoRaMode_t mode);
HAL_StatusTypeDef WH102_LoRa_WaitAuxHigh(uint32_t timeout_ms);

/* 配置相关 */
void WH102_LoRa_LoadDefaultConfig(WH102_LoRaConfig_t *cfg);
HAL_StatusTypeDef WH102_LoRa_ReadConfig(WH102_LoRaConfig_t *cfg);
HAL_StatusTypeDef WH102_LoRa_WriteConfig(const WH102_LoRaConfig_t *cfg, uint8_t save_to_flash);
HAL_StatusTypeDef WH102_LoRa_SetAddressChannel(uint16_t address, uint8_t channel, uint8_t save_to_flash);
HAL_StatusTypeDef WH102_LoRa_SetTransparentMode(uint8_t save_to_flash);
HAL_StatusTypeDef WH102_LoRa_SetFixedMode(uint8_t save_to_flash);
HAL_StatusTypeDef WH102_LoRa_GetVersion(uint8_t version_bytes[4]);
HAL_StatusTypeDef WH102_LoRa_ResetModule(void);

/* 收发接口 */
HAL_StatusTypeDef WH102_LoRa_SendBytes(const uint8_t *data, uint16_t len, uint32_t timeout_ms);
uint16_t WH102_LoRa_ReceiveBytes(uint8_t *buf,
                                 uint16_t buf_size,
                                 uint32_t first_byte_timeout_ms,
                                 uint32_t inter_byte_timeout_ms);

/* 38字节十六进制包专用接口 */
HAL_StatusTypeDef WH102_LoRa_Send38Bytes(const uint8_t payload[WH102_LORA_PACKET_38_SIZE],
                                         uint32_t timeout_ms);
HAL_StatusTypeDef WH102_LoRa_Receive38Bytes(uint8_t payload[WH102_LORA_PACKET_38_SIZE],
                                            uint32_t timeout_ms);

/* 定点发送：只有模块处于 fixed_mode=1 时才使用这个接口 */
HAL_StatusTypeDef WH102_LoRa_SendFixed(uint16_t dest_addr,
                                       uint8_t dest_channel,
                                       const uint8_t *data,
                                       uint16_t len,
                                       uint32_t timeout_ms);

/* 工具函数 */
uint32_t WH102_LoRa_BaudCodeToValue(WH102_LoRaUartBaud_t baud_code);

#ifdef __cplusplus
}
#endif

#endif /* __WH102_LORA_H__ */
