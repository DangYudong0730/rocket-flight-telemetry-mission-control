#ifndef __ATK_MW1278D_H
#define __ATK_MW1278D_H

#include "main.h"
#include "atk_mw1278d_uart.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ATK_MW1278D_AT_TIMEOUT 500U

/* 你当前接线：AUX=PA12，MD0/AD0=PA11 */
#define ATK_MW1278D_AUX_GPIO_PORT           GPIOA
#define ATK_MW1278D_AUX_GPIO_PIN            GPIO_PIN_12
#define ATK_MW1278D_AUX_GPIO_CLK_ENABLE()   do{ __HAL_RCC_GPIOA_CLK_ENABLE(); }while(0)

#define ATK_MW1278D_MD0_GPIO_PORT           GPIOA
#define ATK_MW1278D_MD0_GPIO_PIN            GPIO_PIN_11
#define ATK_MW1278D_MD0_GPIO_CLK_ENABLE()   do{ __HAL_RCC_GPIOA_CLK_ENABLE(); }while(0)

#define ATK_MW1278D_AUX()                   HAL_GPIO_ReadPin(ATK_MW1278D_AUX_GPIO_PORT, ATK_MW1278D_AUX_GPIO_PIN)
#define ATK_MW1278D_MD0(x)                  do{ \
                                                HAL_GPIO_WritePin(ATK_MW1278D_MD0_GPIO_PORT, \
                                                                  ATK_MW1278D_MD0_GPIO_PIN, \
                                                                  (x) ? GPIO_PIN_SET : GPIO_PIN_RESET); \
                                            }while(0)

typedef enum
{
    ATK_MW1278D_DISABLE = 0x00,
    ATK_MW1278D_ENABLE,
} atk_mw1278d_enable_t;

typedef enum
{
    ATK_MW1278D_TPOWER_11DBM = 0,
    ATK_MW1278D_TPOWER_14DBM = 1,
    ATK_MW1278D_TPOWER_17DBM = 2,
    ATK_MW1278D_TPOWER_20DBM = 3,
} atk_mw1278d_tpower_t;

typedef enum
{
    ATK_MW1278D_WORKMODE_NORMAL   = 0,
    ATK_MW1278D_WORKMODE_WAKEUP   = 1,
    ATK_MW1278D_WORKMODE_LOWPOWER = 2,
    ATK_MW1278D_WORKMODE_SIGNAL   = 3,
} atk_mw1278d_workmode_t;

typedef enum
{
    ATK_MW1278D_TMODE_TT = 0,
    ATK_MW1278D_TMODE_DT = 1,
} atk_mw1278d_tmode_t;

typedef enum
{
    ATK_MW1278D_WLRATE_0K3  = 0,
    ATK_MW1278D_WLRATE_1K2  = 1,
    ATK_MW1278D_WLRATE_2K4  = 2,
    ATK_MW1278D_WLRATE_4K8  = 3,
    ATK_MW1278D_WLRATE_9K6  = 4,
    ATK_MW1278D_WLRATE_19K2 = 5,
} atk_mw1278d_wlrate_t;

typedef enum
{
    ATK_MW1278D_WLTIME_1S = 0,
    ATK_MW1278D_WLTIME_2S = 1,
} atk_mw1278d_wltime_t;

typedef enum
{
    ATK_MW1278D_UARTRATE_1200BPS   = 0,
    ATK_MW1278D_UARTRATE_2400BPS   = 1,
    ATK_MW1278D_UARTRATE_4800BPS   = 2,
    ATK_MW1278D_UARTRATE_9600BPS   = 3,
    ATK_MW1278D_UARTRATE_19200BPS  = 4,
    ATK_MW1278D_UARTRATE_38400BPS  = 5,
    ATK_MW1278D_UARTRATE_57600BPS  = 6,
    ATK_MW1278D_UARTRATE_115200BPS = 7,
} atk_mw1278d_uartrate_t;

typedef enum
{
    ATK_MW1278D_UARTPARI_NONE = 0,
    ATK_MW1278D_UARTPARI_EVEN = 1,
    ATK_MW1278D_UARTPARI_ODD  = 2,
} atk_mw1278d_uartpari_t;

typedef struct
{
    uint16_t addr;
    uint8_t channel;
    atk_mw1278d_wlrate_t wlrate;
    atk_mw1278d_tpower_t tpower;
    atk_mw1278d_workmode_t workmode;
    atk_mw1278d_tmode_t tmode;
    atk_mw1278d_uartrate_t uart_baud;
    atk_mw1278d_uartpari_t uart_parity;
    atk_mw1278d_enable_t save_to_flash;
    atk_mw1278d_enable_t echo_enable;
} atk_mw1278d_boot_cfg_t;

#define ATK_MW1278D_EOK      0
#define ATK_MW1278D_ERROR    1
#define ATK_MW1278D_ETIMEOUT 2
#define ATK_MW1278D_EINVAL   3
#define ATK_MW1278D_EBUSY    4
#define ATK_MW1278D_ENOBIND  5

void atk_mw1278d_bind_lora_uart(UART_HandleTypeDef *huart);
void atk_mw1278d_bind_debug_uart(UART_HandleTypeDef *huart);
void atk_mw1278d_boot_cfg_default(atk_mw1278d_boot_cfg_t *cfg);

uint8_t atk_mw1278d_init(uint32_t baudrate);
void atk_mw1278d_enter_config(void);
void atk_mw1278d_exit_config(void);
uint8_t atk_mw1278d_free(void);
uint8_t atk_mw1278d_send_at_cmd(char *cmd, char *ack, uint32_t timeout);
uint8_t atk_mw1278d_at_test(void);
uint8_t atk_mw1278d_echo_config(atk_mw1278d_enable_t enable);
uint8_t atk_mw1278d_sw_reset(void);
uint8_t atk_mw1278d_flash_config(atk_mw1278d_enable_t enable);
uint8_t atk_mw1278d_default(void);
uint8_t atk_mw1278d_addr_config(uint16_t addr);
uint8_t atk_mw1278d_tpower_config(atk_mw1278d_tpower_t tpower);
uint8_t atk_mw1278d_workmode_config(atk_mw1278d_workmode_t workmode);
uint8_t atk_mw1278d_tmode_config(atk_mw1278d_tmode_t tmode);
uint8_t atk_mw1278d_wlrate_channel_config(atk_mw1278d_wlrate_t wlrate, uint8_t channel);
uint8_t atk_mw1278d_wltime_config(atk_mw1278d_wltime_t wltime);
uint8_t atk_mw1278d_uart_config(atk_mw1278d_uartrate_t baudrate, atk_mw1278d_uartpari_t parity);

/* 新增：上电自动接管并配置模块 */
uint8_t atk_mw1278d_boot_auto_config(const atk_mw1278d_boot_cfg_t *cfg);

/* 新增：轮询与转发辅助函数 */
void atk_mw1278d_poll(void);
uint8_t atk_mw1278d_forward_to_uart(UART_HandleTypeDef *huart);
void atk_mw1278d_rx_cplt_callback(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif
