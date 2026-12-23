#ifndef __ATK_MW1278D_UART_H
#define __ATK_MW1278D_UART_H

#include "main.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ATK_MW1278D_UART_RX_BUF_SIZE    256

void atk_mw1278d_uart_bind(UART_HandleTypeDef *huart);
void atk_mw1278d_uart_reconfig(uint32_t baudrate);
void atk_mw1278d_uart_start_rx_it(void);

void atk_mw1278d_uart_send_bytes(const uint8_t *data, uint16_t len);
void atk_mw1278d_uart_send_string(const char *str);

void atk_mw1278d_uart_rx_restart(void);
uint8_t *atk_mw1278d_uart_rx_get_frame(void);
uint16_t atk_mw1278d_uart_rx_get_frame_len(void);
void atk_mw1278d_uart_poll(void);
void atk_mw1278d_uart_rx_cplt_callback(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif
