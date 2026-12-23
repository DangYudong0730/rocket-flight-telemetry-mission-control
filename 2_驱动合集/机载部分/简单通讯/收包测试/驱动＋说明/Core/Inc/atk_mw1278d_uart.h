#ifndef __ATK_MW1278D_UART_H
#define __ATK_MW1278D_UART_H

#include "main.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ATK_MW1278D_FRAME_IDLE_MS      8U
#define ATK_MW1278D_UART_RX_BUF_SIZE   256U
#define ATK_MW1278D_UART_TX_BUF_SIZE   128U

void atk_mw1278d_uart_attach(UART_HandleTypeDef *huart);
UART_HandleTypeDef *atk_mw1278d_uart_get_handle(void);
void atk_mw1278d_uart_init(uint32_t baudrate);
void atk_mw1278d_uart_printf(char *fmt, ...);
void atk_mw1278d_uart_rx_restart(void);
uint8_t *atk_mw1278d_uart_rx_get_frame(void);
uint16_t atk_mw1278d_uart_rx_get_frame_len(void);
void atk_mw1278d_uart_poll(void);
void atk_mw1278d_uart_rx_cplt_callback(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif
