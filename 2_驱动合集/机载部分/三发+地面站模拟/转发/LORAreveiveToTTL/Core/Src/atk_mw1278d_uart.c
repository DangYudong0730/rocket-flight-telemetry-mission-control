#include "atk_mw1278d_uart.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static UART_HandleTypeDef *g_uart_handle = NULL;
static uint8_t g_rx_byte = 0;
static uint8_t g_uart_tx_buf[ATK_MW1278D_UART_TX_BUF_SIZE];

static struct
{
    uint8_t buf[ATK_MW1278D_UART_RX_BUF_SIZE];
    uint16_t len;
    uint8_t finsh;
    uint32_t last_rx_tick;
} g_uart_rx_frame = {0};

void atk_mw1278d_uart_attach(UART_HandleTypeDef *huart)
{
    g_uart_handle = huart;
}

UART_HandleTypeDef *atk_mw1278d_uart_get_handle(void)
{
    return g_uart_handle;
}

void atk_mw1278d_uart_init(uint32_t baudrate)
{
    if (g_uart_handle == NULL)
    {
        return;
    }

    g_uart_handle->Init.BaudRate = baudrate;
    g_uart_handle->Init.WordLength = UART_WORDLENGTH_8B;
    g_uart_handle->Init.StopBits = UART_STOPBITS_1;
    g_uart_handle->Init.Parity = UART_PARITY_NONE;
    g_uart_handle->Init.Mode = UART_MODE_TX_RX;
    g_uart_handle->Init.HwFlowCtl = UART_HWCONTROL_NONE;
    g_uart_handle->Init.OverSampling = UART_OVERSAMPLING_16;

    HAL_UART_Init(g_uart_handle);
    atk_mw1278d_uart_rx_restart();
    HAL_UART_Receive_IT(g_uart_handle, &g_rx_byte, 1);
}

void atk_mw1278d_uart_printf(char *fmt, ...)
{
    va_list ap;
    int len;

    if (g_uart_handle == NULL)
    {
        return;
    }

    va_start(ap, fmt);
    len = vsnprintf((char *)g_uart_tx_buf, sizeof(g_uart_tx_buf), fmt, ap);
    va_end(ap);

    if (len < 0)
    {
        return;
    }

    if ((size_t)len > sizeof(g_uart_tx_buf))
    {
        len = sizeof(g_uart_tx_buf);
    }

    HAL_UART_Transmit(g_uart_handle, g_uart_tx_buf, (uint16_t)len, HAL_MAX_DELAY);
}

void atk_mw1278d_uart_rx_restart(void)
{
    g_uart_rx_frame.len = 0;
    g_uart_rx_frame.finsh = 0;
    g_uart_rx_frame.last_rx_tick = 0;
}

uint8_t *atk_mw1278d_uart_rx_get_frame(void)
{
    if (g_uart_rx_frame.finsh == 1U)
    {
        if (g_uart_rx_frame.len < ATK_MW1278D_UART_RX_BUF_SIZE)
        {
            g_uart_rx_frame.buf[g_uart_rx_frame.len] = '\0';
        }
        else
        {
            g_uart_rx_frame.buf[ATK_MW1278D_UART_RX_BUF_SIZE - 1U] = '\0';
        }
        return g_uart_rx_frame.buf;
    }
    return NULL;
}

uint16_t atk_mw1278d_uart_rx_get_frame_len(void)
{
    return (g_uart_rx_frame.finsh == 1U) ? g_uart_rx_frame.len : 0U;
}

void atk_mw1278d_uart_poll(void)
{
    if ((g_uart_rx_frame.finsh == 0U) && (g_uart_rx_frame.len > 0U))
    {
        if ((HAL_GetTick() - g_uart_rx_frame.last_rx_tick) >= ATK_MW1278D_FRAME_IDLE_MS)
        {
            g_uart_rx_frame.finsh = 1U;
        }
    }
}

void atk_mw1278d_uart_rx_cplt_callback(UART_HandleTypeDef *huart)
{
    if ((g_uart_handle == NULL) || (huart != g_uart_handle))
    {
        return;
    }

    if (g_uart_rx_frame.len < (ATK_MW1278D_UART_RX_BUF_SIZE - 1U))
    {
        g_uart_rx_frame.buf[g_uart_rx_frame.len++] = g_rx_byte;
    }
    else
    {
        g_uart_rx_frame.len = 0;
        g_uart_rx_frame.buf[g_uart_rx_frame.len++] = g_rx_byte;
    }

    g_uart_rx_frame.finsh = 0U;
    g_uart_rx_frame.last_rx_tick = HAL_GetTick();

    HAL_UART_Receive_IT(g_uart_handle, &g_rx_byte, 1);
}
