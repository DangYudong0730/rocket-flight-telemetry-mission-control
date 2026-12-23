#include "atk_mw1278d_uart.h"
#include <string.h>

static UART_HandleTypeDef *s_huart = NULL;
static uint8_t s_rx_byte = 0;

static struct
{
    uint8_t buf[ATK_MW1278D_UART_RX_BUF_SIZE];
    uint16_t len;
    uint8_t finish;
    uint8_t receiving;
    uint32_t last_tick;
} s_rx = {0};

void atk_mw1278d_uart_bind(UART_HandleTypeDef *huart)
{
    s_huart = huart;
}

void atk_mw1278d_uart_reconfig(uint32_t baudrate)
{
    if (s_huart == NULL)
    {
        return;
    }

    HAL_UART_DeInit(s_huart);
    s_huart->Init.BaudRate = baudrate;
    s_huart->Init.WordLength = UART_WORDLENGTH_8B;
    s_huart->Init.StopBits = UART_STOPBITS_1;
    s_huart->Init.Parity = UART_PARITY_NONE;
    s_huart->Init.Mode = UART_MODE_TX_RX;
    s_huart->Init.HwFlowCtl = UART_HWCONTROL_NONE;
    s_huart->Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(s_huart);
}

void atk_mw1278d_uart_start_rx_it(void)
{
    if (s_huart == NULL)
    {
        return;
    }

    HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1);
}

void atk_mw1278d_uart_send_bytes(const uint8_t *data, uint16_t len)
{
    if ((s_huart == NULL) || (data == NULL) || (len == 0))
    {
        return;
    }

    HAL_UART_Transmit(s_huart, (uint8_t *)data, len, HAL_MAX_DELAY);
}

void atk_mw1278d_uart_send_string(const char *str)
{
    if (str == NULL)
    {
        return;
    }

    atk_mw1278d_uart_send_bytes((const uint8_t *)str, (uint16_t)strlen(str));
}

void atk_mw1278d_uart_rx_restart(void)
{
    s_rx.len = 0;
    s_rx.finish = 0;
    s_rx.receiving = 0;
    s_rx.last_tick = 0;
    memset(s_rx.buf, 0, sizeof(s_rx.buf));
}

uint8_t *atk_mw1278d_uart_rx_get_frame(void)
{
    if (s_rx.finish != 0)
    {
        return s_rx.buf;
    }

    return NULL;
}

uint16_t atk_mw1278d_uart_rx_get_frame_len(void)
{
    if (s_rx.finish != 0)
    {
        return s_rx.len;
    }

    return 0;
}

void atk_mw1278d_uart_poll(void)
{
    if ((s_rx.receiving != 0) && (s_rx.finish == 0))
    {
        if ((HAL_GetTick() - s_rx.last_tick) >= 10U)
        {
            s_rx.finish = 1;
            s_rx.receiving = 0;
            if (s_rx.len < ATK_MW1278D_UART_RX_BUF_SIZE)
            {
                s_rx.buf[s_rx.len] = 0;
            }
            else
            {
                s_rx.buf[ATK_MW1278D_UART_RX_BUF_SIZE - 1] = 0;
            }
        }
    }
}

void atk_mw1278d_uart_rx_cplt_callback(UART_HandleTypeDef *huart)
{
    if ((s_huart == NULL) || (huart != s_huart))
    {
        return;
    }

    if (s_rx.len < (ATK_MW1278D_UART_RX_BUF_SIZE - 1U))
    {
        s_rx.buf[s_rx.len++] = s_rx_byte;
    }
    else
    {
        s_rx.len = 0;
        s_rx.buf[s_rx.len++] = s_rx_byte;
    }

    s_rx.receiving = 1;
    s_rx.finish = 0;
    s_rx.last_tick = HAL_GetTick();

    HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1);
}
