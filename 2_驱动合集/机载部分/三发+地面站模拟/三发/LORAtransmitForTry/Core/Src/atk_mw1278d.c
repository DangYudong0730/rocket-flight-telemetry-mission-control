#include "atk_mw1278d.h"
#include <stdio.h>
#include <string.h>

static uint32_t atk_mw1278d_baud_to_value(atk_mw1278d_uartrate_t baud)
{
    switch (baud)
    {
        case ATK_MW1278D_UARTRATE_1200BPS:   return 1200;
        case ATK_MW1278D_UARTRATE_2400BPS:   return 2400;
        case ATK_MW1278D_UARTRATE_4800BPS:   return 4800;
        case ATK_MW1278D_UARTRATE_9600BPS:   return 9600;
        case ATK_MW1278D_UARTRATE_19200BPS:  return 19200;
        case ATK_MW1278D_UARTRATE_38400BPS:  return 38400;
        case ATK_MW1278D_UARTRATE_57600BPS:  return 57600;
        case ATK_MW1278D_UARTRATE_115200BPS: return 115200;
        default:                             return 115200;
    }
}

void atk_mw1278d_bind_uart(UART_HandleTypeDef *huart)
{
    atk_mw1278d_uart_bind(huart);
    atk_mw1278d_uart_start_rx_it();
}

void atk_mw1278d_hw_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    ATK_MW1278D_AUX_GPIO_CLK_ENABLE();
    ATK_MW1278D_MD0_GPIO_CLK_ENABLE();

    gpio.Pin = ATK_MW1278D_AUX_GPIO_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(ATK_MW1278D_AUX_GPIO_PORT, &gpio);

    gpio.Pin = ATK_MW1278D_MD0_GPIO_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(ATK_MW1278D_MD0_GPIO_PORT, &gpio);

    ATK_MW1278D_MD0_SET(0);
}

void atk_mw1278d_enter_config(void)
{
    ATK_MW1278D_MD0_SET(1);
    HAL_Delay(50);
}

void atk_mw1278d_exit_config(void)
{
    ATK_MW1278D_MD0_SET(0);
    HAL_Delay(50);
}

uint8_t atk_mw1278d_send_at_cmd(const char *cmd, const char *ack, uint32_t timeout_ms)
{
    char send_buf[64];
    uint8_t *frame;

    if (cmd == NULL)
    {
        return ATK_MW1278D_EINVAL;
    }

    atk_mw1278d_uart_rx_restart();
    snprintf(send_buf, sizeof(send_buf), "%s\r\n", cmd);
    atk_mw1278d_uart_send_string(send_buf);

    if ((ack == NULL) || (timeout_ms == 0U))
    {
        return ATK_MW1278D_EOK;
    }

    while (timeout_ms-- > 0U)
    {
        atk_mw1278d_uart_poll();
        frame = atk_mw1278d_uart_rx_get_frame();
        if (frame != NULL)
        {
            if (strstr((const char *)frame, ack) != NULL)
            {
                return ATK_MW1278D_EOK;
            }
            atk_mw1278d_uart_rx_restart();
        }
        HAL_Delay(1);
    }

    return ATK_MW1278D_ETIMEOUT;
}

uint8_t atk_mw1278d_at_test(void)
{
    uint8_t i;
    for (i = 0; i < 5; i++)
    {
        if (atk_mw1278d_send_at_cmd("AT", "OK", ATK_MW1278D_AT_TIMEOUT_MS) == ATK_MW1278D_EOK)
        {
            return ATK_MW1278D_EOK;
        }
        HAL_Delay(50);
    }
    return ATK_MW1278D_ERROR;
}

uint8_t atk_mw1278d_flash_config(atk_mw1278d_enable_t enable)
{
    char cmd[16];
    snprintf(cmd, sizeof(cmd), "AT+FLASH=%d", (int)enable);
    return (atk_mw1278d_send_at_cmd(cmd, "OK", ATK_MW1278D_AT_TIMEOUT_MS) == ATK_MW1278D_EOK) ? ATK_MW1278D_EOK : ATK_MW1278D_ERROR;
}

uint8_t atk_mw1278d_addr_config(uint16_t addr)
{
    char cmd[24];
    snprintf(cmd, sizeof(cmd), "AT+ADDR=%02X,%02X", (uint8_t)((addr >> 8) & 0xFF), (uint8_t)(addr & 0xFF));
    return (atk_mw1278d_send_at_cmd(cmd, "OK", ATK_MW1278D_AT_TIMEOUT_MS) == ATK_MW1278D_EOK) ? ATK_MW1278D_EOK : ATK_MW1278D_ERROR;
}

uint8_t atk_mw1278d_tpower_config(atk_mw1278d_tpower_t tpower)
{
    char cmd[24];
    snprintf(cmd, sizeof(cmd), "AT+TPOWER=%d", (int)tpower);
    return (atk_mw1278d_send_at_cmd(cmd, "OK", ATK_MW1278D_AT_TIMEOUT_MS) == ATK_MW1278D_EOK) ? ATK_MW1278D_EOK : ATK_MW1278D_ERROR;
}

uint8_t atk_mw1278d_workmode_config(atk_mw1278d_workmode_t workmode)
{
    char cmd[24];
    snprintf(cmd, sizeof(cmd), "AT+CWMODE=%d", (int)workmode);
    return (atk_mw1278d_send_at_cmd(cmd, "OK", ATK_MW1278D_AT_TIMEOUT_MS) == ATK_MW1278D_EOK) ? ATK_MW1278D_EOK : ATK_MW1278D_ERROR;
}

uint8_t atk_mw1278d_tmode_config(atk_mw1278d_tmode_t tmode)
{
    char cmd[24];
    snprintf(cmd, sizeof(cmd), "AT+TMODE=%d", (int)tmode);
    return (atk_mw1278d_send_at_cmd(cmd, "OK", ATK_MW1278D_AT_TIMEOUT_MS) == ATK_MW1278D_EOK) ? ATK_MW1278D_EOK : ATK_MW1278D_ERROR;
}

uint8_t atk_mw1278d_wlrate_channel_config(atk_mw1278d_wlrate_t wlrate, uint8_t channel)
{
    char cmd[24];
    if (channel > 83U)
    {
        return ATK_MW1278D_EINVAL;
    }
    snprintf(cmd, sizeof(cmd), "AT+WLRATE=%d,%d", (int)channel, (int)wlrate);
    return (atk_mw1278d_send_at_cmd(cmd, "OK", ATK_MW1278D_AT_TIMEOUT_MS) == ATK_MW1278D_EOK) ? ATK_MW1278D_EOK : ATK_MW1278D_ERROR;
}

uint8_t atk_mw1278d_uart_config(atk_mw1278d_uartrate_t baudrate, atk_mw1278d_uartpari_t parity)
{
    char cmd[24];
    snprintf(cmd, sizeof(cmd), "AT+UART=%d,%d", (int)baudrate, (int)parity);
    return (atk_mw1278d_send_at_cmd(cmd, "OK", ATK_MW1278D_AT_TIMEOUT_MS) == ATK_MW1278D_EOK) ? ATK_MW1278D_EOK : ATK_MW1278D_ERROR;
}

void atk_mw1278d_boot_cfg_default(atk_mw1278d_boot_cfg_t *cfg)
{
    if (cfg == NULL)
    {
        return;
    }

    cfg->addr = 0x0001;
    cfg->channel = 23;
    cfg->wlrate = ATK_MW1278D_WLRATE_19K2;
    cfg->tpower = ATK_MW1278D_TPOWER_20DBM;
    cfg->uart_baud = ATK_MW1278D_UARTRATE_115200BPS;
    cfg->uart_parity = ATK_MW1278D_UARTPARI_NONE;
    cfg->workmode = ATK_MW1278D_WORKMODE_NORMAL;
    cfg->tmode = ATK_MW1278D_TMODE_TT;
    cfg->save_to_flash = ATK_MW1278D_ENABLE;
}

uint8_t atk_mw1278d_boot_auto_config(const atk_mw1278d_boot_cfg_t *cfg)
{
    static const uint32_t baud_try_list[] = {115200, 57600, 38400, 19200, 9600, 4800, 2400, 1200};
    uint8_t found = 0;
    uint32_t i;
    uint32_t final_baud;

    if (cfg == NULL)
    {
        return ATK_MW1278D_EINVAL;
    }

    atk_mw1278d_hw_init();

    for (i = 0; i < (sizeof(baud_try_list) / sizeof(baud_try_list[0])); i++)
    {
        atk_mw1278d_uart_reconfig(baud_try_list[i]);
        atk_mw1278d_uart_start_rx_it();
        atk_mw1278d_enter_config();

        if (atk_mw1278d_at_test() == ATK_MW1278D_EOK)
        {
            found = 1;
            break;
        }

        atk_mw1278d_exit_config();
        HAL_Delay(50);
    }

    if (found == 0U)
    {
        atk_mw1278d_exit_config();
        return ATK_MW1278D_ERROR;
    }

    if (cfg->save_to_flash == ATK_MW1278D_ENABLE)
    {
        if (atk_mw1278d_flash_config(ATK_MW1278D_ENABLE) != ATK_MW1278D_EOK)
        {
            atk_mw1278d_exit_config();
            return ATK_MW1278D_ERROR;
        }
    }

    if (atk_mw1278d_workmode_config(cfg->workmode) != ATK_MW1278D_EOK)
    {
        atk_mw1278d_exit_config();
        return ATK_MW1278D_ERROR;
    }

    if (atk_mw1278d_tmode_config(cfg->tmode) != ATK_MW1278D_EOK)
    {
        atk_mw1278d_exit_config();
        return ATK_MW1278D_ERROR;
    }

    if (atk_mw1278d_tpower_config(cfg->tpower) != ATK_MW1278D_EOK)
    {
        atk_mw1278d_exit_config();
        return ATK_MW1278D_ERROR;
    }

    if (atk_mw1278d_wlrate_channel_config(cfg->wlrate, cfg->channel) != ATK_MW1278D_EOK)
    {
        atk_mw1278d_exit_config();
        return ATK_MW1278D_ERROR;
    }

    if (atk_mw1278d_addr_config(cfg->addr) != ATK_MW1278D_EOK)
    {
        atk_mw1278d_exit_config();
        return ATK_MW1278D_ERROR;
    }

    if (atk_mw1278d_uart_config(cfg->uart_baud, cfg->uart_parity) != ATK_MW1278D_EOK)
    {
        atk_mw1278d_exit_config();
        return ATK_MW1278D_ERROR;
    }

    final_baud = atk_mw1278d_baud_to_value(cfg->uart_baud);

    HAL_Delay(100);
    atk_mw1278d_exit_config();
    HAL_Delay(100);

    atk_mw1278d_uart_reconfig(final_baud);
    atk_mw1278d_uart_start_rx_it();
    atk_mw1278d_uart_rx_restart();

    return ATK_MW1278D_EOK;
}

void atk_mw1278d_send_bytes(const uint8_t *data, uint16_t len)
{
    atk_mw1278d_uart_send_bytes(data, len);
}

void atk_mw1278d_send_text(const char *text)
{
    atk_mw1278d_uart_send_string(text);
}
