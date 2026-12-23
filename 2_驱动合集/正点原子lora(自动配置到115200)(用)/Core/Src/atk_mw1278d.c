#include "atk_mw1278d.h"
#include <string.h>
#include <stdio.h>
#include <stdarg.h>

static UART_HandleTypeDef *g_debug_uart = NULL;

static void atk_mw1278d_hw_init(void)
{
    GPIO_InitTypeDef gpio_init_struct = {0};

    ATK_MW1278D_AUX_GPIO_CLK_ENABLE();
    ATK_MW1278D_MD0_GPIO_CLK_ENABLE();

    gpio_init_struct.Pin = ATK_MW1278D_AUX_GPIO_PIN;
    gpio_init_struct.Mode = GPIO_MODE_INPUT;
    gpio_init_struct.Pull = GPIO_PULLUP;
    gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(ATK_MW1278D_AUX_GPIO_PORT, &gpio_init_struct);

    gpio_init_struct.Pin = ATK_MW1278D_MD0_GPIO_PIN;
    gpio_init_struct.Mode = GPIO_MODE_OUTPUT_PP;
    gpio_init_struct.Pull = GPIO_PULLDOWN;
    gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(ATK_MW1278D_MD0_GPIO_PORT, &gpio_init_struct);

    ATK_MW1278D_MD0(0);
}

static void atk_mw1278d_dbg(const char *fmt, ...)
{
    char buf[96];
    va_list ap;
    int len;

    if (g_debug_uart == NULL)
    {
        return;
    }

    va_start(ap, fmt);
    len = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    if (len <= 0)
    {
        return;
    }

    if ((size_t)len > sizeof(buf))
    {
        len = sizeof(buf);
    }

    HAL_UART_Transmit(g_debug_uart, (uint8_t *)buf, (uint16_t)len, 1000);
}

static uint32_t atk_mw1278d_uartrate_to_bps(atk_mw1278d_uartrate_t rate)
{
    switch (rate)
    {
        case ATK_MW1278D_UARTRATE_1200BPS:   return 1200U;
        case ATK_MW1278D_UARTRATE_2400BPS:   return 2400U;
        case ATK_MW1278D_UARTRATE_4800BPS:   return 4800U;
        case ATK_MW1278D_UARTRATE_9600BPS:   return 9600U;
        case ATK_MW1278D_UARTRATE_19200BPS:  return 19200U;
        case ATK_MW1278D_UARTRATE_38400BPS:  return 38400U;
        case ATK_MW1278D_UARTRATE_57600BPS:  return 57600U;
        case ATK_MW1278D_UARTRATE_115200BPS: return 115200U;
        default: return 115200U;
    }
}

void atk_mw1278d_bind_lora_uart(UART_HandleTypeDef *huart)
{
    atk_mw1278d_uart_attach(huart);
}

void atk_mw1278d_bind_debug_uart(UART_HandleTypeDef *huart)
{
    g_debug_uart = huart;
}

void atk_mw1278d_boot_cfg_default(atk_mw1278d_boot_cfg_t *cfg)
{
    if (cfg == NULL)
    {
        return;
    }

    cfg->addr = 0x0001U;
    cfg->channel = 23U;
    cfg->wlrate = ATK_MW1278D_WLRATE_19K2;
    cfg->tpower = ATK_MW1278D_TPOWER_20DBM;
    cfg->workmode = ATK_MW1278D_WORKMODE_NORMAL;
    cfg->tmode = ATK_MW1278D_TMODE_TT;
    cfg->uart_baud = ATK_MW1278D_UARTRATE_115200BPS;
    cfg->uart_parity = ATK_MW1278D_UARTPARI_NONE;
    cfg->save_to_flash = ATK_MW1278D_ENABLE;
    cfg->echo_enable = ATK_MW1278D_DISABLE;
}

uint8_t atk_mw1278d_init(uint32_t baudrate)
{
    uint8_t ret;

    if (atk_mw1278d_uart_get_handle() == NULL)
    {
        return ATK_MW1278D_ENOBIND;
    }

    atk_mw1278d_hw_init();
    atk_mw1278d_uart_init(baudrate);

    atk_mw1278d_enter_config();
    HAL_Delay(50);
    ret = atk_mw1278d_at_test();
    atk_mw1278d_exit_config();
    HAL_Delay(50);

    if (ret != ATK_MW1278D_EOK)
    {
        return ATK_MW1278D_ERROR;
    }

    return ATK_MW1278D_EOK;
}

void atk_mw1278d_enter_config(void)
{
    ATK_MW1278D_MD0(1);
}

void atk_mw1278d_exit_config(void)
{
    ATK_MW1278D_MD0(0);
}

uint8_t atk_mw1278d_free(void)
{
    return (ATK_MW1278D_AUX() == GPIO_PIN_SET) ? ATK_MW1278D_EOK : ATK_MW1278D_EBUSY;
}

uint8_t atk_mw1278d_send_at_cmd(char *cmd, char *ack, uint32_t timeout)
{
    uint8_t *ret = NULL;

    atk_mw1278d_uart_rx_restart();
    atk_mw1278d_uart_printf("%s\r\n", cmd);

    if ((ack == NULL) || (timeout == 0U))
    {
        return ATK_MW1278D_EOK;
    }

    while (timeout > 0U)
    {
        atk_mw1278d_uart_poll();
        ret = atk_mw1278d_uart_rx_get_frame();
        if (ret != NULL)
        {
            if (strstr((const char *)ret, ack) != NULL)
            {
                return ATK_MW1278D_EOK;
            }
            atk_mw1278d_uart_rx_restart();
        }

        timeout--;
        HAL_Delay(1);
    }

    return ATK_MW1278D_ETIMEOUT;
}

uint8_t atk_mw1278d_at_test(void)
{
    uint8_t ret;
    uint8_t i;

    for (i = 0; i < 10U; i++)
    {
        ret = atk_mw1278d_send_at_cmd("AT", "OK", ATK_MW1278D_AT_TIMEOUT);
        if (ret == ATK_MW1278D_EOK)
        {
            return ATK_MW1278D_EOK;
        }
        HAL_Delay(30);
    }

    return ATK_MW1278D_ERROR;
}

uint8_t atk_mw1278d_echo_config(atk_mw1278d_enable_t enable)
{
    uint8_t ret;
    char cmd[8] = {0};

    switch (enable)
    {
        case ATK_MW1278D_ENABLE:  snprintf(cmd, sizeof(cmd), "ATE1"); break;
        case ATK_MW1278D_DISABLE: snprintf(cmd, sizeof(cmd), "ATE0"); break;
        default: return ATK_MW1278D_EINVAL;
    }

    ret = atk_mw1278d_send_at_cmd(cmd, "OK", ATK_MW1278D_AT_TIMEOUT);
    return (ret == ATK_MW1278D_EOK) ? ATK_MW1278D_EOK : ATK_MW1278D_ERROR;
}

uint8_t atk_mw1278d_sw_reset(void)
{
    return (atk_mw1278d_send_at_cmd("AT+RESET", "OK", ATK_MW1278D_AT_TIMEOUT) == ATK_MW1278D_EOK)
           ? ATK_MW1278D_EOK : ATK_MW1278D_ERROR;
}

uint8_t atk_mw1278d_flash_config(atk_mw1278d_enable_t enable)
{
    char cmd[16] = {0};

    switch (enable)
    {
        case ATK_MW1278D_DISABLE: snprintf(cmd, sizeof(cmd), "AT+FLASH=0"); break;
        case ATK_MW1278D_ENABLE:  snprintf(cmd, sizeof(cmd), "AT+FLASH=1"); break;
        default: return ATK_MW1278D_EINVAL;
    }

    return (atk_mw1278d_send_at_cmd(cmd, "OK", ATK_MW1278D_AT_TIMEOUT) == ATK_MW1278D_EOK)
           ? ATK_MW1278D_EOK : ATK_MW1278D_ERROR;
}

uint8_t atk_mw1278d_default(void)
{
    return (atk_mw1278d_send_at_cmd("AT+DEFAULT", "OK", ATK_MW1278D_AT_TIMEOUT) == ATK_MW1278D_EOK)
           ? ATK_MW1278D_EOK : ATK_MW1278D_ERROR;
}

uint8_t atk_mw1278d_addr_config(uint16_t addr)
{
    char cmd[24] = {0};
    snprintf(cmd, sizeof(cmd), "AT+ADDR=%02X,%02X", (uint8_t)(addr >> 8), (uint8_t)addr);

    return (atk_mw1278d_send_at_cmd(cmd, "OK", ATK_MW1278D_AT_TIMEOUT) == ATK_MW1278D_EOK)
           ? ATK_MW1278D_EOK : ATK_MW1278D_ERROR;
}

uint8_t atk_mw1278d_tpower_config(atk_mw1278d_tpower_t tpower)
{
    char cmd[24] = {0};

    if (tpower > ATK_MW1278D_TPOWER_20DBM)
    {
        return ATK_MW1278D_EINVAL;
    }

    snprintf(cmd, sizeof(cmd), "AT+TPOWER=%d", (int)tpower);
    return (atk_mw1278d_send_at_cmd(cmd, "OK", ATK_MW1278D_AT_TIMEOUT) == ATK_MW1278D_EOK)
           ? ATK_MW1278D_EOK : ATK_MW1278D_ERROR;
}

uint8_t atk_mw1278d_workmode_config(atk_mw1278d_workmode_t workmode)
{
    char cmd[24] = {0};

    if (workmode > ATK_MW1278D_WORKMODE_SIGNAL)
    {
        return ATK_MW1278D_EINVAL;
    }

    snprintf(cmd, sizeof(cmd), "AT+CWMODE=%d", (int)workmode);
    return (atk_mw1278d_send_at_cmd(cmd, "OK", ATK_MW1278D_AT_TIMEOUT) == ATK_MW1278D_EOK)
           ? ATK_MW1278D_EOK : ATK_MW1278D_ERROR;
}

uint8_t atk_mw1278d_tmode_config(atk_mw1278d_tmode_t tmode)
{
    char cmd[24] = {0};

    if (tmode > ATK_MW1278D_TMODE_DT)
    {
        return ATK_MW1278D_EINVAL;
    }

    snprintf(cmd, sizeof(cmd), "AT+TMODE=%d", (int)tmode);
    return (atk_mw1278d_send_at_cmd(cmd, "OK", ATK_MW1278D_AT_TIMEOUT) == ATK_MW1278D_EOK)
           ? ATK_MW1278D_EOK : ATK_MW1278D_ERROR;
}

uint8_t atk_mw1278d_wlrate_channel_config(atk_mw1278d_wlrate_t wlrate, uint8_t channel)
{
    char cmd[24] = {0};

    if ((wlrate < ATK_MW1278D_WLRATE_1K2) || (wlrate > ATK_MW1278D_WLRATE_19K2))
    {
        return ATK_MW1278D_EINVAL;
    }

    if (channel > 83U)
    {
        return ATK_MW1278D_EINVAL;
    }

    snprintf(cmd, sizeof(cmd), "AT+WLRATE=%d,%d", (int)channel, (int)wlrate);
    return (atk_mw1278d_send_at_cmd(cmd, "OK", ATK_MW1278D_AT_TIMEOUT) == ATK_MW1278D_EOK)
           ? ATK_MW1278D_EOK : ATK_MW1278D_ERROR;
}

uint8_t atk_mw1278d_wltime_config(atk_mw1278d_wltime_t wltime)
{
    char cmd[24] = {0};

    if (wltime > ATK_MW1278D_WLTIME_2S)
    {
        return ATK_MW1278D_EINVAL;
    }

    snprintf(cmd, sizeof(cmd), "AT+WLTIME=%d", (int)wltime);
    return (atk_mw1278d_send_at_cmd(cmd, "OK", ATK_MW1278D_AT_TIMEOUT) == ATK_MW1278D_EOK)
           ? ATK_MW1278D_EOK : ATK_MW1278D_ERROR;
}

uint8_t atk_mw1278d_uart_config(atk_mw1278d_uartrate_t baudrate, atk_mw1278d_uartpari_t parity)
{
    char cmd[24] = {0};

    if (baudrate > ATK_MW1278D_UARTRATE_115200BPS)
    {
        return ATK_MW1278D_EINVAL;
    }

    if (parity > ATK_MW1278D_UARTPARI_ODD)
    {
        return ATK_MW1278D_EINVAL;
    }

    snprintf(cmd, sizeof(cmd), "AT+UART=%d,%d", (int)baudrate, (int)parity);
    return (atk_mw1278d_send_at_cmd(cmd, "OK", ATK_MW1278D_AT_TIMEOUT) == ATK_MW1278D_EOK)
           ? ATK_MW1278D_EOK : ATK_MW1278D_ERROR;
}

uint8_t atk_mw1278d_boot_auto_config(const atk_mw1278d_boot_cfg_t *cfg)
{
    static const uint32_t baud_table[] = {115200U, 57600U, 38400U, 19200U, 9600U, 4800U, 2400U, 1200U};
    uint8_t i;
    uint8_t found = 0U;
    uint32_t target_bps;

    if ((cfg == NULL) || (atk_mw1278d_uart_get_handle() == NULL))
    {
        return ATK_MW1278D_ENOBIND;
    }

    atk_mw1278d_hw_init();

    for (i = 0; i < (uint8_t)(sizeof(baud_table) / sizeof(baud_table[0])); i++)
    {
        if (atk_mw1278d_init(baud_table[i]) == ATK_MW1278D_EOK)
        {
            found = 1U;
            break;
        }
        HAL_Delay(120);
    }

    if (found == 0U)
    {
        atk_mw1278d_dbg("LORA INIT FAIL\r\n");
        return ATK_MW1278D_ERROR;
    }

    atk_mw1278d_enter_config();
    HAL_Delay(50);

    if (atk_mw1278d_at_test() != ATK_MW1278D_EOK)
    {
        atk_mw1278d_dbg("LORA AT FAIL\r\n");
        atk_mw1278d_exit_config();
        return ATK_MW1278D_ERROR;
    }

    if (atk_mw1278d_flash_config(cfg->save_to_flash) != ATK_MW1278D_EOK)
    {
        atk_mw1278d_dbg("FLASH CFG FAIL\r\n");
        atk_mw1278d_exit_config();
        return ATK_MW1278D_ERROR;
    }

    if (atk_mw1278d_echo_config(cfg->echo_enable) != ATK_MW1278D_EOK)
    {
        atk_mw1278d_dbg("ECHO CFG FAIL\r\n");
        atk_mw1278d_exit_config();
        return ATK_MW1278D_ERROR;
    }

    if (atk_mw1278d_workmode_config(cfg->workmode) != ATK_MW1278D_EOK)
    {
        atk_mw1278d_dbg("WORKMODE CFG FAIL\r\n");
        atk_mw1278d_exit_config();
        return ATK_MW1278D_ERROR;
    }

    if (atk_mw1278d_tmode_config(cfg->tmode) != ATK_MW1278D_EOK)
    {
        atk_mw1278d_dbg("TMODE CFG FAIL\r\n");
        atk_mw1278d_exit_config();
        return ATK_MW1278D_ERROR;
    }

    if (atk_mw1278d_tpower_config(cfg->tpower) != ATK_MW1278D_EOK)
    {
        atk_mw1278d_dbg("TPOWER CFG FAIL\r\n");
        atk_mw1278d_exit_config();
        return ATK_MW1278D_ERROR;
    }

    if (atk_mw1278d_wlrate_channel_config(cfg->wlrate, cfg->channel) != ATK_MW1278D_EOK)
    {
        atk_mw1278d_dbg("CHANNEL CFG FAIL\r\n");
        atk_mw1278d_exit_config();
        return ATK_MW1278D_ERROR;
    }

    if (atk_mw1278d_addr_config(cfg->addr) != ATK_MW1278D_EOK)
    {
        atk_mw1278d_dbg("ADDR CFG FAIL\r\n");
        atk_mw1278d_exit_config();
        return ATK_MW1278D_ERROR;
    }

    if (atk_mw1278d_uart_config(cfg->uart_baud, cfg->uart_parity) != ATK_MW1278D_EOK)
    {
        atk_mw1278d_dbg("UART CFG FAIL\r\n");
        atk_mw1278d_exit_config();
        return ATK_MW1278D_ERROR;
    }

    HAL_Delay(100);
    atk_mw1278d_exit_config();
    HAL_Delay(100);

    target_bps = atk_mw1278d_uartrate_to_bps(cfg->uart_baud);
    atk_mw1278d_uart_init(target_bps);
    atk_mw1278d_uart_rx_restart();

    atk_mw1278d_dbg("LORA READY %lu\r\n", (unsigned long)target_bps);
    return ATK_MW1278D_EOK;
}

void atk_mw1278d_poll(void)
{
    atk_mw1278d_uart_poll();
}

uint8_t atk_mw1278d_forward_to_uart(UART_HandleTypeDef *huart)
{
    uint8_t *frame;
    uint16_t len;

    if (huart == NULL)
    {
        return 0U;
    }

    atk_mw1278d_uart_poll();
    frame = atk_mw1278d_uart_rx_get_frame();
    if (frame == NULL)
    {
        return 0U;
    }

    len = atk_mw1278d_uart_rx_get_frame_len();
    if (len > 0U)
    {
        HAL_UART_Transmit(huart, frame, len, 1000);
    }
    atk_mw1278d_uart_rx_restart();
    return 1U;
}

void atk_mw1278d_rx_cplt_callback(UART_HandleTypeDef *huart)
{
    atk_mw1278d_uart_rx_cplt_callback(huart);
}
