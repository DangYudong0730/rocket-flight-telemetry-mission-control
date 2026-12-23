#include "wh102_lora.h"
#include <string.h>

static WH102_LoRaConfig_t s_last_cfg;
static uint8_t s_cfg_valid = 0;

static HAL_StatusTypeDef WH102_LoRa_ReconfigUart(uint32_t baudrate);
static void WH102_LoRa_SetM0M1(uint8_t m0, uint8_t m1);
static void WH102_LoRa_BuildRawConfig(const WH102_LoRaConfig_t *cfg, uint8_t raw[6], uint8_t save_cmd);
static HAL_StatusTypeDef WH102_LoRa_ReadRawConfig(uint8_t raw[6]);
static void WH102_LoRa_ParseRawConfig(const uint8_t raw[6], WH102_LoRaConfig_t *cfg);
static HAL_StatusTypeDef WH102_LoRa_ReadExact(uint8_t *buf, uint16_t len, uint32_t timeout_ms);

uint32_t WH102_LoRa_BaudCodeToValue(WH102_LoRaUartBaud_t baud_code)
{
    switch (baud_code)
    {
        case WH102_UART_BAUD_1200:   return 1200U;
        case WH102_UART_BAUD_2400:   return 2400U;
        case WH102_UART_BAUD_4800:   return 4800U;
        case WH102_UART_BAUD_9600:   return 9600U;
        case WH102_UART_BAUD_19200:  return 19200U;
        case WH102_UART_BAUD_38400:  return 38400U;
        case WH102_UART_BAUD_57600:  return 57600U;
        case WH102_UART_BAUD_115200: return 115200U;
        default:                     return 9600U;
    }
}

void WH102_LoRa_LoadDefaultConfig(WH102_LoRaConfig_t *cfg)
{
    if (cfg == NULL)
    {
        return;
    }

    cfg->address      = 0x0000;
    cfg->channel      = 0x17;                  /* 433MHz 段常见默认信道 */
    cfg->parity       = WH102_PARITY_8N1;
    cfg->uart_baud    = WH102_UART_BAUD_9600;
    cfg->air_rate     = WH102_AIR_RATE_2K4;
    cfg->fixed_mode   = 0;
    cfg->io_push_pull = 1;
    cfg->wakeup_time  = 0;
    cfg->fec_enable   = 1;
    cfg->tx_power     = WH102_POWER_MAX;
}

HAL_StatusTypeDef WH102_LoRa_Begin(void)
{
    WH102_LoRa_LoadDefaultConfig(&s_last_cfg);
    s_cfg_valid = 1;

    if (WH102_LoRa_WaitAuxHigh(500U) != HAL_OK)
    {
        return HAL_TIMEOUT;
    }

    if (WH102_LoRa_SetMode(WH102_MODE_NORMAL) != HAL_OK)
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}

HAL_StatusTypeDef WH102_LoRa_WaitAuxHigh(uint32_t timeout_ms)
{
    uint32_t tick_start = HAL_GetTick();

    while (HAL_GPIO_ReadPin(WH102_LORA_AUX_GPIO_Port, WH102_LORA_AUX_Pin) == GPIO_PIN_RESET)
    {
        if ((HAL_GetTick() - tick_start) >= timeout_ms)
        {
            return HAL_TIMEOUT;
        }
    }

    /* 手册建议 AUX 拉高后再留一点稳定时间 */
    HAL_Delay(2);
    return HAL_OK;
}

HAL_StatusTypeDef WH102_LoRa_SetMode(WH102_LoRaMode_t mode)
{
    switch (mode)
    {
        case WH102_MODE_NORMAL:
            WH102_LoRa_SetM0M1(0U, 0U);
            break;

        case WH102_MODE_WAKE_UP:
            WH102_LoRa_SetM0M1(1U, 0U);
            break;

        case WH102_MODE_POWER_SAVE:
            WH102_LoRa_SetM0M1(0U, 1U);
            break;

        case WH102_MODE_SLEEP:
            WH102_LoRa_SetM0M1(1U, 1U);
            break;

        default:
            return HAL_ERROR;
    }

    HAL_Delay(2);
    return WH102_LoRa_WaitAuxHigh(300U);
}

HAL_StatusTypeDef WH102_LoRa_ReadConfig(WH102_LoRaConfig_t *cfg)
{
    uint8_t raw[6];
    HAL_StatusTypeDef ret;

    if (cfg == NULL)
    {
        return HAL_ERROR;
    }

    ret = WH102_LoRa_ReadRawConfig(raw);
    if (ret != HAL_OK)
    {
        return ret;
    }

    WH102_LoRa_ParseRawConfig(raw, cfg);
    s_last_cfg = *cfg;
    s_cfg_valid = 1;

    return HAL_OK;
}

HAL_StatusTypeDef WH102_LoRa_WriteConfig(const WH102_LoRaConfig_t *cfg, uint8_t save_to_flash)
{
    uint8_t raw[6];
    HAL_StatusTypeDef ret;

    if (cfg == NULL)
    {
        return HAL_ERROR;
    }

    if (cfg->channel > WH102_LORA_MAX_CHANNEL)
    {
        return HAL_ERROR;
    }

    WH102_LoRa_BuildRawConfig(cfg, raw, save_to_flash ? 0xC0U : 0xC2U);

    ret = WH102_LoRa_ReconfigUart(WH102_LORA_CFG_BAUDRATE);
    if (ret != HAL_OK)
    {
        return ret;
    }

    ret = WH102_LoRa_SetMode(WH102_MODE_SLEEP);
    if (ret != HAL_OK)
    {
        return ret;
    }

    ret = HAL_UART_Transmit(&WH102_LORA_UART_HANDLE, raw, sizeof(raw), 200U);
    if (ret != HAL_OK)
    {
        (void)WH102_LoRa_SetMode(WH102_MODE_NORMAL);
        return ret;
    }

    ret = WH102_LoRa_WaitAuxHigh(500U);
    if (ret != HAL_OK)
    {
        (void)WH102_LoRa_SetMode(WH102_MODE_NORMAL);
        return ret;
    }

    ret = WH102_LoRa_SetMode(WH102_MODE_NORMAL);
    if (ret != HAL_OK)
    {
        return ret;
    }

    ret = WH102_LoRa_ReconfigUart(WH102_LoRa_BaudCodeToValue(cfg->uart_baud));
    if (ret != HAL_OK)
    {
        return ret;
    }

    s_last_cfg = *cfg;
    s_cfg_valid = 1;
    return HAL_OK;
}

HAL_StatusTypeDef WH102_LoRa_SetAddressChannel(uint16_t address, uint8_t channel, uint8_t save_to_flash)
{
    WH102_LoRaConfig_t cfg;

    if (channel > WH102_LORA_MAX_CHANNEL)
    {
        return HAL_ERROR;
    }

    if (WH102_LoRa_ReadConfig(&cfg) != HAL_OK)
    {
        WH102_LoRa_LoadDefaultConfig(&cfg);
    }

    cfg.address = address;
    cfg.channel = channel;

    return WH102_LoRa_WriteConfig(&cfg, save_to_flash);
}

HAL_StatusTypeDef WH102_LoRa_SetTransparentMode(uint8_t save_to_flash)
{
    WH102_LoRaConfig_t cfg;

    if (WH102_LoRa_ReadConfig(&cfg) != HAL_OK)
    {
        WH102_LoRa_LoadDefaultConfig(&cfg);
    }

    cfg.fixed_mode = 0;
    return WH102_LoRa_WriteConfig(&cfg, save_to_flash);
}

HAL_StatusTypeDef WH102_LoRa_SetFixedMode(uint8_t save_to_flash)
{
    WH102_LoRaConfig_t cfg;

    if (WH102_LoRa_ReadConfig(&cfg) != HAL_OK)
    {
        WH102_LoRa_LoadDefaultConfig(&cfg);
    }

    cfg.fixed_mode = 1;
    return WH102_LoRa_WriteConfig(&cfg, save_to_flash);
}

HAL_StatusTypeDef WH102_LoRa_GetVersion(uint8_t version_bytes[4])
{
    uint8_t cmd[3] = {0xC3, 0xC3, 0xC3};
    HAL_StatusTypeDef ret;

    if (version_bytes == NULL)
    {
        return HAL_ERROR;
    }

    ret = WH102_LoRa_ReconfigUart(WH102_LORA_CFG_BAUDRATE);
    if (ret != HAL_OK)
    {
        return ret;
    }

    ret = WH102_LoRa_SetMode(WH102_MODE_SLEEP);
    if (ret != HAL_OK)
    {
        return ret;
    }

    ret = HAL_UART_Transmit(&WH102_LORA_UART_HANDLE, cmd, sizeof(cmd), 100U);
    if (ret != HAL_OK)
    {
        (void)WH102_LoRa_SetMode(WH102_MODE_NORMAL);
        return ret;
    }

    ret = WH102_LoRa_ReadExact(version_bytes, 4U, 100U);
    (void)WH102_LoRa_SetMode(WH102_MODE_NORMAL);

    if (s_cfg_valid)
    {
        (void)WH102_LoRa_ReconfigUart(WH102_LoRa_BaudCodeToValue(s_last_cfg.uart_baud));
    }
    else
    {
        (void)WH102_LoRa_ReconfigUart(WH102_LORA_CFG_BAUDRATE);
    }

    return ret;
}

HAL_StatusTypeDef WH102_LoRa_ResetModule(void)
{
    uint8_t cmd[3] = {0xC4, 0xC4, 0xC4};
    HAL_StatusTypeDef ret;

    ret = WH102_LoRa_ReconfigUart(WH102_LORA_CFG_BAUDRATE);
    if (ret != HAL_OK)
    {
        return ret;
    }

    ret = WH102_LoRa_SetMode(WH102_MODE_SLEEP);
    if (ret != HAL_OK)
    {
        return ret;
    }

    ret = HAL_UART_Transmit(&WH102_LORA_UART_HANDLE, cmd, sizeof(cmd), 100U);
    if (ret != HAL_OK)
    {
        return ret;
    }

    ret = WH102_LoRa_WaitAuxHigh(500U);
    if (ret != HAL_OK)
    {
        return ret;
    }

    ret = WH102_LoRa_SetMode(WH102_MODE_NORMAL);
    if (ret != HAL_OK)
    {
        return ret;
    }

    if (s_cfg_valid)
    {
        return WH102_LoRa_ReconfigUart(WH102_LoRa_BaudCodeToValue(s_last_cfg.uart_baud));
    }

    return WH102_LoRa_ReconfigUart(WH102_LORA_CFG_BAUDRATE);
}

HAL_StatusTypeDef WH102_LoRa_SendBytes(const uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
    uint16_t offset = 0U;
    HAL_StatusTypeDef ret;
    uint16_t chunk;

    if ((data == NULL) || (len == 0U))
    {
        return HAL_ERROR;
    }

    ret = WH102_LoRa_SetMode(WH102_MODE_NORMAL);
    if (ret != HAL_OK)
    {
        return ret;
    }

    while (offset < len)
    {
        chunk = (uint16_t)(len - offset);
        if (chunk > WH102_LORA_TX_CHUNK_SIZE)
        {
            chunk = WH102_LORA_TX_CHUNK_SIZE;
        }

        ret = WH102_LoRa_WaitAuxHigh(timeout_ms);
        if (ret != HAL_OK)
        {
            return ret;
        }

        ret = HAL_UART_Transmit(&WH102_LORA_UART_HANDLE, (uint8_t *)&data[offset], chunk, timeout_ms);
        if (ret != HAL_OK)
        {
            return ret;
        }

        ret = WH102_LoRa_WaitAuxHigh(timeout_ms);
        if (ret != HAL_OK)
        {
            return ret;
        }

        offset = (uint16_t)(offset + chunk);
    }

    return HAL_OK;
}

uint16_t WH102_LoRa_ReceiveBytes(uint8_t *buf,
                                 uint16_t buf_size,
                                 uint32_t first_byte_timeout_ms,
                                 uint32_t inter_byte_timeout_ms)
{
    uint16_t rx_len = 0U;
    uint8_t byte = 0U;
    uint32_t tick_start = HAL_GetTick();
    uint32_t last_rx_tick = 0U;

    if ((buf == NULL) || (buf_size == 0U))
    {
        return 0U;
    }

    (void)WH102_LoRa_SetMode(WH102_MODE_NORMAL);

    /* 等首字节 */
    while ((HAL_GetTick() - tick_start) < first_byte_timeout_ms)
    {
        if (HAL_UART_Receive(&WH102_LORA_UART_HANDLE, &byte, 1U, 1U) == HAL_OK)
        {
            buf[rx_len++] = byte;
            last_rx_tick = HAL_GetTick();
            break;
        }
    }

    if (rx_len == 0U)
    {
        return 0U;
    }

    /* 后续按字节间超时收 */
    while (rx_len < buf_size)
    {
        if (HAL_UART_Receive(&WH102_LORA_UART_HANDLE, &byte, 1U, 1U) == HAL_OK)
        {
            buf[rx_len++] = byte;
            last_rx_tick = HAL_GetTick();
        }
        else
        {
            if ((HAL_GetTick() - last_rx_tick) >= inter_byte_timeout_ms)
            {
                break;
            }
        }
    }

    return rx_len;
}

HAL_StatusTypeDef WH102_LoRa_Send38Bytes(const uint8_t payload[WH102_LORA_PACKET_38_SIZE],
                                         uint32_t timeout_ms)
{
    if (payload == NULL)
    {
        return HAL_ERROR;
    }

    return WH102_LoRa_SendBytes(payload, WH102_LORA_PACKET_38_SIZE, timeout_ms);
}

HAL_StatusTypeDef WH102_LoRa_Receive38Bytes(uint8_t payload[WH102_LORA_PACKET_38_SIZE],
                                            uint32_t timeout_ms)
{
    if (payload == NULL)
    {
        return HAL_ERROR;
    }

    if (WH102_LoRa_SetMode(WH102_MODE_NORMAL) != HAL_OK)
    {
        return HAL_ERROR;
    }

    return WH102_LoRa_ReadExact(payload, WH102_LORA_PACKET_38_SIZE, timeout_ms);
}

HAL_StatusTypeDef WH102_LoRa_SendFixed(uint16_t dest_addr,
                                       uint8_t dest_channel,
                                       const uint8_t *data,
                                       uint16_t len,
                                       uint32_t timeout_ms)
{
    uint8_t frame[WH102_LORA_MAX_APP_PAYLOAD + WH102_LORA_FIXED_HEAD_SIZE];

    if ((data == NULL) || (len == 0U))
    {
        return HAL_ERROR;
    }

    if (dest_channel > WH102_LORA_MAX_CHANNEL)
    {
        return HAL_ERROR;
    }

    if (len > WH102_LORA_MAX_APP_PAYLOAD)
    {
        return HAL_ERROR;
    }

    frame[0] = (uint8_t)((dest_addr >> 8) & 0xFFU);
    frame[1] = (uint8_t)(dest_addr & 0xFFU);
    frame[2] = dest_channel;
    memcpy(&frame[3], data, len);

    return WH102_LoRa_SendBytes(frame, (uint16_t)(len + 3U), timeout_ms);
}

static HAL_StatusTypeDef WH102_LoRa_ReconfigUart(uint32_t baudrate)
{
    if (WH102_LORA_UART_HANDLE.Init.BaudRate == baudrate)
    {
        return HAL_OK;
    }

    WH102_LORA_UART_HANDLE.Init.BaudRate = baudrate;

    if (HAL_UART_DeInit(&WH102_LORA_UART_HANDLE) != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (HAL_UART_Init(&WH102_LORA_UART_HANDLE) != HAL_OK)
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}

static void WH102_LoRa_SetM0M1(uint8_t m0, uint8_t m1)
{
    HAL_GPIO_WritePin(WH102_LORA_M0_GPIO_Port,
                      WH102_LORA_M0_Pin,
                      m0 ? GPIO_PIN_SET : GPIO_PIN_RESET);

    HAL_GPIO_WritePin(WH102_LORA_M1_GPIO_Port,
                      WH102_LORA_M1_Pin,
                      m1 ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void WH102_LoRa_BuildRawConfig(const WH102_LoRaConfig_t *cfg, uint8_t raw[6], uint8_t save_cmd)
{
    uint8_t sped;
    uint8_t option;

    sped = (uint8_t)(((uint8_t)(cfg->parity & 0x03U) << 6)
           | ((uint8_t)(cfg->uart_baud & 0x07U) << 3)
           | ((uint8_t)(cfg->air_rate & 0x07U)));

    option = (uint8_t)(((cfg->fixed_mode ? 1U : 0U) << 7)
             | ((cfg->io_push_pull ? 1U : 0U) << 6)
             | ((cfg->wakeup_time & 0x07U) << 3)
             | ((cfg->fec_enable ? 1U : 0U) << 2)
             | ((uint8_t)(cfg->tx_power & 0x03U)));

    raw[0] = save_cmd;
    raw[1] = (uint8_t)((cfg->address >> 8) & 0xFFU);
    raw[2] = (uint8_t)(cfg->address & 0xFFU);
    raw[3] = sped;
    raw[4] = cfg->channel;
    raw[5] = option;
}

static HAL_StatusTypeDef WH102_LoRa_ReadRawConfig(uint8_t raw[6])
{
    uint8_t cmd[3] = {0xC1, 0xC1, 0xC1};
    HAL_StatusTypeDef ret;

    ret = WH102_LoRa_ReconfigUart(WH102_LORA_CFG_BAUDRATE);
    if (ret != HAL_OK)
    {
        return ret;
    }

    ret = WH102_LoRa_SetMode(WH102_MODE_SLEEP);
    if (ret != HAL_OK)
    {
        return ret;
    }

    ret = HAL_UART_Transmit(&WH102_LORA_UART_HANDLE, cmd, sizeof(cmd), 100U);
    if (ret != HAL_OK)
    {
        (void)WH102_LoRa_SetMode(WH102_MODE_NORMAL);
        return ret;
    }

    ret = WH102_LoRa_ReadExact(raw, 6U, 100U);
    if (ret != HAL_OK)
    {
        (void)WH102_LoRa_SetMode(WH102_MODE_NORMAL);
        return ret;
    }

    ret = WH102_LoRa_SetMode(WH102_MODE_NORMAL);
    if (ret != HAL_OK)
    {
        return ret;
    }

    /* 读完配置后，把 MCU 串口切回读出来的正常工作波特率 */
    {
        WH102_LoRaConfig_t cfg;
        WH102_LoRa_ParseRawConfig(raw, &cfg);
        (void)WH102_LoRa_ReconfigUart(WH102_LoRa_BaudCodeToValue(cfg.uart_baud));
    }

    return HAL_OK;
}

static void WH102_LoRa_ParseRawConfig(const uint8_t raw[6], WH102_LoRaConfig_t *cfg)
{
    if ((raw == NULL) || (cfg == NULL))
    {
        return;
    }

    cfg->address      = (uint16_t)(((uint16_t)raw[1] << 8) | raw[2]);
    cfg->parity       = (WH102_LoRaParity_t)((raw[3] >> 6) & 0x03U);
    cfg->uart_baud    = (WH102_LoRaUartBaud_t)((raw[3] >> 3) & 0x07U);
    cfg->air_rate     = (WH102_LoRaAirRate_t)(raw[3] & 0x07U);
    cfg->channel      = raw[4];
    cfg->fixed_mode   = (raw[5] >> 7) & 0x01U;
    cfg->io_push_pull = (raw[5] >> 6) & 0x01U;
    cfg->wakeup_time  = (raw[5] >> 3) & 0x07U;
    cfg->fec_enable   = (raw[5] >> 2) & 0x01U;
    cfg->tx_power     = (WH102_LoRaTxPower_t)(raw[5] & 0x03U);
}

static HAL_StatusTypeDef WH102_LoRa_ReadExact(uint8_t *buf, uint16_t len, uint32_t timeout_ms)
{
    if ((buf == NULL) || (len == 0U))
    {
        return HAL_ERROR;
    }

    return HAL_UART_Receive(&WH102_LORA_UART_HANDLE, buf, len, timeout_ms);
}
