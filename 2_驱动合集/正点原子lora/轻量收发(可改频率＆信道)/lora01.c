#include "lora01.h"
#include <stdio.h>
#include <string.h>

static UART_HandleTypeDef *g_lora_huart = NULL;
static uint8_t g_rx_byte = 0;

static uint8_t g_rx_buf[LORA01_RX_BUF_SIZE];
static volatile uint16_t g_rx_len = 0;
static volatile uint8_t g_frame_ready = 0;
static volatile uint32_t g_last_rx_tick = 0;

/* ===================== 内部函数 ===================== */

static uint32_t LORA01_UartEnumToValue(LORA01_UartRate_t rate)
{
    switch (rate)
    {
        case LORA01_UARTRATE_1200:   return 1200;
        case LORA01_UARTRATE_2400:   return 2400;
        case LORA01_UARTRATE_4800:   return 4800;
        case LORA01_UARTRATE_9600:   return 9600;
        case LORA01_UARTRATE_19200:  return 19200;
        case LORA01_UARTRATE_38400:  return 38400;
        case LORA01_UARTRATE_57600:  return 57600;
        case LORA01_UARTRATE_115200: return 115200;
        default: return 115200;
    }
}

static LORA01_Status_t LORA01_SendRaw(const uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
    if ((g_lora_huart == NULL) || (data == NULL) || (len == 0))
    {
        return LORA01_INVALID_PARAM;
    }

    if (HAL_UART_Transmit(g_lora_huart, (uint8_t *)data, len, timeout_ms) == HAL_OK)
    {
        return LORA01_OK;
    }

    return LORA01_ERROR;
}

static LORA01_Status_t LORA01_SendCmdLine(const char *cmd, uint32_t timeout_ms)
{
    char tx_buf[80];

    if (cmd == NULL)
    {
        return LORA01_INVALID_PARAM;
    }

    snprintf(tx_buf, sizeof(tx_buf), "%s\r\n", cmd);
    return LORA01_SendRaw((uint8_t *)tx_buf, (uint16_t)strlen(tx_buf), timeout_ms);
}

/* ===================== GPIO / 初始化 ===================== */

void LORA01_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* MD0 -> PA0 输出 */
    GPIO_InitStruct.Pin = LORA01_MD0_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_PULLDOWN;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(LORA01_MD0_GPIO_Port, &GPIO_InitStruct);

    /* AUX -> PA1 输入 */
    GPIO_InitStruct.Pin = LORA01_AUX_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(LORA01_AUX_GPIO_Port, &GPIO_InitStruct);

    /* 上电默认先进入通信模式 */
    HAL_GPIO_WritePin(LORA01_MD0_GPIO_Port, LORA01_MD0_Pin, GPIO_PIN_RESET);
}

void LORA01_DefaultConfig(LORA01_Config_t *cfg)
{
    if (cfg == NULL)
    {
        return;
    }

    cfg->addr        = 0x0001;
    cfg->channel     = LORA01_DEFAULT_CHANNEL;   /* 433MHz -> 23 */
    cfg->air_rate    = LORA01_WLRATE_19K2;
    cfg->tx_power    = LORA01_TPOWER_20DBM;
    cfg->work_mode   = LORA01_WORKMODE_NORMAL;
    cfg->tx_mode     = LORA01_TMODE_TRANSPARENT;
    cfg->uart_rate   = LORA01_UARTRATE_115200;
    cfg->uart_parity = LORA01_UARTPARI_NONE;
}

LORA01_Status_t LORA01_Init(UART_HandleTypeDef *huart)
{
    if (huart == NULL)
    {
        return LORA01_INVALID_PARAM;
    }

    g_lora_huart = huart;
    LORA01_ClearRx();
    LORA01_StartReceiveIT();

    return LORA01_OK;
}

/* ===================== 模式控制 ===================== */

void LORA01_EnterConfigMode(void)
{
    HAL_GPIO_WritePin(LORA01_MD0_GPIO_Port, LORA01_MD0_Pin, GPIO_PIN_SET);
    HAL_Delay(50);
}

void LORA01_ExitConfigMode(void)
{
    HAL_GPIO_WritePin(LORA01_MD0_GPIO_Port, LORA01_MD0_Pin, GPIO_PIN_RESET);
    HAL_Delay(50);
}

uint8_t LORA01_IsBusy(void)
{
    /* 按正点原子这类模块例程习惯：AUX=1 代表忙，AUX=0 代表空闲 */
    return (HAL_GPIO_ReadPin(LORA01_AUX_GPIO_Port, LORA01_AUX_Pin) == GPIO_PIN_SET) ? 1 : 0;
}

LORA01_Status_t LORA01_WaitIdle(uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();

    while (LORA01_IsBusy())
    {
        if ((HAL_GetTick() - start) >= timeout_ms)
        {
            return LORA01_TIMEOUT;
        }
    }

    return LORA01_OK;
}

/* ===================== 接收缓冲 ===================== */

void LORA01_ClearRx(void)
{
    __disable_irq();
    memset(g_rx_buf, 0, sizeof(g_rx_buf));
    g_rx_len = 0;
    g_frame_ready = 0;
    g_last_rx_tick = 0;
    __enable_irq();
}

void LORA01_StartReceiveIT(void)
{
    if (g_lora_huart != NULL)
    {
        HAL_UART_Receive_IT(g_lora_huart, &g_rx_byte, 1);
    }
}

void LORA01_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if ((g_lora_huart == NULL) || (huart != g_lora_huart))
    {
        return;
    }

    if (g_rx_len < (LORA01_RX_BUF_SIZE - 1))
    {
        g_rx_buf[g_rx_len++] = g_rx_byte;
    }
    else
    {
        /* 溢出时从头覆盖，避免卡死 */
        g_rx_len = 0;
        g_rx_buf[g_rx_len++] = g_rx_byte;
    }

    g_last_rx_tick = HAL_GetTick();
    g_frame_ready = 0;

    HAL_UART_Receive_IT(g_lora_huart, &g_rx_byte, 1);
}

void LORA01_Poll(void)
{
    if ((g_rx_len > 0) && (g_frame_ready == 0))
    {
        if ((HAL_GetTick() - g_last_rx_tick) >= LORA01_FRAME_GAP_MS)
        {
            if (g_rx_len < LORA01_RX_BUF_SIZE)
            {
                g_rx_buf[g_rx_len] = '\0';
            }
            g_frame_ready = 1;
        }
    }
}

uint8_t LORA01_FrameAvailable(void)
{
    LORA01_Poll();
    return g_frame_ready;
}

uint16_t LORA01_ReadFrame(uint8_t *dst, uint16_t max_len)
{
    uint16_t copy_len = 0;

    LORA01_Poll();

    if ((dst == NULL) || (max_len == 0) || (g_frame_ready == 0))
    {
        return 0;
    }

    copy_len = (g_rx_len < max_len) ? g_rx_len : max_len;
    memcpy(dst, g_rx_buf, copy_len);

    LORA01_ClearRx();
    LORA01_StartReceiveIT();

    return copy_len;
}

/* ===================== AT 配置 ===================== */

LORA01_Status_t LORA01_SendAT(const char *cmd, const char *ack, uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();

    if (cmd == NULL)
    {
        return LORA01_INVALID_PARAM;
    }

    LORA01_ClearRx();
    LORA01_StartReceiveIT();

    if (LORA01_SendCmdLine(cmd, timeout_ms) != LORA01_OK)
    {
        return LORA01_ERROR;
    }

    if ((ack == NULL) || (ack[0] == '\0'))
    {
        return LORA01_OK;
    }

    while ((HAL_GetTick() - start) < timeout_ms)
    {
        LORA01_Poll();

        if (g_frame_ready)
        {
            if (strstr((char *)g_rx_buf, ack) != NULL)
            {
                return LORA01_OK;
            }
            else
            {
                LORA01_ClearRx();
                LORA01_StartReceiveIT();
            }
        }
    }

    return LORA01_TIMEOUT;
}

LORA01_Status_t LORA01_SetAddress(uint16_t addr)
{
    char cmd[32];
    snprintf(cmd, sizeof(cmd), "AT+ADDR=%02X,%02X",
             (uint8_t)((addr >> 8) & 0xFF),
             (uint8_t)(addr & 0xFF));
    return LORA01_SendAT(cmd, "OK", 500);
}

LORA01_Status_t LORA01_SetChannelAndAirRate(uint8_t channel, LORA01_WlRate_t air_rate)
{
    char cmd[32];

    if (channel > 31)
    {
        return LORA01_INVALID_PARAM;
    }

    /* 这里沿用官方例程写法：AT+WLRATE=信道,空中速率 */
    snprintf(cmd, sizeof(cmd), "AT+WLRATE=%u,%u", channel, (uint8_t)air_rate);
    return LORA01_SendAT(cmd, "OK", 500);
}

LORA01_Status_t LORA01_SetFreqMHz(uint16_t freq_mhz, LORA01_WlRate_t air_rate)
{
    if ((freq_mhz < LORA01_FREQ_MIN_MHZ) || (freq_mhz > LORA01_FREQ_MAX_MHZ))
    {
        return LORA01_INVALID_PARAM;
    }

    return LORA01_SetChannelAndAirRate(LORA01_FREQ_TO_CHANNEL(freq_mhz), air_rate);
}

LORA01_Status_t LORA01_SetPower(LORA01_TPower_t power)
{
    char cmd[24];
    snprintf(cmd, sizeof(cmd), "AT+TPOWER=%u", (uint8_t)power);
    return LORA01_SendAT(cmd, "OK", 500);
}

LORA01_Status_t LORA01_SetWorkMode(LORA01_WorkMode_t mode)
{
    char cmd[24];
    snprintf(cmd, sizeof(cmd), "AT+CWMODE=%u", (uint8_t)mode);
    return LORA01_SendAT(cmd, "OK", 500);
}

LORA01_Status_t LORA01_SetTxMode(LORA01_TMode_t mode)
{
    char cmd[24];
    snprintf(cmd, sizeof(cmd), "AT+TMODE=%u", (uint8_t)mode);
    return LORA01_SendAT(cmd, "OK", 500);
}

LORA01_Status_t LORA01_SetUart(LORA01_UartRate_t rate, LORA01_UartParity_t parity)
{
    char cmd[32];
    snprintf(cmd, sizeof(cmd), "AT+UART=%u,%u", (uint8_t)rate, (uint8_t)parity);
    return LORA01_SendAT(cmd, "OK", 500);
}

LORA01_Status_t LORA01_SaveConfig(void)
{
    return LORA01_SendAT("AT+FLASH=1", "OK", 500);
}

LORA01_Status_t LORA01_ApplyConfig(const LORA01_Config_t *cfg)
{
    LORA01_Status_t ret;
    uint32_t new_baud;

    if (cfg == NULL)
    {
        return LORA01_INVALID_PARAM;
    }

    if (cfg->channel > 31)
    {
        return LORA01_INVALID_PARAM;
    }

    /* 进入配置模式 */
    LORA01_EnterConfigMode();
    HAL_Delay(50);

    /* 试 AT */
    ret = LORA01_SendAT("AT", "OK", 500);
    if (ret != LORA01_OK) return ret;

    /* 关闭回显 */
    ret = LORA01_SendAT("ATE0", "OK", 500);
    if (ret != LORA01_OK) return ret;

    ret = LORA01_SetAddress(cfg->addr);
    if (ret != LORA01_OK) return ret;

    ret = LORA01_SetPower(cfg->tx_power);
    if (ret != LORA01_OK) return ret;

    ret = LORA01_SetWorkMode(cfg->work_mode);
    if (ret != LORA01_OK) return ret;

    ret = LORA01_SetTxMode(cfg->tx_mode);
    if (ret != LORA01_OK) return ret;

    ret = LORA01_SetChannelAndAirRate(cfg->channel, cfg->air_rate);
    if (ret != LORA01_OK) return ret;

    ret = LORA01_SetUart(cfg->uart_rate, cfg->uart_parity);
    if (ret != LORA01_OK) return ret;

    ret = LORA01_SaveConfig();
    if (ret != LORA01_OK) return ret;

    /* 退出配置模式 */
    LORA01_ExitConfigMode();
    HAL_Delay(100);

    /* 如果你改了串口波特率，这里同步改 MCU 的 USART2 */
    new_baud = LORA01_UartEnumToValue(cfg->uart_rate);
    if (g_lora_huart->Init.BaudRate != new_baud)
    {
        g_lora_huart->Init.BaudRate = new_baud;
        HAL_UART_DeInit(g_lora_huart);
        HAL_UART_Init(g_lora_huart);
    }

    LORA01_ClearRx();
    LORA01_StartReceiveIT();

    return LORA01_OK;
}

/* ===================== 透明传输 ===================== */

LORA01_Status_t LORA01_SendBytes(const uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
    if ((data == NULL) || (len == 0))
    {
        return LORA01_INVALID_PARAM;
    }

    /* 等模块空闲再发 */
    if (LORA01_WaitIdle(timeout_ms) != LORA01_OK)
    {
        return LORA01_BUSY;
    }

    return LORA01_SendRaw(data, len, timeout_ms);
}

LORA01_Status_t LORA01_SendString(const char *str, uint32_t timeout_ms)
{
    if (str == NULL)
    {
        return LORA01_INVALID_PARAM;
    }

    return LORA01_SendBytes((const uint8_t *)str, (uint16_t)strlen(str), timeout_ms);
}
