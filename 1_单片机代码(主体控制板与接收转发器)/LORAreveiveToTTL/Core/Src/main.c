/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : LoRa receiver to TTL forwarder for STM32F103C8T6
  *
  * Function:
  *   LoRa module  -> USART2 PA2/PA3
  *   PC USB-TTL   -> USART1 PA9/PA10
  *
  * Wiring:
  *   LoRa TXD  -> PA3  USART2_RX
  *   LoRa RXD  -> PA2  USART2_TX
  *   LoRa GND  -> GND
  *
  *   USB-TTL RX -> PA9  USART1_TX
  *   USB-TTL TX -> PA10 USART1_RX
  *   USB-TTL GND -> GND
  *
  * LoRa parameters:
  *   Address : 0x1920
  *   Channel : 19
  *   Freq    : 429 MHz
  *   AirRate : 19.2K
  *   UART    : 115200 8N1
  *   Mode    : Transparent transmission
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"

/* USER CODE BEGIN Includes */
#include "atk_mw1278d.h"
#include <string.h>
#include <stdint.h>
/* USER CODE END Includes */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static atk_mw1278d_boot_cfg_t g_lora_cfg;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
void Error_Handler(void);

/* USER CODE BEGIN PFP */
static void PC_Print(const char *s);
static void LoRa_Config(void);
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */

static void PC_Print(const char *s)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), 100);
}

static void LoRa_Config(void)
{
    uint8_t ret;

    /*
     * 绑定：
     * huart2 = LoRa 模块串口
     * huart1 = 电脑调试串口
     */
    atk_mw1278d_bind_lora_uart(&huart2);
    atk_mw1278d_bind_debug_uart(&huart1);

    /*
     * 装默认配置，只调用一次
     */
    atk_mw1278d_boot_cfg_default(&g_lora_cfg);

    /*
     * 这里必须和机载发射端一致
     */
    g_lora_cfg.addr = 0x1920;
    g_lora_cfg.channel = 24;                              /* 429MHz = 410 + 19 */
    g_lora_cfg.wlrate = ATK_MW1278D_WLRATE_19K2;
    g_lora_cfg.tpower = ATK_MW1278D_TPOWER_20DBM;
    g_lora_cfg.workmode = ATK_MW1278D_WORKMODE_NORMAL;
    g_lora_cfg.tmode = ATK_MW1278D_TMODE_TT;
    g_lora_cfg.uart_baud = ATK_MW1278D_UARTRATE_115200BPS;
    g_lora_cfg.uart_parity = ATK_MW1278D_UARTPARI_NONE;
    g_lora_cfg.save_to_flash = ATK_MW1278D_ENABLE;
    g_lora_cfg.echo_enable = ATK_MW1278D_DISABLE;

    ret = atk_mw1278d_boot_auto_config(&g_lora_cfg);

    if (ret == ATK_MW1278D_EOK)
    {
        PC_Print("LORA CONFIG OK\r\n");
    }
    else
    {
        PC_Print("LORA CONFIG FAIL\r\n");
    }

    /*
     * 重要：
     * atk 驱动配置 LoRa 时可能用过中断接收。
     * 配置完成后，我们这里改成阻塞接收，所以中止一次，避免冲突。
     */
    HAL_UART_Abort(&huart2);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    /*
     * 给 atk_mw1278d 驱动使用。
     * 配置阶段可能会用到。
     */
    atk_mw1278d_rx_cplt_callback(huart);
}

/* USER CODE END 0 */

int main(void)
{
    uint8_t rx_byte;

    HAL_Init();

    SystemClock_Config();

    MX_GPIO_Init();
    MX_USART1_UART_Init();
    MX_USART2_UART_Init();

    HAL_Delay(300);

    /*
     * 第一步：先确认电脑串口能收到。
     * 你最早能收到 LORAready，所以这里保留一个明确的开机提示。
     */
    PC_Print("LORA READY\r\n");

    HAL_Delay(300);

    /*
     * 第二步：配置 LoRa
     */
    LoRa_Config();

    PC_Print("RX RAW START\r\n");

    /*
     * 第三步：LoRa 收到什么，直接从 USART1 发给电脑
     *
     * 电脑串口助手：
     *   波特率 115200
     *   建议打开 HEX 显示
     *
     * 正常收到机载端数据时，应该能看到：
     *   55 AA 01 01 1F ...
     */
    while (1)
    {
        if (HAL_UART_Receive(&huart2, &rx_byte, 1, 10) == HAL_OK)
        {
            HAL_UART_Transmit(&huart1, &rx_byte, 1, 100);
        }
    }
}

/**
  * @brief System Clock Configuration
  * @retval None
  *
  * 使用 HSI 8MHz，避免外部晶振没焊或不起振导致程序卡死。
  */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK |
                                  RCC_CLOCKTYPE_SYSCLK |
                                  RCC_CLOCKTYPE_PCLK1 |
                                  RCC_CLOCKTYPE_PCLK2;

    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
    {
        Error_Handler();
    }
}

/**
  * @brief USART1 Initialization Function
  * @retval None
  *
  * USART1 用来接电脑 USB-TTL。
  * PA9  = TX
  * PA10 = RX
  */
static void MX_USART1_UART_Init(void)
{
    __HAL_RCC_USART1_CLK_ENABLE();

    huart1.Instance = USART1;
    huart1.Init.BaudRate = 115200;
    huart1.Init.WordLength = UART_WORDLENGTH_8B;
    huart1.Init.StopBits = UART_STOPBITS_1;
    huart1.Init.Parity = UART_PARITY_NONE;
    huart1.Init.Mode = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart1) != HAL_OK)
    {
        Error_Handler();
    }
}

/**
  * @brief USART2 Initialization Function
  * @retval None
  *
  * USART2 用来接 LoRa。
  * PA2 = TX
  * PA3 = RX
  */
static void MX_USART2_UART_Init(void)
{
    __HAL_RCC_USART2_CLK_ENABLE();

    huart2.Instance = USART2;
    huart2.Init.BaudRate = 115200;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart2) != HAL_OK)
    {
        Error_Handler();
    }
}

/**
  * @brief GPIO Initialization Function
  * @retval None
  *
  * 注意：
  * 这里手动配置 USART1/USART2 引脚，避免 CubeMX 没生成 MSP 引脚配置时串口没输出。
  */
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();

    /*
     * 不重映射 USART1/USART2。
     * USART1 默认：PA9/PA10
     * USART2 默认：PA2/PA3
     */

    /*
     * USART1 TX：PA9
     */
    GPIO_InitStruct.Pin = GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /*
     * USART1 RX：PA10
     */
    GPIO_InitStruct.Pin = GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /*
     * USART2 TX：PA2
     */
    GPIO_InitStruct.Pin = GPIO_PIN_2;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /*
     * USART2 RX：PA3
     */
    GPIO_InitStruct.Pin = GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /*
     * 如果你的 LoRa 有 MD0/M0 控制脚，并且接在 PA0：
     * PA0 拉低 = 正常透明传输模式。
     *
     * 如果你没接 PA0，这段也不会影响 USART1/USART2。
     */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_RESET);

    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /*
     * 如果 PA1 接的是 AUX，可以作为输入。
     * 不强制使用，只是保留。
     */
    GPIO_InitStruct.Pin = GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

void Error_Handler(void)
{
    __disable_irq();

    while (1)
    {
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
}
#endif
