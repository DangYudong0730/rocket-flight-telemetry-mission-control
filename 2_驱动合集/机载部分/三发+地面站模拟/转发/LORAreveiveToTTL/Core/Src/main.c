/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "atk_mw1278d.h"
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define FRAME_LEN        38
#define STREAM_BUF_SIZE  256
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static atk_mw1278d_boot_cfg_t g_lora_cfg;

static uint8_t  g_stream_buf[STREAM_BUF_SIZE];
static uint16_t g_stream_len = 0;

static uint8_t  g_trip_frames[3][FRAME_LEN];
static uint8_t  g_trip_count = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static uint16_t CRC16_CCITT_FALSE(const uint8_t *data, uint16_t len);
static uint8_t  IsFrameValid(const uint8_t *frame);
static uint8_t  IsSamePacket(const uint8_t *a, const uint8_t *b);
static void     OutputFrameOnce(const uint8_t *frame);
static void     HandleOneValidFrame(const uint8_t *frame);
static void     StreamPushByte(uint8_t byte);
static void     StreamTryParse(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static uint16_t CRC16_CCITT_FALSE(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    uint16_t i, j;

    for (i = 0; i < len; i++)
    {
        crc ^= ((uint16_t)data[i] << 8);
        for (j = 0; j < 8; j++)
        {
            if (crc & 0x8000)
                crc = (crc << 1) ^ 0x1021;
            else
                crc <<= 1;
        }
    }
    return crc;
}

static uint8_t IsFrameValid(const uint8_t *frame)
{
    uint16_t crc_calc, crc_recv;

    /* 固定帧头 */
    if (frame[0] != 0x55 || frame[1] != 0xAA) return 0;

    /* 协议版本 */
    if (frame[2] != 0x01) return 0;

    /* 类型：0x01火箭，0x02载荷 */
    if (!(frame[3] == 0x01 || frame[3] == 0x02)) return 0;

    /* LEN 固定 0x1F */
    if (frame[4] != 0x1F) return 0;

    /* CRC16 对 Byte2~Byte35 做校验 */
    crc_calc = CRC16_CCITT_FALSE(&frame[2], 34);
    crc_recv = (uint16_t)frame[36] | ((uint16_t)frame[37] << 8);

    if (crc_calc != crc_recv) return 0;

    return 1;
}

static uint8_t IsSamePacket(const uint8_t *a, const uint8_t *b)
{
    /* 情况1：三次发送完全一样 */
    if (memcmp(a, b, FRAME_LEN) == 0)
    {
        return 1;
    }

    /* 情况2：发送端三次重发时，SEQ变了，CRC也跟着变了
       那就忽略 Byte5(SEQ) 和 Byte36~37(CRC)，只比较核心数据 */
    if (memcmp(&a[0], &b[0], 5) != 0) return 0;   /* Byte0~4 */
    if (memcmp(&a[6], &b[6], 30) != 0) return 0;  /* Byte6~35 */

    return 1;
}

static void OutputFrameOnce(const uint8_t *frame)
{
    /* 这里只输出一次完整38字节原始帧到USART1 */
    HAL_UART_Transmit(&huart1, (uint8_t *)frame, FRAME_LEN, 100);
}

static void HandleOneValidFrame(const uint8_t *frame)
{
    if (g_trip_count == 0)
    {
        memcpy(g_trip_frames[0], frame, FRAME_LEN);
        g_trip_count = 1;
        return;
    }

    if (IsSamePacket(g_trip_frames[0], frame))
    {
        if (g_trip_count < 3)
        {
            memcpy(g_trip_frames[g_trip_count], frame, FRAME_LEN);
            g_trip_count++;
        }

        if (g_trip_count >= 3)
        {
            /* 连续3次同一包，只输出1次 */
            OutputFrameOnce(g_trip_frames[0]);
            g_trip_count = 0;
        }
    }
    else
    {
        /* 来了新包，前一组作废，重新开始计数 */
        memcpy(g_trip_frames[0], frame, FRAME_LEN);
        g_trip_count = 1;
    }
}

static void StreamPushByte(uint8_t byte)
{
    if (g_stream_len < STREAM_BUF_SIZE)
    {
        g_stream_buf[g_stream_len++] = byte;
    }
    else
    {
        /* 缓冲区满了，整体左移一字节 */
        memmove(g_stream_buf, g_stream_buf + 1, STREAM_BUF_SIZE - 1);
        g_stream_buf[STREAM_BUF_SIZE - 1] = byte;
    }
}

static void StreamTryParse(void)
{
    uint16_t i;

    while (g_stream_len >= 2)
    {
        /* 找帧头 55 AA */
        for (i = 0; i + 1 < g_stream_len; i++)
        {
            if (g_stream_buf[i] == 0x55 && g_stream_buf[i + 1] == 0xAA)
            {
                break;
            }
        }

        /* 没找到帧头 */
        if (i + 1 >= g_stream_len)
        {
            if (g_stream_len > 1)
            {
                /* 只保留最后1字节，防止最后一个字节恰好是0x55 */
                g_stream_buf[0] = g_stream_buf[g_stream_len - 1];
                g_stream_len = 1;
            }
            return;
        }

        /* 丢弃帧头前面的垃圾数据 */
        if (i > 0)
        {
            memmove(g_stream_buf, g_stream_buf + i, g_stream_len - i);
            g_stream_len -= i;
        }

        /* 不够一帧，继续等 */
        if (g_stream_len < FRAME_LEN)
        {
            return;
        }

        /* 现在 g_stream_buf[0..37] 就是一帧候选 */
        if (IsFrameValid(g_stream_buf))
        {
            HandleOneValidFrame(g_stream_buf);

            /* 移除这一帧 */
            memmove(g_stream_buf, g_stream_buf + FRAME_LEN, g_stream_len - FRAME_LEN);
            g_stream_len -= FRAME_LEN;
        }
        else
        {
            /* 这不是有效帧，丢掉第1字节继续找 */
            memmove(g_stream_buf, g_stream_buf + 1, g_stream_len - 1);
            g_stream_len--;
        }
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    atk_mw1278d_rx_cplt_callback(huart);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_Delay(200);

  /* 1. 绑定 LoRa 串口和调试串口 */
  atk_mw1278d_bind_lora_uart(&huart2);
  atk_mw1278d_bind_debug_uart(&huart1);

  /* 2. 先装默认配置 */
  atk_mw1278d_boot_cfg_default(&g_lora_cfg);

  /* 3. 改成你要的参数 */
  g_lora_cfg.addr = 0x1920;                              // 设备地址
  g_lora_cfg.channel = 23;                              // 信道 0~83
  g_lora_cfg.wlrate = ATK_MW1278D_WLRATE_19K2;          // 空中速率
  g_lora_cfg.tpower = ATK_MW1278D_TPOWER_20DBM;         // 发射功率
  g_lora_cfg.uart_baud = ATK_MW1278D_UARTRATE_115200BPS;// 模块串口波特率

  /* 4. 上电自动配置 LoRa */
  atk_mw1278d_boot_auto_config(&g_lora_cfg);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  while (1)
	  {
	      uint8_t rx_byte;

	      if (HAL_UART_Receive(&huart2, &rx_byte, 1, 10) == HAL_OK)
	      {
	          StreamPushByte(rx_byte);
	          StreamTryParse();
	      }
	  }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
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
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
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
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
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
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_RESET);

  /*Configure GPIO pin : PA0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PA1 */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
