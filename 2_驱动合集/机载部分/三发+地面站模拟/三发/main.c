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
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define TELEMETRY_FRAME_LEN      38U
#define TELEMETRY_TYPE_ROCKET    0x01U
#define TELEMETRY_LEN_FIELD      0x1FU
#define TELEMETRY_SEND_INTERVAL_MS  200U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */
static atk_mw1278d_boot_cfg_t g_lora_cfg;
static uint8_t g_boot_ret = 0;

static uint8_t  g_frame_buf[TELEMETRY_FRAME_LEN];
static uint8_t  g_frame_repeat_left = 0;
static uint8_t  g_frame_seq = 0;
static uint32_t g_prng_state = 0x12345678UL;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART3_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    atk_mw1278d_uart_rx_cplt_callback(huart);
}

static void DBG_Print(const char *fmt, ...)
{
    char buf[256];
    va_list ap;
    int len;

    va_start(ap, fmt);
    len = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    if (len > 0)
    {
        if (len > (int)sizeof(buf))
        {
            len = sizeof(buf);
        }
        HAL_UART_Transmit(&huart3, (uint8_t *)buf, len, 1000);
    }
}

static uint8_t LORA_AUX_Read(void)
{
    return (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_12) == GPIO_PIN_SET) ? 1U : 0U;
}

static void LORA_PrintConfig(void)
{
    DBG_Print("CFG addr=0x%04X channel=%d wlrate=%d tpower=%d uart=%d\r\n",
              g_lora_cfg.addr,
              g_lora_cfg.channel,
              g_lora_cfg.wlrate,
              g_lora_cfg.tpower,
              g_lora_cfg.uart_baud);
}

static void LORA_PrintBanner(void)
{
    DBG_Print("\r\n==============================\r\n");
    DBG_Print("LORA RANDOM PACKET TX\r\n");
    DBG_Print("USART1=LoRa(PA9/PA10)\r\n");
    DBG_Print("USART3=Debug(PB10/PB11)\r\n");
    DBG_Print("MD0=PA11 AUX=PA12\r\n");
    DBG_Print("==============================\r\n");
}

static uint8_t LORA_WaitAuxLow(uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();

    while ((HAL_GetTick() - start) < timeout_ms)
    {
        if (LORA_AUX_Read() == 0U)
        {
            return 1U;
        }
    }
    return 0U;
}

static uint32_t PRNG_Next(void)
{
    g_prng_state = g_prng_state * 1664525UL + 1013904223UL;
    return g_prng_state;
}

static int32_t PRNG_RangeS32(int32_t min_v, int32_t max_v)
{
    uint32_t span;
    if (max_v <= min_v)
    {
        return min_v;
    }
    span = (uint32_t)(max_v - min_v + 1);
    return (int32_t)(min_v + (int32_t)(PRNG_Next() % span));
}

static uint32_t PRNG_RangeU32(uint32_t min_v, uint32_t max_v)
{
    uint32_t span;
    if (max_v <= min_v)
    {
        return min_v;
    }
    span = max_v - min_v + 1U;
    return min_v + (PRNG_Next() % span);
}

static void PutU16LE(uint8_t *buf, uint16_t val)
{
    buf[0] = (uint8_t)(val & 0xFFU);
    buf[1] = (uint8_t)((val >> 8) & 0xFFU);
}

static void PutS16LE(uint8_t *buf, int16_t val)
{
    PutU16LE(buf, (uint16_t)val);
}

static void PutU32LE(uint8_t *buf, uint32_t val)
{
    buf[0] = (uint8_t)(val & 0xFFU);
    buf[1] = (uint8_t)((val >> 8) & 0xFFU);
    buf[2] = (uint8_t)((val >> 16) & 0xFFU);
    buf[3] = (uint8_t)((val >> 24) & 0xFFU);
}

static void PutS32LE(uint8_t *buf, int32_t val)
{
    PutU32LE(buf, (uint32_t)val);
}

static uint16_t CRC16_CCITT_FALSE(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i;
    uint8_t j;

    for (i = 0; i < len; i++)
    {
        crc ^= (uint16_t)data[i] << 8;
        for (j = 0; j < 8; j++)
        {
            if (crc & 0x8000U)
            {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            }
            else
            {
                crc <<= 1;
            }
        }
    }
    return crc;
}

static void BuildRandomTelemetryFrame(uint8_t *frame, uint8_t seq)
{
    uint32_t utc_ms;
    int32_t lon_e7;
    int32_t lat_e7;
    int32_t gps_alt_mm;
    int16_t roll_cdeg;
    int16_t pitch_cdeg;
    int16_t yaw_cdeg;
    int32_t baro_alt_mm;
    uint16_t head_cdeg;
    uint8_t sw_state;
    uint8_t popup_state;
    uint16_t crc;

    memset(frame, 0, TELEMETRY_FRAME_LEN);

    utc_ms      = PRNG_RangeU32(0U, 86399999U);
    lon_e7      = PRNG_RangeS32(1260000000L, 1270000000L);   /* 126.0000000 ~ 127.0000000 */
    lat_e7      = PRNG_RangeS32(450000000L,  460000000L);    /* 45.0000000 ~ 46.0000000 */
    gps_alt_mm  = PRNG_RangeS32(120000L, 800000L);           /* 120m ~ 800m */
    roll_cdeg   = (int16_t)PRNG_RangeS32(-4500, 4500);       /* -45.00 ~ 45.00 deg */
    pitch_cdeg  = (int16_t)PRNG_RangeS32(-3000, 3000);       /* -30.00 ~ 30.00 deg */
    yaw_cdeg    = (int16_t)PRNG_RangeS32(-18000, 18000);     /* -180.00 ~ 180.00 deg */
    baro_alt_mm = gps_alt_mm + PRNG_RangeS32(-5000, 5000);   /* GPS 海拔附近波动 */
    head_cdeg   = (uint16_t)PRNG_RangeU32(0U, 35999U);       /* 0.00 ~ 359.99 deg */
    sw_state    = (PRNG_Next() & 0x01U) ? 0x02U : 0x01U;
    popup_state = (PRNG_Next() & 0x01U) ? 0x02U : 0x01U;

    frame[0] = 0x55U;
    frame[1] = 0xAAU;
    frame[2] = 0x01U;
    frame[3] = TELEMETRY_TYPE_ROCKET;
    frame[4] = TELEMETRY_LEN_FIELD;
    frame[5] = seq;

    PutU32LE(&frame[6], utc_ms);
    PutS32LE(&frame[10], lon_e7);
    PutS32LE(&frame[14], lat_e7);
    PutS32LE(&frame[18], gps_alt_mm);
    PutS16LE(&frame[22], roll_cdeg);
    PutS16LE(&frame[24], pitch_cdeg);
    PutS16LE(&frame[26], yaw_cdeg);
    PutS32LE(&frame[28], baro_alt_mm);
    PutU16LE(&frame[32], head_cdeg);
    frame[34] = sw_state;
    frame[35] = popup_state;

    crc = CRC16_CCITT_FALSE(&frame[2], 34U);
    PutU16LE(&frame[36], crc);
}

static void LORA_DebugSendPacket3(const uint8_t *packet, uint8_t seq, uint8_t copy_idx)
{
    DBG_Print("SEQ=%u COPY=%u AUX_BEFORE=%u\r\n", seq, copy_idx, LORA_AUX_Read());
    DBG_Print("TX[0..7]=%02X %02X %02X %02X %02X %02X %02X %02X\r\n",
              packet[0], packet[1], packet[2], packet[3],
              packet[4], packet[5], packet[6], packet[7]);

    atk_mw1278d_send_bytes(packet, TELEMETRY_FRAME_LEN);

    DBG_Print("AUX_AFTER_TX=%u\r\n", LORA_AUX_Read());
    if (LORA_WaitAuxLow(500U))
    {
        DBG_Print("AUX_DONE=%u\r\n", LORA_AUX_Read());
    }
    else
    {
        DBG_Print("AUX_WAIT_LOW_TIMEOUT\r\n");
    }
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
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_Delay(300);

  LORA_PrintBanner();

  atk_mw1278d_bind_uart(&huart1);
  atk_mw1278d_boot_cfg_default(&g_lora_cfg);

  g_lora_cfg.addr = 0x1920;
  g_lora_cfg.channel = 23;
  g_lora_cfg.wlrate = ATK_MW1278D_WLRATE_19K2;
  g_lora_cfg.tpower = ATK_MW1278D_TPOWER_20DBM;
  g_lora_cfg.uart_baud = ATK_MW1278D_UARTRATE_115200BPS;

  LORA_PrintConfig();
  DBG_Print("AUX AT POWERON=%d\r\n", LORA_AUX_Read());

  DBG_Print("BOOT AUTO CONFIG START\r\n");
  g_boot_ret = atk_mw1278d_boot_auto_config(&g_lora_cfg);
  DBG_Print("BOOT RET=%d\r\n", g_boot_ret);
  DBG_Print("AUX AFTER BOOT=%d\r\n", LORA_AUX_Read());

  g_prng_state ^= HAL_GetTick();
  g_prng_state ^= 0xA55A1234UL;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    if (g_boot_ret == ATK_MW1278D_EOK)
    {
        uint8_t copy_idx;

        if (g_frame_repeat_left == 0U)
        {
            BuildRandomTelemetryFrame(g_frame_buf, g_frame_seq);
            g_frame_repeat_left = 3U;
            DBG_Print("\r\nNEW FRAME SEQ=%u CRC=%02X%02X\r\n",
                      g_frame_seq, g_frame_buf[37], g_frame_buf[36]);
            g_frame_seq++;
        }

        copy_idx = (uint8_t)(4U - g_frame_repeat_left);
        LORA_DebugSendPacket3(g_frame_buf, g_frame_buf[5], copy_idx);
        g_frame_repeat_left--;
        HAL_Delay(TELEMETRY_SEND_INTERVAL_MS);
    }
    else
    {
        DBG_Print("BOOT FAIL, NO TX\r\n");
        HAL_Delay(1000);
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
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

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
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);

  /*Configure GPIO pin : PA11 */
  GPIO_InitStruct.Pin = GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PA12 */
  GPIO_InitStruct.Pin = GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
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
