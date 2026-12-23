/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 使用 STM32F103C8T6 通过 USART1(TTL) 向电脑持续发送测试遥测帧
  *                   专门用于测试上位机。协议按用户提供的新版本：
  *                   Byte3  = 数据来源(0x01火箭, 0x02卫星)
  *                   Byte34 = 开伞状态(0x01未激活, 0x02激活)
  *                   Byte35 = 弹出状态(0x01未弹出, 0x02弹出)
  *                   整帧长度固定 38 Byte，CRC16/CCITT-FALSE
  ******************************************************************************
  */
/* USER CODE END Header */
#include "main.h"
#include <string.h>

UART_HandleTypeDef huart1;

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);

/* ========================= 协议与测试数据定义 ========================= */
#define PACKET_SIZE        38U
#define SOF0               0x55U
#define SOF1               0xAAU
#define VER_FIXED          0x01U
#define LEN_FIXED          0x1FU

#define SRC_ROCKET         0x01U
#define SRC_SATELLITE      0x02U

#define PARA_NOT_ACTIVE    0x01U
#define PARA_ACTIVE        0x02U

#define POPUP_NOT_DONE     0x01U
#define POPUP_DONE         0x02U

typedef struct
{
  uint8_t  src;            /* Byte3: 0x01火箭, 0x02卫星 */
  uint32_t utc_ms;         /* Byte6~9 */
  int32_t  lon_e7;         /* Byte10~13 */
  int32_t  lat_e7;         /* Byte14~17 */
  int32_t  gps_alt_mm;     /* Byte18~21 */
  int16_t  roll_cdeg;      /* Byte22~23 */
  int16_t  pitch_cdeg;     /* Byte24~25 */
  int16_t  yaw_cdeg;       /* Byte26~27 */
  int32_t  baro_alt_mm;    /* Byte28~31 */
  uint16_t head_cdeg;      /* Byte32~33 */
  uint8_t  para_state;     /* Byte34: 开伞状态 */
  uint8_t  popup_state;    /* Byte35: 弹出状态 */
} TelemetrySample;

/*
 * 这一组就是“已经生成好的数据”，单片机上电后直接循环发送给电脑：
 * 1) 火箭上升到 120m 左右抛出卫星
 * 2) 卫星下降到 100m 左右开伞
 * 3) 火箭到最高点以后开伞
 *
 * 说明：
 * - 海拔单位都用 mm
 * - 姿态单位都用 0.01 度
 * - 为了方便上位机观察，火箭帧和卫星帧交替发送
 */
static const TelemetrySample g_test_samples[] =
{
  /* 火箭上升阶段，未弹出，未开伞 */
  {SRC_ROCKET,    0, 1265432100, 456789100,     0,     150,   -80,   200,        0, 12000, PARA_NOT_ACTIVE, POPUP_NOT_DONE},
  {SRC_ROCKET,  500, 1265432100, 456789100, 30000,     220,  -120,   450,    29800, 12150, PARA_NOT_ACTIVE, POPUP_NOT_DONE},
  {SRC_ROCKET, 1000, 1265432100, 456789100, 60000,     310,  -160,   700,    59800, 12300, PARA_NOT_ACTIVE, POPUP_NOT_DONE},
  {SRC_ROCKET, 1500, 1265432100, 456789100, 90000,     420,  -200,   950,    89600, 12550, PARA_NOT_ACTIVE, POPUP_NOT_DONE},

  /* 火箭到 120m，抛出卫星 */
  {SRC_ROCKET, 2000, 1265432100, 456789100,120000,     500,  -220,  1200,   119500, 12800, PARA_NOT_ACTIVE, POPUP_DONE},

  /* 卫星刚分离，尚未开伞 */
  {SRC_SATELLITE, 2200, 1265432400, 456789400,118000,   -300,   180,  2500,   117500, 21000, PARA_NOT_ACTIVE, POPUP_DONE},
  {SRC_SATELLITE, 2600, 1265432700, 456789700,110000,   -450,   260,  3800,   109400, 23500, PARA_NOT_ACTIVE, POPUP_DONE},

  /* 卫星下降到 100m，开伞 */
  {SRC_SATELLITE, 3000, 1265433000, 456790000,100000,   -600,   300,  5000,    99500, 26000, PARA_ACTIVE,     POPUP_DONE},
  {SRC_SATELLITE, 3600, 1265433400, 456790300, 92000,   -220,   120,  6200,    91800, 28000, PARA_ACTIVE,     POPUP_DONE},
  {SRC_SATELLITE, 4200, 1265433800, 456790600, 85000,    -80,    60,  7400,    84800, 30000, PARA_ACTIVE,     POPUP_DONE},

  /* 火箭继续上升到最高点，仍未开伞 */
  {SRC_ROCKET, 2500, 1265432100, 456789100,145000,     560,  -180,  1500,   144600, 13100, PARA_NOT_ACTIVE, POPUP_DONE},
  {SRC_ROCKET, 3000, 1265432100, 456789100,160000,     620,  -120,  1800,   159500, 13400, PARA_NOT_ACTIVE, POPUP_DONE},

  /* 火箭过最高点后开伞下降 */
  {SRC_ROCKET, 3600, 1265432100, 456789100,150000,     180,    50,  2200,   149300, 13650, PARA_ACTIVE,     POPUP_DONE},
  {SRC_ROCKET, 4300, 1265432100, 456789100,130000,      90,    30,  2600,   129400, 13900, PARA_ACTIVE,     POPUP_DONE},
  {SRC_ROCKET, 5000, 1265432100, 456789100,105000,      40,    10,  3000,   104500, 14200, PARA_ACTIVE,     POPUP_DONE},

  /* 卫星继续在伞下缓慢下降 */
  {SRC_SATELLITE, 5000, 1265434200, 456790900, 76000,    -30,    25,  8200,    75600, 31800, PARA_ACTIVE, POPUP_DONE},
  {SRC_SATELLITE, 5800, 1265434600, 456791100, 68000,    -15,    10,  8600,    67600, 33000, PARA_ACTIVE, POPUP_DONE}
};

#define TEST_SAMPLE_COUNT  ((uint16_t)(sizeof(g_test_samples) / sizeof(g_test_samples[0])))

/* ========================= 小工具函数 ========================= */
static void PutU16LE(uint8_t *p, uint16_t v)
{
  p[0] = (uint8_t)(v & 0xFFU);
  p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static void PutI16LE(uint8_t *p, int16_t v)
{
  uint16_t uv = (uint16_t)v;
  p[0] = (uint8_t)(uv & 0xFFU);
  p[1] = (uint8_t)((uv >> 8) & 0xFFU);
}

static void PutU32LE(uint8_t *p, uint32_t v)
{
  p[0] = (uint8_t)(v & 0xFFU);
  p[1] = (uint8_t)((v >> 8) & 0xFFU);
  p[2] = (uint8_t)((v >> 16) & 0xFFU);
  p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static void PutI32LE(uint8_t *p, int32_t v)
{
  uint32_t uv = (uint32_t)v;
  p[0] = (uint8_t)(uv & 0xFFU);
  p[1] = (uint8_t)((uv >> 8) & 0xFFU);
  p[2] = (uint8_t)((uv >> 16) & 0xFFU);
  p[3] = (uint8_t)((uv >> 24) & 0xFFU);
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
      if ((crc & 0x8000U) != 0U)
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

static void BuildTelemetryPacket(uint8_t seq, const TelemetrySample *s, uint8_t *out_packet)
{
  uint16_t crc;

  out_packet[0] = SOF0;
  out_packet[1] = SOF1;
  out_packet[2] = VER_FIXED;
  out_packet[3] = s->src;
  out_packet[4] = LEN_FIXED;
  out_packet[5] = seq;

  PutU32LE(&out_packet[6],  s->utc_ms);
  PutI32LE(&out_packet[10], s->lon_e7);
  PutI32LE(&out_packet[14], s->lat_e7);
  PutI32LE(&out_packet[18], s->gps_alt_mm);
  PutI16LE(&out_packet[22], s->roll_cdeg);
  PutI16LE(&out_packet[24], s->pitch_cdeg);
  PutI16LE(&out_packet[26], s->yaw_cdeg);
  PutI32LE(&out_packet[28], s->baro_alt_mm);
  PutU16LE(&out_packet[32], s->head_cdeg);
  out_packet[34] = s->para_state;
  out_packet[35] = s->popup_state;

  crc = CRC16_CCITT_FALSE(&out_packet[2], 34U); /* Byte2 ~ Byte35 */
  PutU16LE(&out_packet[36], crc);
}

static void SendOnePacket(const uint8_t *packet)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)packet, PACKET_SIZE, 1000);
}

static void SendTestStreamForever(void)
{
  uint8_t packet[PACKET_SIZE];
  uint8_t seq = 0;
  uint16_t i;

  while (1)
  {
    for (i = 0; i < TEST_SAMPLE_COUNT; i++)
    {
      BuildTelemetryPacket(seq, &g_test_samples[i], packet);
      SendOnePacket(packet);
      seq++;

      /* 指示灯闪烁，证明程序在跑；没有板载 LED 也不影响发送 */
      HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);

      /* 给上位机留一点刷新时间 */
      HAL_Delay(150);
    }

    /* 每轮发完稍停一下，然后重新循环 */
    HAL_Delay(600);
  }
}

/* ========================= 主函数 ========================= */
int main(void)
{
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_USART1_UART_Init();

  /* 上电后直接开始通过 TTL 串口发送测试帧 */
  SendTestStreamForever();

  while (1)
  {
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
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
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);

  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
}

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    HAL_Delay(80);
  }
}

#ifdef  USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file;
  (void)line;
}
#endif /* USE_FULL_ASSERT */
