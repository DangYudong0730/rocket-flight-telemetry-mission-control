/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : GY-91 SPI test example
  ******************************************************************************
  */
/* USER CODE END Header */
#include "main.h"
#include "spi.h"
#include "usart.h"
#include "gpio.h"

/* USER CODE BEGIN Includes */
#include "gy91_spi.h"
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* USER CODE BEGIN PV */
GY91_IMU_t imu = {0};
GY91_BARO_t baro = {0};
char txbuf[256];
/* USER CODE END PV */

void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void UART3_SendString(const char *str);
/* USER CODE END PFP */

int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_SPI1_Init();
  MX_USART3_UART_Init();

  HAL_Delay(200);

  if (GY91_Init(&hspi1) == HAL_OK)
  {
      UART3_SendString("GY91 INIT OK\r\n");
  }
  else
  {
      snprintf(txbuf, sizeof(txbuf),
               "GY91 INIT FAIL STEP:%d WHO:0x%02X BARO_ID:0x%02X\r\n",
               GY91_GetInitStep(), GY91_GetWhoAmI(), GY91_GetBaroId());
      UART3_SendString(txbuf);
  }

  snprintf(txbuf, sizeof(txbuf),
           "MAG_ONLINE:%d BARO_ONLINE:%d WHO:0x%02X BARO_ID:0x%02X\r\n",
           GY91_IsMagOnline(),
           GY91_IsBaroOnline(),
           GY91_GetWhoAmI(),
           GY91_GetBaroId());
  UART3_SendString(txbuf);

  while (1)
  {
      if (GY91_UpdateIMU(&imu) == HAL_OK)
      {
          if (GY91_ReadBaro(&baro) == HAL_OK)
          {
              snprintf(txbuf, sizeof(txbuf),
                       "ROLL:%.2f,PITCH:%.2f,YAW:%.2f,"
                       "TEMP:%.2f,PRESS:%.2f,ALT:%.2f,"
                       "MAG_VALID:%d,CAL:%d\r\n",
                       imu.roll, imu.pitch, imu.yaw,
                       baro.temperature_c,
                       baro.pressure_hpa,
                       baro.relative_altitude_m,
                       imu.mag_valid,
                       imu.mag_calibrated);
          }
          else
          {
              snprintf(txbuf, sizeof(txbuf),
                       "ROLL:%.2f,PITCH:%.2f,YAW:%.2f,"
                       "BARO_FAIL,"
                       "MAG_VALID:%d,CAL:%d BARO_ID:0x%02X\r\n",
                       imu.roll, imu.pitch, imu.yaw,
                       imu.mag_valid,
                       imu.mag_calibrated,
                       GY91_GetBaroId());
          }

          UART3_SendString(txbuf);
      }
      else
      {
          UART3_SendString("GY91 UPDATE FAIL\r\n");
      }

      HAL_Delay(100);
  }
}

static void UART3_SendString(const char *str)
{
    HAL_UART_Transmit(&huart3, (uint8_t *)str, strlen(str), 1000);
}
