/*
 * lora.c
 *
 *  Created on: Apr 16, 2026
 *      Author: ZCZ
 */
#include"lora.h"
#include"stdio.h"

uint8_t message[4] = {0},recieve[4] ={0};
void LORA_Init(UART_HandleTypeDef *huart, uint8_t channel, uint16_t address){
  HAL_Delay(1000);   // 确保足够空闲
  HAL_UART_Transmit(huart, (uint8_t*)"+++", 3, 200);
  HAL_UART_Receive(huart, recieve, 1, 200);
  HAL_UART_Transmit(huart, (uint8_t*)"a", 1, 200);
  HAL_UART_Receive(huart, recieve, 3, 200);
  HAL_Delay(200);
  // 等待模块回复 "+OK"
  HAL_UART_Transmit(huart, (uint8_t*)"AT+WMODE=TRANS\r\n", 17, HAL_MAX_DELAY);
  HAL_Delay(100); // 简单等待模块处理，更可靠的方式是等待"OK"回复
  HAL_UART_Receive(huart, recieve, 4, 20);
  // 这里省略了接收"OK"的代码，实际项目应增加此步骤

  // 配置空中速率为10 (SPD=10)
  HAL_UART_Transmit(huart, (uint8_t*)"AT+SPD=10\r\n", 11, HAL_MAX_DELAY);
  HAL_Delay(100);
  HAL_UART_Receive(huart, recieve, 4, 20);

  // 配置信道
  char cmd_ch[10];
  sprintf(cmd_ch, "AT+CH=%hhu\r\n", address);
  HAL_UART_Transmit(huart, (uint8_t*)cmd_ch, 10, HAL_MAX_DELAY);
  HAL_Delay(100);
  HAL_UART_Receive(huart, recieve, 4, 20);

  // 配置目标地址
  char cmd_ad[15];
  sprintf(cmd_ad, "AT+ADDR=%hhu\r\n", address);
  HAL_UART_Transmit(huart, (uint8_t*)cmd_ad, 15, HAL_MAX_DELAY);
  HAL_Delay(100);
  HAL_UART_Receive(huart, recieve, 4, 20);

  // 3. 退出AT命令模式，回到透传模式
  // 发送"AT+ENTM\r\n"
  HAL_UART_Transmit(huart, (uint8_t*)"AT+ENTM\r\n", 10, HAL_MAX_DELAY);
  HAL_Delay(100);
  HAL_UART_Receive(huart, recieve, 4, 20);
}
