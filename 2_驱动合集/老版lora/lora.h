/*
 * lora.h
 *
 *  Created on: Apr 16, 2026
 *      Author: ZCZ
 */

#ifndef INC_LORA_H_
#define INC_LORA_H_

#include "main.h" // 包含了HAL库和其他基本数据类型


void LORA_Init(UART_HandleTypeDef *huart, uint8_t channel, uint16_t address);
#endif /* INC_LORA_H_ */
