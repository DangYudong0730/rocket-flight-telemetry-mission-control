#ifndef __WH102_LORA_PORT_H__
#define __WH102_LORA_PORT_H__

#include "stm32f1xx_hal.h"

/*
 * 这份端口映射已经按你的要求预填好了：
 * USART2 : PA2(TX) / PA3(RX)
 * AUX    : PA0
 * M0     : PC13
 * M1     : PC14
 * PC15   : 预留
 *
 * 模块接线：
 * 模块 RX -> STM32 PA2(USART2_TX)
 * 模块 TX -> STM32 PA3(USART2_RX)
 * 模块 AUX -> STM32 PA0
 * 模块 M0 -> STM32 PC13
 * 模块 M1 -> STM32 PC14
 */

#ifdef __cplusplus
extern "C" {
#endif

extern UART_HandleTypeDef huart2;

#define WH102_LORA_UART_HANDLE      huart2
#define WH102_LORA_UART_PORT        USART2

#define WH102_LORA_AUX_GPIO_Port    GPIOA
#define WH102_LORA_AUX_Pin          GPIO_PIN_0

#define WH102_LORA_M0_GPIO_Port     GPIOC
#define WH102_LORA_M0_Pin           GPIO_PIN_13

#define WH102_LORA_M1_GPIO_Port     GPIOC
#define WH102_LORA_M1_Pin           GPIO_PIN_14

/* PC15 目前预留，后续你要接状态灯或模块电源控制可以再用 */
#define WH102_LORA_PC15_GPIO_Port   GPIOC
#define WH102_LORA_PC15_Pin         GPIO_PIN_15

/*
 * 配置模式下，E32/WH-L102 这一类模块通常固定使用 9600 8N1。
 * 所以驱动内部进入配置模式时会先把 USART2 切到 9600。
 */
#define WH102_LORA_CFG_BAUDRATE     9600U

/* 433MHz 段常见可用信道范围：0~31 (410MHz + CH) */
#define WH102_LORA_MAX_CHANNEL      31U

/* 模块串口缓存典型为 512 字节，驱动分块发送，避免一次塞太满。 */
#define WH102_LORA_TX_CHUNK_SIZE    200U

#ifdef __cplusplus
}
#endif

#endif /* __WH102_LORA_PORT_H__ */
