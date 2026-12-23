#ifndef __GPS_DMA_SIMPLE_H
#define __GPS_DMA_SIMPLE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/* 最新解析出的 GPS 数据 */
typedef struct
{
    char utc[11];          /* "HH:MM:SS" */
    float latitude;        /* 十进制度，例如 45.123456 */
    float longitude;       /* 十进制度，例如 126.654321 */
    float altitude;        /* 海拔，单位 m */
    uint8_t fix_valid;     /* 1=已定位，0=未定位 */
    uint8_t data_ready;    /* 1=有新数据，调用 GetData 后会清零 */
} GPS_DMA_SimpleData_t;

/*
 * 初始化 GPS 轻量模块
 * huart: 连接 GPS 模块的串口句柄，例如 &huart1
 */
void GPS_DMA_Simple_Init(UART_HandleTypeDef *huart);

/*
 * 启动 UART DMA 循环接收
 * 注意：
 * 1. 需要先在 CubeMX / CubeIDE 中给该 UART 开启 RX DMA
 * 2. DMA 模式建议设置为 Circular（循环）
 */
HAL_StatusTypeDef GPS_DMA_Simple_Start(void);

/*
 * 轮询处理 DMA 接收到的新数据
 * 建议在 while(1) 里持续调用
 */
void GPS_DMA_Simple_Poll(void);

/*
 * 获取最新解析结果
 * 成功返回 1，失败返回 0
 * 调用后 data_ready 会被清零
 */
uint8_t GPS_DMA_Simple_GetData(GPS_DMA_SimpleData_t *out);

/*
 * 查看内部实时数据，不清除 data_ready
 */
const GPS_DMA_SimpleData_t *GPS_DMA_Simple_PeekData(void);

#ifdef __cplusplus
}
#endif

#endif
