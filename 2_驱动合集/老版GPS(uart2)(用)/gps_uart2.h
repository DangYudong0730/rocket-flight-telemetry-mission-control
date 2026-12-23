#ifndef __GPS_UART2_H
#define __GPS_UART2_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

#define GPS_LINE_MAX_LEN 128

typedef struct
{
    uint8_t valid;             // 1 = 定位有效，0 = 未定位
    uint8_t fix_quality;       // GGA定位质量，0无定位，1 GPS定位
    uint8_t satellites;        // 卫星数量

    char utc[16];              // UTC时间，格式如 123519.00

    float latitude;            // 纬度，十进制度
    float longitude;           // 经度，十进制度
    float altitude;            // 海拔，单位 m

    char ns;                   // N 或 S
    char ew;                   // E 或 W

    uint32_t last_update_ms;   // 最近一次更新的系统时间 HAL_GetTick()
    char last_line[GPS_LINE_MAX_LEN]; // 最近一条原始NMEA语句
} GPS_Data_t;


/* ================= 用户常用函数 ================= */

/**
 * @brief 初始化GPS UART2接收
 * @note  在 MX_USART2_UART_Init() 后调用
 */
void GPS_UART2_Init(void);

/**
 * @brief GPS任务函数
 * @note  放在 while(1) 里面循环调用
 */
void GPS_UART2_Task(void);

/**
 * @brief UART接收完成回调处理
 * @note  在 HAL_UART_RxCpltCallback() 里面调用
 */
void GPS_UART2_RxCpltCallback(UART_HandleTypeDef *huart);

/**
 * @brief 判断是否有新GPS数据
 */
uint8_t GPS_UART2_HasNewData(void);

/**
 * @brief 清除新数据标志
 */
void GPS_UART2_ClearNewFlag(void);

/**
 * @brief 判断当前GPS是否定位有效
 */
uint8_t GPS_UART2_IsValid(void);

/**
 * @brief 获取完整GPS数据结构体
 */
GPS_Data_t GPS_UART2_GetData(void);

/**
 * @brief 获取纬度
 */
float GPS_UART2_GetLatitude(void);

/**
 * @brief 获取经度
 */
float GPS_UART2_GetLongitude(void);

/**
 * @brief 获取海拔
 */
float GPS_UART2_GetAltitude(void);

/**
 * @brief 获取卫星数量
 */
uint8_t GPS_UART2_GetSatellites(void);

/**
 * @brief 获取UTC时间字符串
 */
const char* GPS_UART2_GetUTCString(void);

/**
 * @brief 获取最近一条原始GPS语句
 */
const char* GPS_UART2_GetLastLine(void);


#ifdef __cplusplus
}
#endif

#endif