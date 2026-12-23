/*
 * gy91_spi.h
 *
 *  Fixed and packaged test version for STM32F103 + GY-91 (SPI1)
 */

#ifndef __GY91_SPI_H
#define __GY91_SPI_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/* IMU数据 */
typedef struct
{
    float ax_g;
    float ay_g;
    float az_g;

    float gx_dps;
    float gy_dps;
    float gz_dps;

    float mx_uT;
    float my_uT;
    float mz_uT;

    float roll;
    float pitch;
    float yaw;

    uint8_t mag_valid;
    uint8_t mag_calibrated;
} GY91_IMU_t;

/* 气压数据 */
typedef struct
{
    float temperature_c;
    float pressure_pa;
    float pressure_hpa;

    float absolute_altitude_m;   /* 相对标准海平面的估算高度 */
    float relative_altitude_m;   /* 开机自动归零后的相对高度 */
} GY91_BARO_t;

/* 初始化：自动完成
   1) MPU9250初始化
   2) AK8963初始化（失败也不中断主流程）
   3) BMP280初始化（失败也不中断主流程）
   4) 陀螺仪零偏校准
   5) 气压零点归零（仅BMP在线时）
*/
HAL_StatusTypeDef GY91_Init(SPI_HandleTypeDef *hspi);

/* 更新姿态 */
HAL_StatusTypeDef GY91_UpdateIMU(GY91_IMU_t *imu);

/* 读取气压/温度/高度 */
HAL_StatusTypeDef GY91_ReadBaro(GY91_BARO_t *baro);

/* 手动重置当前高度为0m */
HAL_StatusTypeDef GY91_BaroZeroNow(uint16_t samples, uint16_t delay_ms);

/* 磁力计是否已经完成在线校准 */
uint8_t GY91_GetCalibDone(void);

/* 磁力计是否在线 */
uint8_t GY91_IsMagOnline(void);

/* BMP280是否在线 */
uint8_t GY91_IsBaroOnline(void);

/* 调试辅助信息 */
uint8_t GY91_GetInitStep(void);
uint8_t GY91_GetWhoAmI(void);
uint8_t GY91_GetBaroId(void);

#ifdef __cplusplus
}
#endif

#endif
