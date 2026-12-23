/*
 * gy91_spi.c
 *
 * Fixed and packaged test version for STM32F103 + GY-91 (SPI1)
 */

#include "gy91_spi.h"
#include <math.h>
#include <string.h>

/*==========================================================
  引脚定义（按本打包版默认接线）
  PA4  = MPU9250 NCS
  PB0  = BMP280  CSB

  SPI1:
  PA5 = SCK
  PA6 = MISO
  PA7 = MOSI
==========================================================*/
#define GY91control2_GPIO_Port   GPIOA
#define GY91control2_Pin         GPIO_PIN_4

#define GY91control1_GPIO_Port   GPIOB
#define GY91control1_Pin         GPIO_PIN_0

#define RAD2DEG                  57.2957795f
#define DEG2RAD                  0.0174532925f

/*==================== MPU9250 主寄存器 ====================*/
#define MPU_REG_SMPLRT_DIV       0x19
#define MPU_REG_CONFIG           0x1A
#define MPU_REG_GYRO_CONFIG      0x1B
#define MPU_REG_ACCEL_CONFIG     0x1C
#define MPU_REG_ACCEL_CONFIG2    0x1D
#define MPU_REG_I2C_MST_CTRL     0x24
#define MPU_REG_I2C_SLV0_ADDR    0x25
#define MPU_REG_I2C_SLV0_REG     0x26
#define MPU_REG_I2C_SLV0_CTRL    0x27
#define MPU_REG_I2C_SLV4_ADDR    0x31
#define MPU_REG_I2C_SLV4_REG     0x32
#define MPU_REG_I2C_SLV4_DO      0x33
#define MPU_REG_I2C_SLV4_CTRL    0x34
#define MPU_REG_I2C_SLV4_DI      0x35
#define MPU_REG_I2C_MST_STATUS   0x36
#define MPU_REG_EXT_SENS_DATA_00 0x49
#define MPU_REG_USER_CTRL        0x6A
#define MPU_REG_PWR_MGMT_1       0x6B
#define MPU_REG_PWR_MGMT_2       0x6C
#define MPU_REG_WHO_AM_I         0x75
#define MPU_REG_ACCEL_XOUT_H     0x3B

/*==================== AK8963 寄存器 ====================*/
#define AK8963_I2C_ADDR          0x0C
#define AK8963_REG_WIA           0x00
#define AK8963_REG_ST1           0x02
#define AK8963_REG_HXL           0x03
#define AK8963_REG_ST2           0x09
#define AK8963_REG_CNTL1         0x0A
#define AK8963_REG_CNTL2         0x0B
#define AK8963_REG_ASAX          0x10

/*==================== BMP280 寄存器 ====================*/
#define BMP_REG_DIG_T1_LSB       0x88
#define BMP_REG_CHIP_ID          0xD0
#define BMP_REG_RESET            0xE0
#define BMP_REG_CTRL_MEAS        0xF4
#define BMP_REG_CONFIG           0xF5
#define BMP_REG_PRESS_MSB        0xF7

/*==================== 静态变量 ====================*/
static uint8_t s_baro_id = 0x00;
static uint8_t s_whoami = 0x00;
static SPI_HandleTypeDef *s_hspi = NULL;
static uint32_t s_last_tick = 0;
static uint8_t s_init_step = 0;

/* 在线状态 */
static uint8_t s_mag_online = 0;
static uint8_t s_bmp_online = 0;

/* 陀螺仪零偏 */
static float s_gx_off = 0.0f;
static float s_gy_off = 0.0f;
static float s_gz_off = 0.0f;

/* 气压地面零点 */
static float s_press0_hpa = 1013.25f;

/* 磁力计灵敏度调整值（Fuse ROM） */
static float s_mag_adj_x = 1.0f;
static float s_mag_adj_y = 1.0f;
static float s_mag_adj_z = 1.0f;

/* 磁力计在线校准参数 */
static float s_mag_min[3]   = { 1e9f,  1e9f,  1e9f};
static float s_mag_max[3]   = {-1e9f, -1e9f, -1e9f};
static float s_mag_bias[3]  = {0.0f, 0.0f, 0.0f};
static float s_mag_scale[3] = {1.0f, 1.0f, 1.0f};
static uint8_t s_mag_calibrated = 0;

/* BMP280 校准参数 */
typedef struct
{
    uint16_t dig_T1;
    int16_t  dig_T2;
    int16_t  dig_T3;
    uint16_t dig_P1;
    int16_t  dig_P2;
    int16_t  dig_P3;
    int16_t  dig_P4;
    int16_t  dig_P5;
    int16_t  dig_P6;
    int16_t  dig_P7;
    int16_t  dig_P8;
    int16_t  dig_P9;
} BMP280_Calib_t;

static BMP280_Calib_t s_bmp_calib;
static int32_t s_t_fine = 0;

/*==================== 片选操作 ====================*/
static void MPU_CS_L(void) { HAL_GPIO_WritePin(GY91control2_GPIO_Port, GY91control2_Pin, GPIO_PIN_RESET); }
static void MPU_CS_H(void) { HAL_GPIO_WritePin(GY91control2_GPIO_Port, GY91control2_Pin, GPIO_PIN_SET);   }

static void BMP_CS_L(void) { HAL_GPIO_WritePin(GY91control1_GPIO_Port, GY91control1_Pin, GPIO_PIN_RESET); }
static void BMP_CS_H(void) { HAL_GPIO_WritePin(GY91control1_GPIO_Port, GY91control1_Pin, GPIO_PIN_SET);   }

/*==================== SPI基础读写 ====================*/
static HAL_StatusTypeDef MPU_WriteReg(uint8_t reg, uint8_t data)
{
    HAL_StatusTypeDef ret;
    uint8_t tx[2];

    tx[0] = reg & 0x7F;
    tx[1] = data;

    MPU_CS_L();
    ret = HAL_SPI_Transmit(s_hspi, tx, 2, HAL_MAX_DELAY);
    MPU_CS_H();

    return ret;
}

static HAL_StatusTypeDef MPU_ReadRegs(uint8_t reg, uint8_t *buf, uint16_t len)
{
    HAL_StatusTypeDef ret;
    uint8_t addr = reg | 0x80;

    MPU_CS_L();
    ret = HAL_SPI_Transmit(s_hspi, &addr, 1, HAL_MAX_DELAY);
    if (ret == HAL_OK)
    {
        ret = HAL_SPI_Receive(s_hspi, buf, len, HAL_MAX_DELAY);
    }
    MPU_CS_H();

    return ret;
}

static HAL_StatusTypeDef BMP_WriteReg(uint8_t reg, uint8_t data)
{
    HAL_StatusTypeDef ret;
    uint8_t tx[2];

    tx[0] = reg & 0x7F;
    tx[1] = data;

    BMP_CS_L();
    ret = HAL_SPI_Transmit(s_hspi, tx, 2, HAL_MAX_DELAY);
    BMP_CS_H();

    return ret;
}

static HAL_StatusTypeDef BMP_ReadRegs(uint8_t reg, uint8_t *buf, uint16_t len)
{
    HAL_StatusTypeDef ret;
    uint8_t addr = reg | 0x80;

    BMP_CS_L();
    ret = HAL_SPI_Transmit(s_hspi, &addr, 1, HAL_MAX_DELAY);
    if (ret == HAL_OK)
    {
        ret = HAL_SPI_Receive(s_hspi, buf, len, HAL_MAX_DELAY);
    }
    BMP_CS_H();

    return ret;
}

static int16_t be16_to_i16(uint8_t msb, uint8_t lsb)
{
    return (int16_t)((msb << 8) | lsb);
}

static int16_t le16_to_i16(uint8_t lsb, uint8_t msb)
{
    return (int16_t)((msb << 8) | lsb);
}

static float wrap_angle_180(float a)
{
    while (a > 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

/*==================== BMP280 补偿 ====================*/
static void BMP280_ReadCalibration(void)
{
    uint8_t buf[24];

    memset(buf, 0, sizeof(buf));
    BMP_ReadRegs(BMP_REG_DIG_T1_LSB, buf, 24);

    s_bmp_calib.dig_T1 = (uint16_t)((buf[1]  << 8) | buf[0]);
    s_bmp_calib.dig_T2 = (int16_t) ((buf[3]  << 8) | buf[2]);
    s_bmp_calib.dig_T3 = (int16_t) ((buf[5]  << 8) | buf[4]);
    s_bmp_calib.dig_P1 = (uint16_t)((buf[7]  << 8) | buf[6]);
    s_bmp_calib.dig_P2 = (int16_t) ((buf[9]  << 8) | buf[8]);
    s_bmp_calib.dig_P3 = (int16_t) ((buf[11] << 8) | buf[10]);
    s_bmp_calib.dig_P4 = (int16_t) ((buf[13] << 8) | buf[12]);
    s_bmp_calib.dig_P5 = (int16_t) ((buf[15] << 8) | buf[14]);
    s_bmp_calib.dig_P6 = (int16_t) ((buf[17] << 8) | buf[16]);
    s_bmp_calib.dig_P7 = (int16_t) ((buf[19] << 8) | buf[18]);
    s_bmp_calib.dig_P8 = (int16_t) ((buf[21] << 8) | buf[20]);
    s_bmp_calib.dig_P9 = (int16_t) ((buf[23] << 8) | buf[22]);
}

static float BMP280_CompensateTemp_C(int32_t adc_T)
{
    int32_t var1, var2, T;

    var1 = ((((adc_T >> 3) - ((int32_t)s_bmp_calib.dig_T1 << 1))) *
            ((int32_t)s_bmp_calib.dig_T2)) >> 11;

    var2 = (((((adc_T >> 4) - ((int32_t)s_bmp_calib.dig_T1)) *
             ((adc_T >> 4) - ((int32_t)s_bmp_calib.dig_T1))) >> 12) *
             ((int32_t)s_bmp_calib.dig_T3)) >> 14;

    s_t_fine = var1 + var2;
    T = (s_t_fine * 5 + 128) >> 8;

    return T / 100.0f;
}

static float BMP280_CompensatePress_Pa(int32_t adc_P)
{
    int64_t var1, var2, p;

    var1 = ((int64_t)s_t_fine) - 128000;
    var2 = var1 * var1 * (int64_t)s_bmp_calib.dig_P6;
    var2 = var2 + ((var1 * (int64_t)s_bmp_calib.dig_P5) << 17);
    var2 = var2 + (((int64_t)s_bmp_calib.dig_P4) << 35);

    var1 = ((var1 * var1 * (int64_t)s_bmp_calib.dig_P3) >> 8) +
           ((var1 * (int64_t)s_bmp_calib.dig_P2) << 12);

    var1 = (((((int64_t)1) << 47) + var1) * ((int64_t)s_bmp_calib.dig_P1)) >> 33;

    if (var1 == 0) return 0.0f;

    p = 1048576 - adc_P;
    p = (((p << 31) - var2) * 3125) / var1;
    var1 = (((int64_t)s_bmp_calib.dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    var2 = (((int64_t)s_bmp_calib.dig_P8) * p) >> 19;
    p = ((p + var1 + var2) >> 8) + (((int64_t)s_bmp_calib.dig_P7) << 4);

    return (float)p / 256.0f;
}

static HAL_StatusTypeDef BMP280_ReadOnce(float *temp_c, float *press_hpa)
{
    HAL_StatusTypeDef ret;
    uint8_t buf[6];
    int32_t adc_P, adc_T;
    float press_pa;

    ret = BMP_ReadRegs(BMP_REG_PRESS_MSB, buf, 6);
    if (ret != HAL_OK) return ret;

    adc_P = (int32_t)((((uint32_t)buf[0]) << 12) |
                      (((uint32_t)buf[1]) << 4)  |
                      (((uint32_t)buf[2]) >> 4));

    adc_T = (int32_t)((((uint32_t)buf[3]) << 12) |
                      (((uint32_t)buf[4]) << 4)  |
                      (((uint32_t)buf[5]) >> 4));

    *temp_c = BMP280_CompensateTemp_C(adc_T);
    press_pa = BMP280_CompensatePress_Pa(adc_P);
    *press_hpa = press_pa / 100.0f;

    return HAL_OK;
}

/*==================== AK8963 辅助I2C访问 ====================*/
static HAL_StatusTypeDef AK8963_WaitDone(uint32_t timeout_ms)
{
    uint8_t status = 0;
    uint32_t start = HAL_GetTick();

    while ((HAL_GetTick() - start) < timeout_ms)
    {
        if (MPU_ReadRegs(MPU_REG_I2C_MST_STATUS, &status, 1) != HAL_OK)
        {
            return HAL_ERROR;
        }

        if (status & 0x40)
        {
            return HAL_OK;
        }

        if (status & 0x1F)
        {
            return HAL_ERROR;
        }
    }

    return HAL_TIMEOUT;
}

static HAL_StatusTypeDef AK8963_WriteReg(uint8_t reg, uint8_t data)
{
    if (MPU_WriteReg(MPU_REG_I2C_SLV4_ADDR, AK8963_I2C_ADDR) != HAL_OK) return HAL_ERROR;
    if (MPU_WriteReg(MPU_REG_I2C_SLV4_REG, reg) != HAL_OK) return HAL_ERROR;
    if (MPU_WriteReg(MPU_REG_I2C_SLV4_DO, data) != HAL_OK) return HAL_ERROR;
    if (MPU_WriteReg(MPU_REG_I2C_SLV4_CTRL, 0x80) != HAL_OK) return HAL_ERROR;

    return AK8963_WaitDone(20);
}

static HAL_StatusTypeDef AK8963_ReadReg(uint8_t reg, uint8_t *data)
{
    if (MPU_WriteReg(MPU_REG_I2C_SLV4_ADDR, AK8963_I2C_ADDR | 0x80) != HAL_OK) return HAL_ERROR;
    if (MPU_WriteReg(MPU_REG_I2C_SLV4_REG, reg) != HAL_OK) return HAL_ERROR;
    if (MPU_WriteReg(MPU_REG_I2C_SLV4_CTRL, 0x80) != HAL_OK) return HAL_ERROR;

    if (AK8963_WaitDone(20) != HAL_OK) return HAL_ERROR;

    return MPU_ReadRegs(MPU_REG_I2C_SLV4_DI, data, 1);
}

static HAL_StatusTypeDef AK8963_SetContinuousRead(void)
{
    if (MPU_WriteReg(MPU_REG_I2C_SLV0_ADDR, AK8963_I2C_ADDR | 0x80) != HAL_OK) return HAL_ERROR;
    if (MPU_WriteReg(MPU_REG_I2C_SLV0_REG, AK8963_REG_ST1) != HAL_OK) return HAL_ERROR;
    if (MPU_WriteReg(MPU_REG_I2C_SLV0_CTRL, 0x88) != HAL_OK) return HAL_ERROR;

    return HAL_OK;
}

static HAL_StatusTypeDef AK8963_Init(void)
{
    uint8_t who = 0;
    uint8_t asa_x = 0, asa_y = 0, asa_z = 0;

    if (AK8963_WriteReg(AK8963_REG_CNTL2, 0x01) != HAL_OK) return HAL_ERROR;
    HAL_Delay(20);

    if (AK8963_WriteReg(AK8963_REG_CNTL1, 0x00) != HAL_OK) return HAL_ERROR;
    HAL_Delay(10);

    if (AK8963_ReadReg(AK8963_REG_WIA, &who) != HAL_OK) return HAL_ERROR;
    if (who != 0x48) return HAL_ERROR;

    if (AK8963_WriteReg(AK8963_REG_CNTL1, 0x0F) != HAL_OK) return HAL_ERROR;
    HAL_Delay(10);

    if (AK8963_ReadReg(AK8963_REG_ASAX, &asa_x) != HAL_OK) return HAL_ERROR;
    if (AK8963_ReadReg(AK8963_REG_ASAX + 1, &asa_y) != HAL_OK) return HAL_ERROR;
    if (AK8963_ReadReg(AK8963_REG_ASAX + 2, &asa_z) != HAL_OK) return HAL_ERROR;

    s_mag_adj_x = (((float)asa_x - 128.0f) / 256.0f) + 1.0f;
    s_mag_adj_y = (((float)asa_y - 128.0f) / 256.0f) + 1.0f;
    s_mag_adj_z = (((float)asa_z - 128.0f) / 256.0f) + 1.0f;

    if (AK8963_WriteReg(AK8963_REG_CNTL1, 0x00) != HAL_OK) return HAL_ERROR;
    HAL_Delay(10);

    if (AK8963_WriteReg(AK8963_REG_CNTL1, 0x16) != HAL_OK) return HAL_ERROR;
    HAL_Delay(10);

    if (AK8963_SetContinuousRead() != HAL_OK) return HAL_ERROR;

    return HAL_OK;
}

static HAL_StatusTypeDef AK8963_Read_uT(float *mx, float *my, float *mz, uint8_t *valid)
{
    HAL_StatusTypeDef ret;
    uint8_t buf[8];
    uint8_t st1, st2;
    int16_t hx, hy, hz;

    *valid = 0;

    ret = MPU_ReadRegs(MPU_REG_EXT_SENS_DATA_00, buf, 8);
    if (ret != HAL_OK) return ret;

    st1 = buf[0];
    hx  = le16_to_i16(buf[1], buf[2]);
    hy  = le16_to_i16(buf[3], buf[4]);
    hz  = le16_to_i16(buf[5], buf[6]);
    st2 = buf[7];

    if ((st1 & 0x01) == 0) return HAL_OK;
    if (st2 & 0x08) return HAL_OK;

    *mx = (float)hx * 0.15f * s_mag_adj_x;
    *my = (float)hy * 0.15f * s_mag_adj_y;
    *mz = (float)hz * 0.15f * s_mag_adj_z;

    *valid = 1;
    return HAL_OK;
}

/*==================== 自动校准 ====================*/
static HAL_StatusTypeDef Gyro_Calibrate(uint16_t samples, uint16_t delay_ms)
{
    HAL_StatusTypeDef ret;
    uint8_t buf[14];
    int16_t gx_raw, gy_raw, gz_raw;
    float sumx = 0.0f, sumy = 0.0f, sumz = 0.0f;
    uint16_t i;

    if (samples == 0) return HAL_ERROR;

    for (i = 0; i < samples; i++)
    {
        ret = MPU_ReadRegs(MPU_REG_ACCEL_XOUT_H, buf, 14);
        if (ret != HAL_OK) return ret;

        gx_raw = be16_to_i16(buf[8],  buf[9]);
        gy_raw = be16_to_i16(buf[10], buf[11]);
        gz_raw = be16_to_i16(buf[12], buf[13]);

        sumx += (float)gx_raw / 131.0f;
        sumy += (float)gy_raw / 131.0f;
        sumz += (float)gz_raw / 131.0f;

        HAL_Delay(delay_ms);
    }

    s_gx_off = sumx / samples;
    s_gy_off = sumy / samples;
    s_gz_off = sumz / samples;

    return HAL_OK;
}

HAL_StatusTypeDef GY91_BaroZeroNow(uint16_t samples, uint16_t delay_ms)
{
    HAL_StatusTypeDef ret;
    float t, p, sum = 0.0f;
    uint16_t i;

    if (!s_bmp_online) return HAL_ERROR;
    if (samples == 0) return HAL_ERROR;

    for (i = 0; i < samples; i++)
    {
        ret = BMP280_ReadOnce(&t, &p);
        if (ret != HAL_OK) return ret;

        sum += p;
        HAL_Delay(delay_ms);
    }

    s_press0_hpa = sum / samples;
    return HAL_OK;
}

static void Mag_UpdateCalibration(float mx, float my, float mz)
{
    float dx, dy, dz, avg;

    if (mx < s_mag_min[0]) s_mag_min[0] = mx;
    if (my < s_mag_min[1]) s_mag_min[1] = my;
    if (mz < s_mag_min[2]) s_mag_min[2] = mz;

    if (mx > s_mag_max[0]) s_mag_max[0] = mx;
    if (my > s_mag_max[1]) s_mag_max[1] = my;
    if (mz > s_mag_max[2]) s_mag_max[2] = mz;

    dx = (s_mag_max[0] - s_mag_min[0]) * 0.5f;
    dy = (s_mag_max[1] - s_mag_min[1]) * 0.5f;
    dz = (s_mag_max[2] - s_mag_min[2]) * 0.5f;

    if (dx > 5.0f && dy > 5.0f && dz > 5.0f)
    {
        s_mag_bias[0] = (s_mag_max[0] + s_mag_min[0]) * 0.5f;
        s_mag_bias[1] = (s_mag_max[1] + s_mag_min[1]) * 0.5f;
        s_mag_bias[2] = (s_mag_max[2] + s_mag_min[2]) * 0.5f;

        avg = (dx + dy + dz) / 3.0f;
        s_mag_scale[0] = avg / dx;
        s_mag_scale[1] = avg / dy;
        s_mag_scale[2] = avg / dz;

        s_mag_calibrated = 1;
    }
}

static void Mag_ApplyCalibration(float *mx, float *my, float *mz)
{
    *mx = (*mx - s_mag_bias[0]) * s_mag_scale[0];
    *my = (*my - s_mag_bias[1]) * s_mag_scale[1];
    *mz = (*mz - s_mag_bias[2]) * s_mag_scale[2];
}

/*==================== 对外状态函数 ====================*/
uint8_t GY91_GetCalibDone(void)
{
    if (s_mag_online && s_mag_calibrated) return 1;
    return 0;
}

uint8_t GY91_IsMagOnline(void)
{
    return s_mag_online;
}

uint8_t GY91_IsBaroOnline(void)
{
    return s_bmp_online;
}

uint8_t GY91_GetInitStep(void)
{
    return s_init_step;
}

uint8_t GY91_GetWhoAmI(void)
{
    return s_whoami;
}

uint8_t GY91_GetBaroId(void)
{
    return s_baro_id;
}

/*==================== 初始化 ====================*/
HAL_StatusTypeDef GY91_Init(SPI_HandleTypeDef *hspi)
{
    HAL_StatusTypeDef ret;
    uint8_t id = 0;
    uint8_t chip_id = 0;
    uint8_t reg_f4 = 0;
    uint8_t reg_f5 = 0;

    s_init_step = 0;
    s_hspi = hspi;

    MPU_CS_H();
    BMP_CS_H();
    HAL_Delay(20);

    s_mag_online = 0;
    s_bmp_online = 0;
    s_mag_calibrated = 0;
    s_baro_id = 0x00;

    s_mag_min[0] = s_mag_min[1] = s_mag_min[2] =  1e9f;
    s_mag_max[0] = s_mag_max[1] = s_mag_max[2] = -1e9f;

    s_init_step = 1;
    ret = MPU_WriteReg(MPU_REG_PWR_MGMT_1, 0x80);
    if (ret != HAL_OK) return HAL_ERROR;
    HAL_Delay(100);

    s_init_step = 2;
    ret = MPU_ReadRegs(MPU_REG_WHO_AM_I, &id, 1);
    if (ret != HAL_OK) return HAL_ERROR;
    s_whoami = id;

    s_init_step = 3;
    if ((id != 0x71) && (id != 0x73) && (id != 0x70)) return HAL_ERROR;

    s_init_step = 4;
    ret = MPU_WriteReg(MPU_REG_PWR_MGMT_1, 0x01);
    if (ret != HAL_OK) return HAL_ERROR;

    ret = MPU_WriteReg(MPU_REG_PWR_MGMT_2, 0x00);
    if (ret != HAL_OK) return HAL_ERROR;

    ret = MPU_WriteReg(MPU_REG_USER_CTRL, 0x30);
    if (ret != HAL_OK) return HAL_ERROR;

    ret = MPU_WriteReg(MPU_REG_I2C_MST_CTRL, 0x0D);
    if (ret != HAL_OK) return HAL_ERROR;

    ret = MPU_WriteReg(MPU_REG_CONFIG, 0x03);
    if (ret != HAL_OK) return HAL_ERROR;

    ret = MPU_WriteReg(MPU_REG_SMPLRT_DIV, 0x04);
    if (ret != HAL_OK) return HAL_ERROR;

    ret = MPU_WriteReg(MPU_REG_GYRO_CONFIG, 0x00);
    if (ret != HAL_OK) return HAL_ERROR;

    ret = MPU_WriteReg(MPU_REG_ACCEL_CONFIG, 0x00);
    if (ret != HAL_OK) return HAL_ERROR;

    ret = MPU_WriteReg(MPU_REG_ACCEL_CONFIG2, 0x03);
    if (ret != HAL_OK) return HAL_ERROR;

    HAL_Delay(20);

    s_init_step = 5;
    if (id != 0x70)
    {
        if (AK8963_Init() == HAL_OK)
        {
            s_mag_online = 1;
        }
    }

    s_init_step = 6;
    if (BMP_ReadRegs(BMP_REG_CHIP_ID, &chip_id, 1) == HAL_OK)
    {
        s_baro_id = chip_id;
    }

    if (chip_id == 0x58)
    {
        if (BMP_WriteReg(BMP_REG_RESET, 0xB6) == HAL_OK)
        {
            HAL_Delay(100);

            if (BMP_WriteReg(BMP_REG_CTRL_MEAS, 0x57) == HAL_OK)
            {
                HAL_Delay(20);

                if (BMP_WriteReg(BMP_REG_CONFIG, 0x08) == HAL_OK)
                {
                    HAL_Delay(20);
                    BMP280_ReadCalibration();

                    if (BMP_ReadRegs(BMP_REG_CTRL_MEAS, &reg_f4, 1) == HAL_OK &&
                        BMP_ReadRegs(BMP_REG_CONFIG, &reg_f5, 1) == HAL_OK)
                    {
                        if (reg_f4 == 0x57)
                        {
                            s_bmp_online = 1;
                        }
                    }

                    if (s_bmp_online == 0)
                    {
                        s_bmp_online = 1;
                    }
                }
            }
        }
    }

    s_init_step = 7;
    ret = Gyro_Calibrate(200, 5);
    if (ret != HAL_OK) return HAL_ERROR;

    s_init_step = 8;
    if (s_bmp_online)
    {
        (void)GY91_BaroZeroNow(64, 20);
    }

    s_last_tick = HAL_GetTick();
    s_init_step = 9;
    return HAL_OK;
}

/*==================== 更新姿态 ====================*/
HAL_StatusTypeDef GY91_UpdateIMU(GY91_IMU_t *imu)
{
    HAL_StatusTypeDef ret;
    uint8_t buf[14];
    int16_t ax_raw, ay_raw, az_raw;
    int16_t gx_raw, gy_raw, gz_raw;
    float ax, ay, az;
    float gx, gy, gz;
    float mx = 0.0f, my = 0.0f, mz = 0.0f;
    uint8_t mag_valid = 0;
    float roll_acc, pitch_acc;
    float yaw_mag = 0.0f;
    float dt;
    uint32_t now;

    if (imu == NULL) return HAL_ERROR;

    ret = MPU_ReadRegs(MPU_REG_ACCEL_XOUT_H, buf, 14);
    if (ret != HAL_OK) return ret;

    ax_raw = be16_to_i16(buf[0],  buf[1]);
    ay_raw = be16_to_i16(buf[2],  buf[3]);
    az_raw = be16_to_i16(buf[4],  buf[5]);
    gx_raw = be16_to_i16(buf[8],  buf[9]);
    gy_raw = be16_to_i16(buf[10], buf[11]);
    gz_raw = be16_to_i16(buf[12], buf[13]);

    ax = (float)ax_raw / 16384.0f;
    ay = (float)ay_raw / 16384.0f;
    az = (float)az_raw / 16384.0f;

    gx = (float)gx_raw / 131.0f - s_gx_off;
    gy = (float)gy_raw / 131.0f - s_gy_off;
    gz = (float)gz_raw / 131.0f - s_gz_off;

    now = HAL_GetTick();
    dt = (now - s_last_tick) / 1000.0f;
    s_last_tick = now;

    if (dt <= 0.0f || dt > 0.2f) dt = 0.01f;

    roll_acc  = atan2f(ay, az) * RAD2DEG;
    pitch_acc = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD2DEG;

    imu->roll  = 0.98f * (imu->roll  + gx * dt) + 0.02f * roll_acc;
    imu->pitch = 0.98f * (imu->pitch + gy * dt) + 0.02f * pitch_acc;
    imu->yaw   = wrap_angle_180(imu->yaw + gz * dt);

    if (s_mag_online)
    {
        ret = AK8963_Read_uT(&mx, &my, &mz, &mag_valid);
        if (ret != HAL_OK)
        {
            mag_valid = 0;
        }

        if (mag_valid)
        {
            float roll_rad;
            float pitch_rad;
            float mx_h, my_h;
            float err;

            Mag_UpdateCalibration(mx, my, mz);

            if (s_mag_calibrated)
            {
                Mag_ApplyCalibration(&mx, &my, &mz);

                roll_rad  = imu->roll * DEG2RAD;
                pitch_rad = imu->pitch * DEG2RAD;

                mx_h = mx * cosf(pitch_rad) + mz * sinf(pitch_rad);
                my_h = mx * sinf(roll_rad) * sinf(pitch_rad)
                     + my * cosf(roll_rad)
                     - mz * sinf(roll_rad) * cosf(pitch_rad);

                yaw_mag = atan2f(-my_h, mx_h) * RAD2DEG;
                yaw_mag = wrap_angle_180(yaw_mag);

                err = wrap_angle_180(yaw_mag - imu->yaw);
                imu->yaw = wrap_angle_180(imu->yaw + 0.05f * err);
            }
        }
    }
    else
    {
        mag_valid = 0;
        mx = 0.0f;
        my = 0.0f;
        mz = 0.0f;
    }

    imu->ax_g = ax;
    imu->ay_g = ay;
    imu->az_g = az;
    imu->gx_dps = gx;
    imu->gy_dps = gy;
    imu->gz_dps = gz;
    imu->mx_uT = mx;
    imu->my_uT = my;
    imu->mz_uT = mz;
    imu->mag_valid = mag_valid;
    imu->mag_calibrated = GY91_GetCalibDone();

    return HAL_OK;
}

/*==================== 读取BMP280 ====================*/
HAL_StatusTypeDef GY91_ReadBaro(GY91_BARO_t *baro)
{
    HAL_StatusTypeDef ret;
    float temp_c, press_hpa, press_pa;
    float abs_alt, rel_alt;
    uint8_t chip_id = 0;

    if (baro == NULL) return HAL_ERROR;

    if (!s_bmp_online)
    {
        if (BMP_ReadRegs(BMP_REG_CHIP_ID, &chip_id, 1) == HAL_OK && chip_id == 0x58)
        {
            s_bmp_online = 1;
            s_baro_id = chip_id;
        }
        else
        {
            return HAL_ERROR;
        }
    }

    ret = BMP280_ReadOnce(&temp_c, &press_hpa);
    if (ret != HAL_OK)
    {
        HAL_Delay(10);
        ret = BMP280_ReadOnce(&temp_c, &press_hpa);
        if (ret != HAL_OK) return ret;
    }

    if (press_hpa < 300.0f || press_hpa > 1200.0f)
    {
        return HAL_ERROR;
    }

    press_pa = press_hpa * 100.0f;
    abs_alt = 44330.0f * (1.0f - powf(press_hpa / 1013.25f, 0.1903f));
    rel_alt = 44330.0f * (1.0f - powf(press_hpa / s_press0_hpa, 0.1903f));

    baro->temperature_c = temp_c;
    baro->pressure_pa = press_pa;
    baro->pressure_hpa = press_hpa;
    baro->absolute_altitude_m = abs_alt;
    baro->relative_altitude_m = rel_alt;

    return HAL_OK;
}
