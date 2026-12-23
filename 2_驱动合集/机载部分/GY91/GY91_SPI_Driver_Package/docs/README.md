# GY-91 SPI 驱动打包说明

## 1. 文件说明
- `Core/Inc/gy91_spi.h`：驱动头文件
- `Core/Src/gy91_spi.c`：驱动源文件（已修正 BMP280 片选为 PB0）
- `Core/Src/main_test_example.c`：测试示例主程序

## 2. 默认硬件接线
### GY-91 与 STM32F103C8T6
- PA4  -> MPU9250 NCS
- PB0  -> BMP280 CSB
- PA5  -> SPI1_SCK
- PA6  -> SPI1_MISO
- PA7  -> SPI1_MOSI
- 3.3V -> VCC
- GND  -> GND

### 串口调试输出
- PB10 -> USART3_TX -> TTL模块RX
- PB11 -> USART3_RX -> TTL模块TX
- GND  -> TTL模块GND

## 3. CubeMX / .ioc 配置
### 3.1 SPI1
- Mode: Full-Duplex Master
- Data Size: 8 Bits
- First Bit: MSB First
- Prescaler: 可先用 16 或 32，先求稳定
- NSS: Software

### 3.2 USART3
- Mode: Asynchronous
- Baud Rate: 115200
- Word Length: 8 Bits
- Stop Bits: 1
- Parity: None

### 3.3 GPIO
- PA4 -> GPIO_Output，默认拉高
- PB0 -> GPIO_Output，默认拉高

## 4. 文件放置位置
- `gy91_spi.h` 复制到 `Core/Inc`
- `gy91_spi.c` 复制到 `Core/Src`
- 把 `main_test_example.c` 里的用户代码段搬进你自己的 `main.c`

## 5. 初始化调用顺序
```c
MX_GPIO_Init();
MX_SPI1_Init();
MX_USART3_UART_Init();

if (GY91_Init(&hspi1) == HAL_OK)
{
    // 初始化成功
}
```

## 6. 主循环调用方式
```c
GY91_IMU_t imu = {0};
GY91_BARO_t baro = {0};

if (GY91_UpdateIMU(&imu) == HAL_OK)
{
    // imu.roll imu.pitch imu.yaw 可直接用
}

if (GY91_ReadBaro(&baro) == HAL_OK)
{
    // baro.temperature_c
    // baro.pressure_hpa
    // baro.relative_altitude_m
}
```

## 7. 常用函数说明
- `GY91_Init(&hspi1)`：初始化整套 GY-91
- `GY91_UpdateIMU(&imu)`：更新姿态角、加速度、角速度、磁场数据
- `GY91_ReadBaro(&baro)`：读取温度、气压、相对高度
- `GY91_BaroZeroNow(samples, delay_ms)`：手动把当前高度归零
- `GY91_IsMagOnline()`：磁力计在线状态
- `GY91_IsBaroOnline()`：气压计在线状态
- `GY91_GetInitStep()`：初始化卡在哪一步
- `GY91_GetWhoAmI()`：读取到的 MPU WHO_AM_I
- `GY91_GetBaroId()`：读取到的 BMP280 ID

## 8. 典型串口输出
### 初始化成功
`GY91 INIT OK`

### 在线状态
`MAG_ONLINE:1 BARO_ONLINE:1 WHO:0x71 BARO_ID:0x58`

### 运行输出
`ROLL:1.20,PITCH:-0.80,YAW:15.30,TEMP:26.50,PRESS:1009.20,ALT:0.12,MAG_VALID:1,CAL:0`

## 9. 已修正的问题
这次打包版已经修正你之前文件里的关键错误：
- BMP280 片选从错误的 `PA1` 改回正确的 `PB0`
- 新增 `s_baro_id` 赋值，便于串口调试
- 保留初始化步骤和 ID 查询接口，方便定位故障

## 10. 如果还是 BARO_FAIL
优先检查：
1. PB0 是否真接到 GY-91 的 BMP280 CSB
2. PB0 是否配置为 GPIO 输出且默认高电平
3. SPI1 引脚是否确实是 PA5 / PA6 / PA7
4. 模块供电是否为 3.3V
5. 串口输出中的 `BARO_ID` 是否为 `0x58`
