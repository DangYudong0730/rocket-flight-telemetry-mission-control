WH-102 / WH-L102 类 LoRa 串口模块驱动（STM32F103C8T6 / HAL / CubeIDE）
============================================================

一、我已经按你的引脚要求预设好的端口
------------------------------------
1) USART2：
   - PA2 = USART2_TX
   - PA3 = USART2_RX

2) LoRa 控制脚：
   - PA0  = AUX（输入）
   - PC13 = M0（输出）
   - PC14 = M1（输出）
   - PC15 = 预留

3) 模块接线一定要这样接：
   - 模块 RX -> STM32 PA2 (USART2_TX)
   - 模块 TX -> STM32 PA3 (USART2_RX)
   - 模块 AUX -> STM32 PA0
   - 模块 M0 -> STM32 PC13
   - 模块 M1 -> STM32 PC14
   - 模块 VCC -> 3.3V/按模块要求供电
   - 模块 GND -> GND

二、把文件放到哪里
------------------
1) wh102_lora.c
   放到：Core/Src/

2) wh102_lora.h
   放到：Core/Inc/

3) wh102_lora_port.h
   放到：Core/Inc/


三、CubeMX / CubeIDE 里要怎么配
-------------------------------
1) USART2
   - Mode: Asynchronous
   - Baud rate: 115200
   - Word length: 8 Bits
   - Parity: None
   - Stop bits: 1

2) GPIO
   - PA0 设为 GPIO_Input（AUX）
   - PC13 设为 GPIO_Output（M0）
   - PC14 设为 GPIO_Output（M1）
   - PC15 可先不用

3) 生成代码后，确保 main.c 里有：
   MX_GPIO_Init();
   MX_USART2_UART_Init();


四、最小使用流程（建议先这样测）
--------------------------------
在 main.c 顶部加：

#include "wh102_lora.h"

在 USER CODE BEGIN 2 里加：

WH102_LoRaConfig_t lora_cfg;
uint8_t test38[38] = {
    0x55,0xAA,0x01,0x26,
    0x01,0x02,0x03,0x04,
    0x05,0x06,0x07,0x08,
    0x09,0x0A,0x0B,0x0C,
    0x0D,0x0E,0x0F,0x10,
    0x11,0x12,0x13,0x14,
    0x15,0x16,0x17,0x18,
    0x19,0x1A,0x1B,0x1C,
    0x1D,0x1E,0x1F,0x20,
    0x21,0x22
};

WH102_LoRa_Begin();

/* 读取当前模块参数 */
WH102_LoRa_ReadConfig(&lora_cfg);

/* 改地址和信道：地址=0x0001，信道=0x17，保存到模块 */
WH102_LoRa_SetAddressChannel(0x0001, 0x17, 1);

/* 切透明传输模式 */
WH102_LoRa_SetTransparentMode(1);

/* 或者切定点传输模式 */
/* WH102_LoRa_SetFixedMode(1); */

主循环里测试发送：

static uint32_t last_tick = 0;
uint8_t rxbuf[64];
uint16_t rxlen;

if (HAL_GetTick() - last_tick >= 1000)
{
    last_tick = HAL_GetTick();
    WH102_LoRa_Send38Bytes(test38, 500);
}

rxlen = WH102_LoRa_ReceiveBytes(rxbuf, sizeof(rxbuf), 5, 3);
if (rxlen > 0)
{
    /* 这里拿到收到的数据，rxlen 是长度 */
}


五、你最常用的几个函数
----------------------
1) 初始化模块
   WH102_LoRa_Begin();

2) 读取当前参数
   WH102_LoRa_ReadConfig(&lora_cfg);

3) 修改地址和信道
   WH102_LoRa_SetAddressChannel(0x0002, 0x18, 1);
   第3个参数：1=保存到掉电，0=仅临时生效

4) 切透明模式
   WH102_LoRa_SetTransparentMode(1);

5) 切定点模式
   WH102_LoRa_SetFixedMode(1);

6) 发送任意长度数据
   WH102_LoRa_SendBytes(buf, len, 500);

7) 发送38字节十六进制包
   WH102_LoRa_Send38Bytes(packet38, 500);

8) 接收38字节十六进制包
   WH102_LoRa_Receive38Bytes(packet38, 500);

9) 定点发送
   WH102_LoRa_SendFixed(0x0003, 0x17, buf, len, 500);


六、几个重要说明
----------------
1) 这套驱动按 E32 / WH-L102 这一类 6 字节配置协议写的：
   - C1 C1 C1 读参数
   - C0 + 5字节 写参数并掉电保存
   - C2 + 5字节 写参数但不掉电保存
   - C3 C3 C3 读版本
   - C4 C4 C4 复位

2) 配置模式下，驱动会自动把 USART2 切到 9600 8N1。
   配完后再切回模块当前的工作波特率。

3) 这类模块内部通常有 512 字节串口缓存，所以我驱动里做了分块发送。
   你后面只收发 38 字节包，完全够用。

4) 433MHz 段常见信道是 0~31。
   如果你这批模块说明书写的不是这个范围，你只改 wh102_lora_port.h 里的：
   #define WH102_LORA_MAX_CHANNEL 31U
   改成你的范围就行。

5) 如果你后面想让我继续给你补：
   - 遥测38字节结构体打包/解包
   - 自动校验和
   - 中断/DMA接收版
   - 一发一收测试 main.c
   我可以直接接着给你补完整。



如果你现在只是想：
本机地址 = 0x0001
本机信道 = 0x17
透明传输
每秒发一次 38 字节包

那就直接这样写：

#include "wh102_lora.h"

WH102_LoRaConfig_t g_lora_cfg;

uint8_t g_tx_38[38] = {
    0x55,0xAA,0x01,0x26,
    0x01,0x02,0x03,0x04,
    0x05,0x06,0x07,0x08,
    0x09,0x0A,0x0B,0x0C,
    0x0D,0x0E,0x0F,0x10,
    0x11,0x12,0x13,0x14,
    0x15,0x16,0x17,0x18,
    0x19,0x1A,0x1B,0x1C,
    0x1D,0x1E,0x1F,0x20,
    0x21,0x22
};

uint8_t g_rx_buf[64];
uint16_t g_rx_len = 0;

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_USART2_UART_Init();

    WH102_LoRa_Begin();

    WH102_LoRa_SetAddressChannel(0x0001, 0x17, 1);   // 设置本机地址和信道
    WH102_LoRa_SetTransparentMode(1);                // 透明传输

    while (1)
    {
        static uint32_t last_tick = 0;

        if (HAL_GetTick() - last_tick >= 1000)
        {
            last_tick = HAL_GetTick();
            WH102_LoRa_Send38Bytes(g_tx_38, 500);    // 发送38字节包
        }

        g_rx_len = WH102_LoRa_ReceiveBytes(g_rx_buf, sizeof(g_rx_buf), 5, 3);
        if (g_rx_len > 0)
        {
            // g_rx_buf里就是收到的数据
        }
    }
}


初始化：
WH102_LoRa_Begin();

设地址和信道：
WH102_LoRa_SetAddressChannel(地址, 信道, 1);

透明发送任意数据：
WH102_LoRa_SendBytes(buf, len, timeout);

透明发送 38 字节包：
WH102_LoRa_Send38Bytes(buf38, timeout);

接收任意长度：
WH102_LoRa_ReceiveBytes(buf, buf_size, first_timeout, inter_timeout);

接收固定 38 字节：
WH102_LoRa_Receive38Bytes(buf38, timeout);

定点发送：
WH102_LoRa_SendFixed(dest_addr, dest_ch, buf, len, timeout);



