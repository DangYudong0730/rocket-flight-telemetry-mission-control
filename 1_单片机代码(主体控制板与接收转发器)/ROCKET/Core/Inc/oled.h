#ifndef __OLED_H
#define __OLED_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

#define OLED_WIDTH          128
#define OLED_HEIGHT         64
#define OLED_COLOR_BLACK    0
#define OLED_COLOR_WHITE    1

void OLED_Init(void);
void OLED_Clear(void);
void OLED_Fill(uint8_t color);
void OLED_Refresh(void);
void OLED_DrawPixel(uint8_t x, uint8_t y, uint8_t color);
void OLED_ShowChar(uint8_t x, uint8_t y, char ch);
void OLED_ShowString(uint8_t x, uint8_t y, const char *str);
void OLED_ShowInt(uint8_t x, uint8_t y, int32_t num);
void OLED_ShowFloat(uint8_t x, uint8_t y, float num, uint8_t decimals);

#ifdef __cplusplus
}
#endif

#endif
