#include "oled.h"
#include "i2c.h"
#include <string.h>
#include <stdio.h>

#define OLED_I2C_ADDR   0x78U
#define OLED_CMD        0x00U
#define OLED_DATA       0x40U

static uint8_t OLED_GRAM[OLED_WIDTH * OLED_HEIGHT / 8];

static void OLED_WriteCmd(uint8_t cmd)
{
    uint8_t buf[2] = {OLED_CMD, cmd};
    HAL_I2C_Master_Transmit(&hi2c1, OLED_I2C_ADDR, buf, 2, 100);
}

static void OLED_WriteData(uint8_t *data, uint16_t len)
{
    uint8_t buf[17];
    uint16_t i = 0;

    while (i < len)
    {
        uint16_t chunk = (len - i > 16U) ? 16U : (len - i);
        buf[0] = OLED_DATA;
        memcpy(&buf[1], &data[i], chunk);
        HAL_I2C_Master_Transmit(&hi2c1, OLED_I2C_ADDR, buf, chunk + 1U, 100);
        i += chunk;
    }
}

void OLED_Init(void)
{
    HAL_Delay(100);
    OLED_WriteCmd(0xAE);
    OLED_WriteCmd(0x20); OLED_WriteCmd(0x02);
    OLED_WriteCmd(0xB0);
    OLED_WriteCmd(0xC8);
    OLED_WriteCmd(0x00);
    OLED_WriteCmd(0x10);
    OLED_WriteCmd(0x40);
    OLED_WriteCmd(0x81); OLED_WriteCmd(0x7F);
    OLED_WriteCmd(0xA1);
    OLED_WriteCmd(0xA6);
    OLED_WriteCmd(0xA8); OLED_WriteCmd(0x3F);
    OLED_WriteCmd(0xA4);
    OLED_WriteCmd(0xD3); OLED_WriteCmd(0x00);
    OLED_WriteCmd(0xD5); OLED_WriteCmd(0x80);
    OLED_WriteCmd(0xD9); OLED_WriteCmd(0xF1);
    OLED_WriteCmd(0xDA); OLED_WriteCmd(0x12);
    OLED_WriteCmd(0xDB); OLED_WriteCmd(0x40);
    OLED_WriteCmd(0x8D); OLED_WriteCmd(0x14);
    OLED_WriteCmd(0xAF);
    OLED_Clear();
}

void OLED_Fill(uint8_t color)
{
    memset(OLED_GRAM, color ? 0xFF : 0x00, sizeof(OLED_GRAM));
}

void OLED_Clear(void)
{
    OLED_Fill(OLED_COLOR_BLACK);
    OLED_Refresh();
}

void OLED_Refresh(void)
{
    for (uint8_t page = 0; page < 8; page++)
    {
        OLED_WriteCmd((uint8_t)(0xB0 + page));
        OLED_WriteCmd(0x00);
        OLED_WriteCmd(0x10);
        OLED_WriteData(&OLED_GRAM[page * OLED_WIDTH], OLED_WIDTH);
    }
}

void OLED_DrawPixel(uint8_t x, uint8_t y, uint8_t color)
{
    if (x >= OLED_WIDTH || y >= OLED_HEIGHT) return;

    if (color)
        OLED_GRAM[x + (y / 8U) * OLED_WIDTH] |= (uint8_t)(1U << (y % 8U));
    else
        OLED_GRAM[x + (y / 8U) * OLED_WIDTH] &= (uint8_t)~(1U << (y % 8U));
}

static const uint8_t *OLED_Font5x7(char c)
{
    static const uint8_t sp[5] = {0x00,0x00,0x00,0x00,0x00};
    static const uint8_t colon[5] = {0x00,0x36,0x36,0x00,0x00};
    static const uint8_t dash[5] = {0x08,0x08,0x08,0x08,0x08};
    static const uint8_t dot[5] = {0x00,0x60,0x60,0x00,0x00};
    static const uint8_t n0[5] = {0x3E,0x51,0x49,0x45,0x3E};
    static const uint8_t n1[5] = {0x00,0x42,0x7F,0x40,0x00};
    static const uint8_t n2[5] = {0x42,0x61,0x51,0x49,0x46};
    static const uint8_t n3[5] = {0x21,0x41,0x45,0x4B,0x31};
    static const uint8_t n4[5] = {0x18,0x14,0x12,0x7F,0x10};
    static const uint8_t n5[5] = {0x27,0x45,0x45,0x45,0x39};
    static const uint8_t n6[5] = {0x3C,0x4A,0x49,0x49,0x30};
    static const uint8_t n7[5] = {0x01,0x71,0x09,0x05,0x03};
    static const uint8_t n8[5] = {0x36,0x49,0x49,0x49,0x36};
    static const uint8_t n9[5] = {0x06,0x49,0x49,0x29,0x1E};
    static const uint8_t A[5] = {0x7E,0x11,0x11,0x11,0x7E};
    static const uint8_t B[5] = {0x7F,0x49,0x49,0x49,0x36};
    static const uint8_t C[5] = {0x3E,0x41,0x41,0x41,0x22};
    static const uint8_t D[5] = {0x7F,0x41,0x41,0x22,0x1C};
    static const uint8_t E[5] = {0x7F,0x49,0x49,0x49,0x41};
    static const uint8_t F[5] = {0x7F,0x09,0x09,0x09,0x01};
    static const uint8_t G[5] = {0x3E,0x41,0x49,0x49,0x7A};
    static const uint8_t H[5] = {0x7F,0x08,0x08,0x08,0x7F};
    static const uint8_t I[5] = {0x00,0x41,0x7F,0x41,0x00};
    static const uint8_t K[5] = {0x7F,0x08,0x14,0x22,0x41};
    static const uint8_t L[5] = {0x7F,0x40,0x40,0x40,0x40};
    static const uint8_t M[5] = {0x7F,0x02,0x0C,0x02,0x7F};
    static const uint8_t N[5] = {0x7F,0x04,0x08,0x10,0x7F};
    static const uint8_t O[5] = {0x3E,0x41,0x41,0x41,0x3E};
    static const uint8_t P[5] = {0x7F,0x09,0x09,0x09,0x06};
    static const uint8_t R[5] = {0x7F,0x09,0x19,0x29,0x46};
    static const uint8_t S[5] = {0x46,0x49,0x49,0x49,0x31};
    static const uint8_t T[5] = {0x01,0x01,0x7F,0x01,0x01};
    static const uint8_t U[5] = {0x3F,0x40,0x40,0x40,0x3F};
    static const uint8_t V[5] = {0x1F,0x20,0x40,0x20,0x1F};
    static const uint8_t W[5] = {0x7F,0x20,0x18,0x20,0x7F};
    static const uint8_t Y[5] = {0x07,0x08,0x70,0x08,0x07};
    static const uint8_t Z[5] = {0x61,0x51,0x49,0x45,0x43};

    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    switch (c)
    {
        case '0': return n0; case '1': return n1; case '2': return n2; case '3': return n3; case '4': return n4;
        case '5': return n5; case '6': return n6; case '7': return n7; case '8': return n8; case '9': return n9;
        case 'A': return A; case 'B': return B; case 'C': return C; case 'D': return D; case 'E': return E; case 'F': return F;
        case 'G': return G; case 'H': return H; case 'I': return I; case 'K': return K; case 'L': return L; case 'M': return M;
        case 'N': return N; case 'O': return O; case 'P': return P; case 'R': return R; case 'S': return S; case 'T': return T;
        case 'U': return U; case 'V': return V; case 'W': return W; case 'Y': return Y; case 'Z': return Z;
        case ':': return colon; case '-': return dash; case '.': return dot; case ' ': return sp; default: return sp;
    }
}

void OLED_ShowChar(uint8_t x, uint8_t y, char ch)
{
    const uint8_t *f = OLED_Font5x7(ch);
    for (uint8_t col = 0; col < 5; col++)
    {
        uint8_t bits = f[col];
        for (uint8_t row = 0; row < 7; row++)
        {
            OLED_DrawPixel((uint8_t)(x + col), (uint8_t)(y + row), (bits & (1U << row)) ? OLED_COLOR_WHITE : OLED_COLOR_BLACK);
        }
    }
    for (uint8_t row = 0; row < 7; row++) OLED_DrawPixel((uint8_t)(x + 5), (uint8_t)(y + row), OLED_COLOR_BLACK);
}

void OLED_ShowString(uint8_t x, uint8_t y, const char *str)
{
    while (str && *str)
    {
        if (x > OLED_WIDTH - 6U) break;
        OLED_ShowChar(x, y, *str++);
        x = (uint8_t)(x + 6U);
    }
}

void OLED_ShowInt(uint8_t x, uint8_t y, int32_t num)
{
    char buf[16];
    snprintf(buf, sizeof(buf), "%ld", (long)num);
    OLED_ShowString(x, y, buf);
}

void OLED_ShowFloat(uint8_t x, uint8_t y, float num, uint8_t decimals)
{
    char buf[24];
    if (decimals > 3U) decimals = 3U;
    snprintf(buf, sizeof(buf), "%.*f", decimals, (double)num);
    OLED_ShowString(x, y, buf);
}
