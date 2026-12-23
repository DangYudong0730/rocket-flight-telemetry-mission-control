#include "gps_dma_simple.h"

#include <string.h>
#include <stdlib.h>
#include <stdio.h>

/* DMA 接收缓冲区长度，建议 128~512 */
#define GPS_DMA_RX_BUF_SIZE    512

/* 单行 NMEA 语句缓存 */
#define GPS_LINE_MAX_LEN       160

static UART_HandleTypeDef *gps_huart = NULL;

/* DMA 原始接收缓冲区 */
static uint8_t gps_dma_rx_buf[GPS_DMA_RX_BUF_SIZE];

/* 上一次已处理到 DMA 缓冲区的位置 */
static uint16_t gps_dma_old_pos = 0;

/* NMEA 单行拼接缓冲区 */
static char gps_line_buf[GPS_LINE_MAX_LEN];
static uint16_t gps_line_idx = 0;

/* 解析后的结果 */
static GPS_DMA_SimpleData_t gps_data = {0};

/* ------------------------ 内部工具函数 ------------------------ */

/* 取 CSV 指定字段，field_index 从 0 开始 */
static void GPS_GetField(const char *src, uint8_t field_index, char *out, uint16_t out_len)
{
    uint8_t current_field = 0;
    uint16_t out_idx = 0;

    if (out == NULL || out_len == 0)
    {
        return;
    }

    out[0] = '\0';

    while (*src != '\0' && *src != '\r' && *src != '\n')
    {
        if (current_field == field_index)
        {
            while (*src != ',' && *src != '*' && *src != '\0' && *src != '\r' && *src != '\n')
            {
                if (out_idx < (out_len - 1))
                {
                    out[out_idx++] = *src;
                }
                src++;
            }
            break;
        }

        if (*src == ',')
        {
            current_field++;
        }
        src++;
    }

    out[out_idx] = '\0';
}

/* NMEA 坐标格式 ddmm.mmmm / dddmm.mmmm -> 十进制度 */
static float GPS_NmeaToDecimal(const char *nmea_str)
{
    double raw;
    int degree;
    double minutes;

    if (nmea_str == NULL || nmea_str[0] == '\0')
    {
        return 0.0f;
    }

    raw = atof(nmea_str);
    degree = (int)(raw / 100.0);
    minutes = raw - (degree * 100.0);

    return (float)(degree + minutes / 60.0);
}

/* UTC 例如 123519.00 -> 12:35:19 */
static void GPS_FormatUtc(const char *utc_raw, char *utc_out, uint16_t out_len)
{
    if (utc_out == NULL || out_len < 9)
    {
        return;
    }

    if (utc_raw == NULL || strlen(utc_raw) < 6)
    {
        strncpy(utc_out, "--:--:--", out_len - 1);
        utc_out[out_len - 1] = '\0';
        return;
    }

    snprintf(utc_out, out_len, "%c%c:%c%c:%c%c",
             utc_raw[0], utc_raw[1],
             utc_raw[2], utc_raw[3],
             utc_raw[4], utc_raw[5]);
}

/* 只解析 GGA：里面正好有 UTC、经纬度、定位状态、海拔 */
static void GPS_ParseGGA(const char *line)
{
    char utc_raw[16] = {0};
    char lat_raw[20] = {0};
    char lat_dir[4] = {0};
    char lon_raw[20] = {0};
    char lon_dir[4] = {0};
    char quality_raw[8] = {0};
    char altitude_raw[16] = {0};

    float lat, lon, alt;
    int quality;

    if (line == NULL)
    {
        return;
    }

    if ((strncmp(line, "$GPGGA", 6) != 0) &&
        (strncmp(line, "$GNGGA", 6) != 0) &&
        (strncmp(line, "$BDGGA", 6) != 0))
    {
        return;
    }

    GPS_GetField(line, 1, utc_raw, sizeof(utc_raw));          /* UTC */
    GPS_GetField(line, 2, lat_raw, sizeof(lat_raw));          /* 纬度 */
    GPS_GetField(line, 3, lat_dir, sizeof(lat_dir));          /* N/S */
    GPS_GetField(line, 4, lon_raw, sizeof(lon_raw));          /* 经度 */
    GPS_GetField(line, 5, lon_dir, sizeof(lon_dir));          /* E/W */
    GPS_GetField(line, 6, quality_raw, sizeof(quality_raw));  /* 定位质量 */
    GPS_GetField(line, 9, altitude_raw, sizeof(altitude_raw));/* 海拔 */

    quality = atoi(quality_raw);

    if (quality <= 0)
    {
        gps_data.fix_valid = 0;
        return;
    }

    lat = GPS_NmeaToDecimal(lat_raw);
    lon = GPS_NmeaToDecimal(lon_raw);
    alt = (float)atof(altitude_raw);

    if (lat_dir[0] == 'S')
    {
        lat = -lat;
    }

    if (lon_dir[0] == 'W')
    {
        lon = -lon;
    }

    GPS_FormatUtc(utc_raw, gps_data.utc, sizeof(gps_data.utc));
    gps_data.latitude = lat;
    gps_data.longitude = lon;
    gps_data.altitude = alt;
    gps_data.fix_valid = 1;
    gps_data.data_ready = 1;
}

/* 逐字节喂给行拼接器 */
static void GPS_ProcessByte(uint8_t ch)
{
    if (ch == '\n')
    {
        gps_line_buf[gps_line_idx] = '\0';
        GPS_ParseGGA(gps_line_buf);
        gps_line_idx = 0;
        memset(gps_line_buf, 0, sizeof(gps_line_buf));
    }
    else if (ch != '\r')
    {
        if (gps_line_idx < (GPS_LINE_MAX_LEN - 1))
        {
            gps_line_buf[gps_line_idx++] = (char)ch;
        }
        else
        {
            /* 当前行太长，丢弃本行，防止越界 */
            gps_line_idx = 0;
            memset(gps_line_buf, 0, sizeof(gps_line_buf));
        }
    }
}

/* ------------------------ 对外函数 ------------------------ */

void GPS_DMA_Simple_Init(UART_HandleTypeDef *huart)
{
    gps_huart = huart;
    gps_dma_old_pos = 0;
    gps_line_idx = 0;

    memset(gps_dma_rx_buf, 0, sizeof(gps_dma_rx_buf));
    memset(gps_line_buf, 0, sizeof(gps_line_buf));
    memset(&gps_data, 0, sizeof(gps_data));

    strncpy(gps_data.utc, "--:--:--", sizeof(gps_data.utc) - 1);
}

HAL_StatusTypeDef GPS_DMA_Simple_Start(void)
{
    if (gps_huart == NULL)
    {
        return HAL_ERROR;
    }

    if (gps_huart->hdmarx == NULL)
    {
        return HAL_ERROR;
    }

    gps_dma_old_pos = 0;
    memset(gps_dma_rx_buf, 0, sizeof(gps_dma_rx_buf));

    /* 启动 UART DMA 接收 */
    return HAL_UART_Receive_DMA(gps_huart, gps_dma_rx_buf, GPS_DMA_RX_BUF_SIZE);
}

void GPS_DMA_Simple_Poll(void)
{
    uint16_t dma_new_pos;
    uint16_t i;

    if (gps_huart == NULL || gps_huart->hdmarx == NULL)
    {
        return;
    }

    /*
     * DMA 当前已经写入到哪里：
     * 已接收字节数 = 总长度 - 剩余长度
     */
    dma_new_pos = GPS_DMA_RX_BUF_SIZE - (uint16_t)__HAL_DMA_GET_COUNTER(gps_huart->hdmarx);

    if (dma_new_pos != gps_dma_old_pos)
    {
        if (dma_new_pos > gps_dma_old_pos)
        {
            /* 没有回卷 */
            for (i = gps_dma_old_pos; i < dma_new_pos; i++)
            {
                GPS_ProcessByte(gps_dma_rx_buf[i]);
            }
        }
        else
        {
            /* DMA 缓冲区已经回卷 */
            for (i = gps_dma_old_pos; i < GPS_DMA_RX_BUF_SIZE; i++)
            {
                GPS_ProcessByte(gps_dma_rx_buf[i]);
            }

            for (i = 0; i < dma_new_pos; i++)
            {
                GPS_ProcessByte(gps_dma_rx_buf[i]);
            }
        }

        gps_dma_old_pos = dma_new_pos;

        if (gps_dma_old_pos >= GPS_DMA_RX_BUF_SIZE)
        {
            gps_dma_old_pos = 0;
        }
    }
}

uint8_t GPS_DMA_Simple_GetData(GPS_DMA_SimpleData_t *out)
{
    if (out == NULL)
    {
        return 0;
    }

    memcpy(out, &gps_data, sizeof(GPS_DMA_SimpleData_t));
    gps_data.data_ready = 0;

    return gps_data.fix_valid;
}

const GPS_DMA_SimpleData_t *GPS_DMA_Simple_PeekData(void)
{
    return &gps_data;
}
