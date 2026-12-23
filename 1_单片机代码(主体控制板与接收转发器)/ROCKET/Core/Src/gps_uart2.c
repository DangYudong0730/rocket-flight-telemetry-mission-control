#include "gps_uart2.h"
#include "string.h"
#include "stdlib.h"
#include "stdio.h"

/*
    使用 USART2：
    PA2 -> USART2_TX
    PA3 -> USART2_RX

    GPS TX 接 STM32 PA3
    GPS RX 可接 PA2，也可以不接
*/

extern UART_HandleTypeDef huart2;

static uint8_t gps_rx_byte = 0;

static char gps_rx_line[GPS_LINE_MAX_LEN];
static volatile uint16_t gps_rx_index = 0;

static char gps_parse_line[GPS_LINE_MAX_LEN];
static volatile uint8_t gps_line_ready = 0;

static GPS_Data_t gps_data;
static volatile uint8_t gps_new_data = 0;


/* ================= 内部函数声明 ================= */

static uint8_t GPS_ChecksumOK(const char *sentence);
static uint8_t GPS_GetField(const char *sentence, uint8_t field_num, char *out, uint16_t out_len);
static float GPS_NmeaToDecimal(const char *nmea_value, char dir);
static void GPS_ParseLine(const char *line);
static void GPS_ParseGGA(const char *line);
static void GPS_ParseRMC(const char *line);


/* ================= 对外函数 ================= */

void GPS_UART2_Init(void)
{
    memset(&gps_data, 0, sizeof(gps_data));

    gps_rx_index = 0;
    gps_line_ready = 0;
    gps_new_data = 0;

    HAL_UART_Receive_IT(&huart2, &gps_rx_byte, 1);
}


void GPS_UART2_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        char c = (char)gps_rx_byte;

        if (c == '\n')
        {
            if (gps_rx_index > 0)
            {
                gps_rx_line[gps_rx_index] = '\0';

                strncpy(gps_parse_line, gps_rx_line, GPS_LINE_MAX_LEN - 1);
                gps_parse_line[GPS_LINE_MAX_LEN - 1] = '\0';

                gps_line_ready = 1;
            }

            gps_rx_index = 0;
        }
        else if (c == '\r')
        {
            // 忽略回车符
        }
        else
        {
            if (gps_rx_index < GPS_LINE_MAX_LEN - 1)
            {
                gps_rx_line[gps_rx_index++] = c;
            }
            else
            {
                // 一行太长，认为异常，重新接收
                gps_rx_index = 0;
            }
        }

        HAL_UART_Receive_IT(&huart2, &gps_rx_byte, 1);
    }
}


void GPS_UART2_Task(void)
{
    char line_copy[GPS_LINE_MAX_LEN];

    if (gps_line_ready)
    {
        __disable_irq();

        strncpy(line_copy, gps_parse_line, GPS_LINE_MAX_LEN - 1);
        line_copy[GPS_LINE_MAX_LEN - 1] = '\0';
        gps_line_ready = 0;

        __enable_irq();

        GPS_ParseLine(line_copy);
    }
}


uint8_t GPS_UART2_HasNewData(void)
{
    return gps_new_data;
}


void GPS_UART2_ClearNewFlag(void)
{
    gps_new_data = 0;
}


uint8_t GPS_UART2_IsValid(void)
{
    return gps_data.valid;
}


GPS_Data_t GPS_UART2_GetData(void)
{
    return gps_data;
}


float GPS_UART2_GetLatitude(void)
{
    return gps_data.latitude;
}


float GPS_UART2_GetLongitude(void)
{
    return gps_data.longitude;
}


float GPS_UART2_GetAltitude(void)
{
    return gps_data.altitude;
}


uint8_t GPS_UART2_GetSatellites(void)
{
    return gps_data.satellites;
}


const char* GPS_UART2_GetUTCString(void)
{
    return gps_data.utc;
}


const char* GPS_UART2_GetLastLine(void)
{
    return gps_data.last_line;
}


/* ================= 内部解析函数 ================= */

static void GPS_ParseLine(const char *line)
{
    if (line == NULL)
        return;

    if (line[0] != '$')
        return;

    if (!GPS_ChecksumOK(line))
        return;

    strncpy(gps_data.last_line, line, GPS_LINE_MAX_LEN - 1);
    gps_data.last_line[GPS_LINE_MAX_LEN - 1] = '\0';

    /*
        常见GPS输出：
        $GNGGA
        $GPGGA
        $GNRMC
        $GPRMC
    */

    if (strstr(line, "GGA") != NULL)
    {
        GPS_ParseGGA(line);
    }
    else if (strstr(line, "RMC") != NULL)
    {
        GPS_ParseRMC(line);
    }
}


static void GPS_ParseGGA(const char *line)
{
    char field[24];

    char utc[16] = {0};
    char lat_str[20] = {0};
    char lon_str[20] = {0};
    char ns = 0;
    char ew = 0;

    uint8_t fix_quality = 0;
    uint8_t satellites = 0;
    float altitude = 0.0f;

    /*
        GGA格式：
        $GNGGA,UTC,纬度,N/S,经度,E/W,定位质量,卫星数,HDOP,海拔,M,...
        
        字段编号：
        0 = $GNGGA
        1 = UTC
        2 = 纬度
        3 = N/S
        4 = 经度
        5 = E/W
        6 = 定位质量
        7 = 卫星数
        9 = 海拔
    */

    if (GPS_GetField(line, 1, field, sizeof(field)))
        strncpy(utc, field, sizeof(utc) - 1);

    if (GPS_GetField(line, 2, field, sizeof(field)))
        strncpy(lat_str, field, sizeof(lat_str) - 1);

    if (GPS_GetField(line, 3, field, sizeof(field)))
        ns = field[0];

    if (GPS_GetField(line, 4, field, sizeof(field)))
        strncpy(lon_str, field, sizeof(lon_str) - 1);

    if (GPS_GetField(line, 5, field, sizeof(field)))
        ew = field[0];

    if (GPS_GetField(line, 6, field, sizeof(field)))
        fix_quality = (uint8_t)atoi(field);

    if (GPS_GetField(line, 7, field, sizeof(field)))
        satellites = (uint8_t)atoi(field);

    if (GPS_GetField(line, 9, field, sizeof(field)))
        altitude = (float)atof(field);

    if (strlen(utc) > 0)
        strncpy(gps_data.utc, utc, sizeof(gps_data.utc) - 1);

    gps_data.fix_quality = fix_quality;
    gps_data.satellites = satellites;
    gps_data.altitude = altitude;
    gps_data.ns = ns;
    gps_data.ew = ew;

    if (fix_quality > 0)
    {
        gps_data.valid = 1;
        gps_data.latitude = GPS_NmeaToDecimal(lat_str, ns);
        gps_data.longitude = GPS_NmeaToDecimal(lon_str, ew);
    }
    else
    {
        gps_data.valid = 0;
    }

    gps_data.last_update_ms = HAL_GetTick();
    gps_new_data = 1;
}


static void GPS_ParseRMC(const char *line)
{
    char field[24];

    char utc[16] = {0};
    char status = 0;
    char lat_str[20] = {0};
    char lon_str[20] = {0};
    char ns = 0;
    char ew = 0;

    /*
        RMC格式：
        $GNRMC,UTC,状态,纬度,N/S,经度,E/W,速度,航向,日期,...

        字段编号：
        0 = $GNRMC
        1 = UTC
        2 = 状态 A有效 / V无效
        3 = 纬度
        4 = N/S
        5 = 经度
        6 = E/W
    */

    if (GPS_GetField(line, 1, field, sizeof(field)))
        strncpy(utc, field, sizeof(utc) - 1);

    if (GPS_GetField(line, 2, field, sizeof(field)))
        status = field[0];

    if (GPS_GetField(line, 3, field, sizeof(field)))
        strncpy(lat_str, field, sizeof(lat_str) - 1);

    if (GPS_GetField(line, 4, field, sizeof(field)))
        ns = field[0];

    if (GPS_GetField(line, 5, field, sizeof(field)))
        strncpy(lon_str, field, sizeof(lon_str) - 1);

    if (GPS_GetField(line, 6, field, sizeof(field)))
        ew = field[0];

    if (strlen(utc) > 0)
        strncpy(gps_data.utc, utc, sizeof(gps_data.utc) - 1);

    gps_data.ns = ns;
    gps_data.ew = ew;

    if (status == 'A')
    {
        gps_data.valid = 1;
        gps_data.latitude = GPS_NmeaToDecimal(lat_str, ns);
        gps_data.longitude = GPS_NmeaToDecimal(lon_str, ew);
    }
    else
    {
        gps_data.valid = 0;
    }

    gps_data.last_update_ms = HAL_GetTick();
    gps_new_data = 1;
}


static uint8_t GPS_GetField(const char *sentence, uint8_t field_num, char *out, uint16_t out_len)
{
    uint8_t current_field = 0;
    uint16_t out_index = 0;
    const char *p = sentence;

    if (sentence == NULL || out == NULL || out_len == 0)
        return 0;

    out[0] = '\0';

    while (*p != '\0')
    {
        if (*p == '$')
        {
            p++;
            continue;
        }

        if (*p == ',' || *p == '*')
        {
            if (current_field == field_num)
            {
                out[out_index] = '\0';
                return 1;
            }

            current_field++;
            out_index = 0;
            p++;
            continue;
        }

        if (current_field == field_num)
        {
            if (out_index < out_len - 1)
            {
                out[out_index++] = *p;
            }
        }

        p++;
    }

    if (current_field == field_num)
    {
        out[out_index] = '\0';
        return 1;
    }

    return 0;
}


static float GPS_NmeaToDecimal(const char *nmea_value, char dir)
{
    float raw;
    int degree;
    float minute;
    float decimal;

    if (nmea_value == NULL || strlen(nmea_value) < 3)
        return 0.0f;

    raw = (float)atof(nmea_value);

    degree = (int)(raw / 100);
    minute = raw - degree * 100;

    decimal = degree + minute / 60.0f;

    if (dir == 'S' || dir == 'W')
        decimal = -decimal;

    return decimal;
}


static uint8_t GPS_ChecksumOK(const char *sentence)
{
    uint8_t checksum = 0;
    uint8_t received_checksum = 0;
    const char *p;
    const char *star;

    if (sentence == NULL)
        return 0;

    if (sentence[0] != '$')
        return 0;

    star = strchr(sentence, '*');

    if (star == NULL)
    {
        // 有些模块调试时可能不带校验，这里直接认为不合法
        return 0;
    }

    p = sentence + 1;

    while (p < star)
    {
        checksum ^= (uint8_t)(*p);
        p++;
    }

    received_checksum = (uint8_t)strtol(star + 1, NULL, 16);

    if (checksum == received_checksum)
        return 1;

    return 0;
}