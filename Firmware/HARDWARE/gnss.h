#ifndef __GNSS_H
#define __GNSS_H

#include <stdint.h>

typedef struct {
    int32_t  lat_e7;       /* 纬度，1e-7 度 */
    int32_t  lon_e7;       /* 经度，1e-7 度 */
    uint8_t  fix;          /* GGA 定位质量：0 无效，1 单点，2 差分 */
    uint8_t  fix3d;        /* GSA 定位类型：1 未定位，2 二维，3 三维 */
    uint8_t  sats;         /* 参与解算的卫星数 */
    float    hdop;
    float    speed_mps;
    float    course_deg;
    uint32_t fix_seq;      /* 同一 UTC 的定位只计一次 */
    uint32_t fix_ms;       /* 最近一次有效经纬度的时间 */
    uint32_t rx_ms;        /* 最近一次收到语句的时间 */
} gnss_info_t;

void                GNSS_Init(void);
void                GNSS_RxIRQ(void);      /* USART1 中断入口 */
void                GNSS_Poll(void);       /* 主循环调用：取行并解析 */
const gnss_info_t  *GNSS_Info(void);

/* 有效定位：三维定位、HDOP 不超限、5 s 内有新的定位 */
uint8_t             GNSS_IsValid(void);

/* 坐标格式化为 31.230418N / 121.473701E，buf 至少 12 字节 */
void                GNSS_FormatCoord(int32_t e7, uint8_t isLon, char *buf);

#endif
