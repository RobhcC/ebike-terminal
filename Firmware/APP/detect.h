#ifndef __DETECT_H
#define __DETECT_H

#include <stdint.h>

/* 门限参数（初值，需按实测标定，见方案设计 5.5 与 5.6） */
#define DET_THR_MG         40.0f    /* 疑似移动加速度阈值 mg */
#define DET_THR_DPS        15.0f    /* 疑似移动角速度阈值 °/s */
#define DET_T_SUS_MS       500UL    /* 疑似移动持续时间 */
#define DET_T_CALM_MS      5000UL   /* 恢复静止持续时间 */
#define DET_STILL_MG       10.0f    /* 静止判定加速度上限 */
#define DET_STILL_DPS      3.0f     /* 静止判定角速度上限 */
#define DET_TOUCH_MG       150.0f   /* 短时碰触峰值 */
#define DET_TOUCH_MS       300UL    /* 短时碰触持续上限 */
#define DET_BASE_SAMPLES   300      /* 基线样本数（3 s） */
#define DET_BASE_VAR_THR   25.0f    /* 基线采集期间 |a| 方差上限 mg² */
#define DET_VAR_WINDOW     50       /* 方差窗口样本数（0.5 s） */
#define DET_REF_K          10       /* 参考点有效定位次数 */
#define DET_D_THR_M        8.0f     /* 位移门限 m，由静置数据标定 */
#define DET_CNT_M          3        /* 连续超门限次数 */

#define DET_EVT_SUSPECT    0x01
#define DET_EVT_TOUCH      0x02
#define DET_EVT_CALM       0x04

/* ---- IMU 基线与疑似移动判定 ---- */
void     Detect_Init(void);
void     Detect_ResetBaseline(void);      /* 重新采集基线 */
uint8_t  Detect_BaselineReady(void);
void     Detect_FeedSample(const float acc_mg[3], const float gyro_dps[3], uint32_t now_ms);
void     Detect_SampleLost(void);         /* 中断连续判定，保留已完成的基线 */
uint8_t  Detect_IsMoving(void);           /* 当前连续扰动已达到疑似门限 */
uint8_t  Detect_TakeEvents(void);         /* 取走并清除事件标志 */
uint8_t  Detect_IsStill(void);            /* 最近一次采样是否静止 */
uint32_t Detect_StillMs(void);            /* 连续静止的时长 */
uint32_t Detect_BurstMs(void);            /* 最近一次扰动的持续时间 */
float    Detect_TouchPeak(void);          /* 最近一次短时碰触的加速度峰值 */
float    Detect_Da(void);
float    Detect_Dw(void);
float    Detect_Var(void);

/* ---- 停车参考点与位移 ---- */
void     Detect_RefReset(void);
void     Detect_RefFeed(int32_t lat_e7, int32_t lon_e7);   /* 每次有效定位调用 */
uint8_t  Detect_RefReady(void);
float    Detect_Displacement(int32_t lat_e7, int32_t lon_e7);

#endif
