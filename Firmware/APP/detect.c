#include "stm32f10x.h"
#include <math.h>
#include "board.h"
#include "debug.h"
#include "gnss.h"
#include "detect.h"

#define M_PER_E7      0.01111949f     /* 1e-7 度对应的地面距离 m */
#define RAD_PER_E7    1.74532925e-9f  /* 1e-7 度对应的弧度 */
#define DT_MAX_MS     50UL            /* 单次采样间隔上限，防止卡顿后误判 */

/* IMU 基线 */
static uint8_t  base_state;           /* 0 未采集 1 采集中 2 已完成 */
static uint16_t base_n;
static float    base_acc_sum[3];
static float    base_gyro_sum[3];
static float    a0[3];
static float    w0[3];

/* 0.5 s 方差窗口 */
static float    var_buf[DET_VAR_WINDOW];
static uint8_t  var_idx;
static uint8_t  var_n;
static float    var_val;

/* 判定状态 */
static float    da;
static float    dw;
static uint8_t  still;
static uint8_t  evt_flags;
static uint32_t last_ms;
static uint32_t sus_ms;
static uint32_t calm_ms;
static uint32_t burst_ms;
static float    burst_peak;
static float    touch_peak;
static uint8_t  sus_fired;
static uint8_t  calm_fired;

/* 停车参考点 */
static uint8_t  ref_ready;
static uint8_t  ref_n;
static int64_t  ref_lat_sum;
static int64_t  ref_lon_sum;
static int32_t  ref_lat_e7;
static int32_t  ref_lon_e7;

void Detect_Init(void)
{
    Detect_ResetBaseline();
    Detect_RefReset();
}

void Detect_ResetBaseline(void)
{
    uint8_t i;

    var_idx = 0;
    var_n = 0;
    var_val = 0.0f;
    base_state = 1;
    base_n = 0;
    for (i = 0; i < 3; i++) {
        base_acc_sum[i] = 0.0f;
        base_gyro_sum[i] = 0.0f;
        a0[i] = 0.0f;
        w0[i] = 0.0f;
    }
    da = 0.0f;
    dw = 0.0f;
    still = 0;
    evt_flags = 0;
    sus_ms = 0;
    calm_ms = 0;
    burst_ms = 0;
    touch_peak = 0.0f;
    burst_peak = 0.0f;
    sus_fired = 0;
    calm_fired = 0;
    last_ms = 0;
}

uint8_t Detect_BaselineReady(void)
{
    return (uint8_t)(base_state == 2);
}

/* 丢样期间不能推定车辆仍在静止或连续移动。保留已完成的基线。 */
void Detect_SampleLost(void)
{
    if (!Detect_BaselineReady()) {
        Detect_ResetBaseline();
        return;
    }
    still = 0;
    sus_ms = calm_ms = 0;
    sus_fired = calm_fired = 0;
    burst_peak = 0.0f;
    evt_flags = 0;
}

uint8_t Detect_IsMoving(void)
{
    return sus_fired;
}

void Detect_FeedSample(const float acc_mg[3], const float gyro_dps[3], uint32_t now_ms)
{
    float amag, s = 0.0f, s2 = 0.0f, mean;
    uint32_t dt;
    uint8_t i;
    uint8_t over, is_still;

    dt = now_ms - last_ms;
    if (dt > DT_MAX_MS) {
        Detect_SampleLost();
        dt = IMU_PERIOD_MS;
    }
    last_ms = now_ms;

    /* |a| 及其 0.5 s 窗口方差 */
    amag = sqrtf(acc_mg[0] * acc_mg[0] + acc_mg[1] * acc_mg[1] + acc_mg[2] * acc_mg[2]);
    var_buf[var_idx] = amag;
    var_idx = (uint8_t)((var_idx + 1) % DET_VAR_WINDOW);
    if (var_n < DET_VAR_WINDOW) {
        var_n++;
    }
    for (i = 0; i < var_n; i++) {
        s += var_buf[i];
        s2 += var_buf[i] * var_buf[i];
    }
    mean = s / (float)var_n;
    var_val = s2 / (float)var_n - mean * mean;
    if (var_val < 0.0f) {
        var_val = 0.0f;
    }

    /* 基线采集：方差超限说明车还在晃，丢弃已累计样本重新采集 */
    if (base_state == 1) {
        if (var_val <= DET_BASE_VAR_THR) {
            for (i = 0; i < 3; i++) {
                base_acc_sum[i] += acc_mg[i];
                base_gyro_sum[i] += gyro_dps[i];
            }
            base_n++;
            if (base_n >= DET_BASE_SAMPLES) {
                for (i = 0; i < 3; i++) {
                    a0[i] = base_acc_sum[i] / (float)base_n;
                    w0[i] = base_gyro_sum[i] / (float)base_n;
                }
                base_state = 2;
                Debug_Printf("[t=%08lu] BASE_OK a0=(%d,%d,%d)mg w0=(%d,%d,%d)dps\r\n", now_ms,
                             (int)a0[0], (int)a0[1], (int)a0[2],
                             (int)w0[0], (int)w0[1], (int)w0[2]);
            }
        } else {
            base_n = 0;
            for (i = 0; i < 3; i++) {
                base_acc_sum[i] = 0.0f;
                base_gyro_sum[i] = 0.0f;
            }
        }
    }

    if (base_state != 2) {
        da = 0.0f;
        dw = 0.0f;
        still = 0;
        return;
    }

    /* 相对基线的变化量 */
    da = sqrtf((acc_mg[0] - a0[0]) * (acc_mg[0] - a0[0]) +
               (acc_mg[1] - a0[1]) * (acc_mg[1] - a0[1]) +
               (acc_mg[2] - a0[2]) * (acc_mg[2] - a0[2]));
    dw = sqrtf((gyro_dps[0] - w0[0]) * (gyro_dps[0] - w0[0]) +
               (gyro_dps[1] - w0[1]) * (gyro_dps[1] - w0[1]) +
               (gyro_dps[2] - w0[2]) * (gyro_dps[2] - w0[2]));

    over = (uint8_t)((da > DET_THR_MG) || (dw > DET_THR_DPS));
    is_still = (uint8_t)((da < DET_STILL_MG) && (dw < DET_STILL_DPS));
    still = is_still;

    /* 幅度 + 持续时间：达到 T_sus 判为疑似移动；短促而幅度大判为碰触 */
    if (over) {
        sus_ms += dt;
        burst_ms = sus_ms;
        if (da > burst_peak) {
            burst_peak = da;
        }
        if (sus_ms >= DET_T_SUS_MS && !sus_fired) {
            evt_flags |= DET_EVT_SUSPECT;
            sus_fired = 1;
        }
    } else {
        if (sus_ms > 0 && sus_ms < DET_TOUCH_MS && burst_peak > DET_TOUCH_MG) {
            touch_peak = burst_peak;
            evt_flags |= DET_EVT_TOUCH;
        }
        sus_ms = 0;
        burst_peak = 0.0f;
        sus_fired = 0;
    }

    if (is_still) {
        calm_ms += dt;
        if (calm_ms >= DET_T_CALM_MS && !calm_fired) {
            evt_flags |= DET_EVT_CALM;
            calm_fired = 1;
        }
    } else {
        calm_ms = 0;
        calm_fired = 0;
    }
}

uint8_t Detect_TakeEvents(void)
{
    uint8_t e = evt_flags;

    evt_flags = 0;
    return e;
}

uint8_t Detect_IsStill(void)
{
    return still;
}

uint32_t Detect_StillMs(void)
{
    return calm_ms;
}

uint32_t Detect_BurstMs(void)
{
    return burst_ms;
}

float Detect_TouchPeak(void)
{
    return touch_peak;
}

float Detect_Da(void)
{
    return da;
}

float Detect_Dw(void)
{
    return dw;
}

float Detect_Var(void)
{
    return var_val;
}

void Detect_RefReset(void)
{
    ref_ready = 0;
    ref_n = 0;
    ref_lat_sum = 0;
    ref_lon_sum = 0;
    ref_lat_e7 = 0;
    ref_lon_e7 = 0;
}

/* 在 ±180° 经线附近按最短经差展开，避免求均值时落到 0°。 */
static int32_t wrap_lon(int64_t lon)
{
    if (lon > 1800000000LL) {
        lon -= 3600000000LL;
    } else if (lon < -1800000000LL) {
        lon += 3600000000LL;
    }
    return (int32_t)lon;
}

void Detect_RefFeed(int32_t lat_e7, int32_t lon_e7)
{
    char la[12], lo[12];

    if (ref_ready) {
        return;
    }
    ref_lat_sum += lat_e7;
    if (!ref_n) {
        ref_lon_e7 = lon_e7;
    }
    ref_lon_sum += wrap_lon((int64_t)lon_e7 - ref_lon_e7);
    ref_n++;
    if (ref_n >= DET_REF_K) {
        ref_lat_e7 = (int32_t)(ref_lat_sum / ref_n);
        ref_lon_e7 = wrap_lon(ref_lon_e7 + ref_lon_sum / ref_n);
        ref_ready = 1;

        GNSS_FormatCoord(ref_lat_e7, 0, la);
        GNSS_FormatCoord(ref_lon_e7, 1, lo);
        Debug_Printf("[t=%08lu] REF_OK lat0=%s lon0=%s n=%d\r\n", millis(), la, lo, ref_n);
    }
}

uint8_t Detect_RefReady(void)
{
    return ref_ready;
}

float Detect_Displacement(int32_t lat_e7, int32_t lon_e7)
{
    float dlat = (float)(lat_e7 - ref_lat_e7) * M_PER_E7;
    float dlon = (float)wrap_lon((int64_t)lon_e7 - ref_lon_e7) * M_PER_E7;
    float c = cosf((float)ref_lat_e7 * RAD_PER_E7);

    return sqrtf(dlat * dlat + dlon * c * dlon * c);
}
