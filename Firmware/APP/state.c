#include "stm32f10x.h"
#include <math.h>
#include "board.h"
#include "debug.h"
#include "key.h"
#include "buzzer.h"
#include "oled.h"
#include "imu.h"
#include "gnss.h"
#include "detect.h"
#include "state.h"

#define ST_T_OBS_MS     60000UL   /* 观察时段 */
#define ST_T_LOC_MS     2000UL    /* 观察时段内取定位的间隔 */
#define ST_T_REC_MS     30000UL   /* 报警后恢复所需的静止时间 */
#define ST_STABLE_M     1.0f      /* 位移稳定判定 */
#define ST_STABLE_N     3         /* 连续稳定次数 */
#define ST_UI_MS        200UL     /* 显示刷新周期 */

#define ARM_STAGE_BASE   0   /* 采集 IMU 基线 */
#define ARM_STAGE_REF    1   /* 建立停车参考点 */
#define ARM_STAGE_READY  2   /* 基线与参考点就绪 */

static state_t  st;
static uint8_t  arm_stage;
static uint32_t suspect_ms;      /* 进入 SUSPECT 的时刻，用于计算报警时延 */
static uint32_t obs_ms;          /* 观察时段起点 */
static uint32_t loc_ms;          /* 上次取定位的时刻 */
static uint32_t ui_ms;
static uint32_t still_ms;        /* 连续静止的起点 */
static uint32_t last_fix_ms;     /* 已喂给参考点的定位时刻 */
static uint8_t  cnt;             /* 连续超门限次数 */
static uint8_t  stable_n;        /* 位移连续稳定次数 */
static uint8_t  silenced;
static uint8_t  invalid_logged;
static float    cur_d;
static float    last_d;

static const char *const state_text[] = { "撤防", "布防", "疑似", "报警" };

static void handle_keys(uint32_t now)
{
    if (Key_GetEvent(KEY1)) {
        if (st == STATE_IDLE) {
            st = STATE_ARMED;
            arm_stage = ARM_STAGE_BASE;
            Detect_ResetBaseline();
            Detect_RefReset();
            cnt = 0;
            stable_n = 0;
            invalid_logged = 0;
            cur_d = 0.0f;
            last_d = 0.0f;
            last_fix_ms = 0;
            still_ms = now;
            loc_ms = now;
            Buzzer_Beep(60);
            Debug_Printf("[t=%08lu] ARM  key1\r\n", now);
        } else {
            st = STATE_IDLE;
            silenced = 0;
            Buzzer_AlarmSet(0);
            Debug_Printf("[t=%08lu] DISARM  key1\r\n", now);
        }
    }

    if (Key_GetEvent(KEY2)) {
        if (st == STATE_ALARM && !silenced) {
            silenced = 1;
            Buzzer_AlarmSet(0);
            Debug_Printf("[t=%08lu] SILENCE key2\r\n", now);
        }
    }
}

/* 每次新的有效定位喂入参考点均值 */
static void feed_reference(void)
{
    const gnss_info_t *g = GNSS_Info();

    if (!GNSS_IsValid() || g->fix_ms == last_fix_ms) {
        return;
    }
    last_fix_ms = g->fix_ms;
    Detect_RefFeed(g->lat_e7, g->lon_e7);
}

static void enter_suspect(uint32_t now, uint8_t evt)
{
    st = STATE_SUSPECT;
    suspect_ms = now;
    obs_ms = now;
    loc_ms = now;
    cnt = 0;
    invalid_logged = 0;

    if (evt & DET_EVT_TOUCH) {
        Debug_Printf("[t=%08lu] TOUCH dA=%dmg dW=%ddps dur=%lums\r\n", now,
                     (int)Detect_Da(), (int)Detect_Dw(), Detect_BurstMs());
    } else {
        Debug_Printf("[t=%08lu] SUSPECT dA=%dmg dW=%ddps dur=%lums\r\n", now,
                     (int)Detect_Da(), (int)Detect_Dw(), Detect_BurstMs());
    }
}

static void enter_alarm(uint32_t now)
{
    st = STATE_ALARM;
    silenced = 0;
    stable_n = 0;
    last_d = cur_d;
    Buzzer_AlarmSet(1);
    Debug_Printf("[t=%08lu] ALARM MOVE d=%.1fm delay=%lums\r\n", now, cur_d, now - suspect_ms);
}

/* 布防状态下每 2 s 记录一次位移与位置，供显示和静置标定使用 */
static void armed_check(uint32_t now)
{
    const gnss_info_t *g = GNSS_Info();
    char la[12], lo[12];

    if (!GNSS_IsValid() || !Detect_RefReady()) {
        return;
    }
    cur_d = Detect_Displacement(g->lat_e7, g->lon_e7);
    GNSS_FormatCoord(g->lat_e7, 0, la);
    GNSS_FormatCoord(g->lon_e7, 1, lo);
    Debug_Printf("[t=%08lu] LOC d=%.1fm thr=%.1fm cnt=%d/%d lat=%s lon=%s\r\n",
                 now, cur_d, DET_D_THR_M, cnt, DET_CNT_M, la, lo);
}

/* 观察时段内每 2 s 用最新有效定位确认位移 */
static void suspect_check(uint32_t now)
{
    const gnss_info_t *g = GNSS_Info();

    if (GNSS_IsValid() && Detect_RefReady()) {
        invalid_logged = 0;
        cur_d = Detect_Displacement(g->lat_e7, g->lon_e7);
        if (cur_d > DET_D_THR_M) {
            if (cnt < 255) {
                cnt++;
            }
        } else {
            cnt = 0;
        }
        Debug_Printf("[t=%08lu] LOC d=%.1fm thr=%.1fm cnt=%d/%d\r\n", now, cur_d, DET_D_THR_M, cnt, DET_CNT_M);

        if (cnt >= DET_CNT_M) {
            enter_alarm(now);
        }
    } else if (!GNSS_IsValid() && !invalid_logged) {
        /* 定位无效时不做位移判决，状态停留在疑似 */
        invalid_logged = 1;
        Debug_Printf("[t=%08lu] GNSS_INVALID  (无有效定位，保持疑似)\r\n", now);
    }
}

/* 报警后：静止满 T_rec 且位移稳定，重新建立参考点回到布防 */
static void alarm_check(uint32_t now)
{
    const gnss_info_t *g = GNSS_Info();

    if (GNSS_IsValid() && Detect_RefReady()) {
        invalid_logged = 0;
        cur_d = Detect_Displacement(g->lat_e7, g->lon_e7);
        if (fabsf(cur_d - last_d) <= ST_STABLE_M) {
            if (stable_n < 255) {
                stable_n++;
            }
        } else {
            stable_n = 0;
        }
        last_d = cur_d;
    } else {
        stable_n = 0;
        if (!GNSS_IsValid() && !invalid_logged) {
            invalid_logged = 1;
            Debug_Printf("[t=%08lu] GNSS_INVALID  (无有效定位，保持报警)\r\n", now);
        }
    }

    if (Detect_IsStill() && (now - still_ms) >= ST_T_REC_MS && stable_n >= ST_STABLE_N) {
        Debug_Printf("[t=%08lu] RECOVER 静止%lus 重新建立参考点\r\n", now, (now - still_ms) / 1000);
        Buzzer_AlarmSet(0);
        silenced = 0;
        Detect_RefReset();
        arm_stage = ARM_STAGE_REF;
        cnt = 0;
        stable_n = 0;
        invalid_logged = 0;
        last_fix_ms = 0;
        st = STATE_ARMED;
    }
}

static void ui_update(void)
{
    const gnss_info_t *g = GNSS_Info();
    uint8_t valid = GNSS_IsValid();
    char buf[40];

    OLED_Clear();

    /* 行 1：状态与卫星数 */
    Debug_Sprintf(buf, sizeof(buf), "状态: %s 卫星%2d", state_text[st], g->sats);
    OLED_ShowString(0, 0, buf);

    /* 行 2：定位状态与 HDOP */
    if (valid) {
        int hd = (int)(g->hdop * 10.0f + 0.5f);
        Debug_Sprintf(buf, sizeof(buf), "定位: 有效 HDOP%d.%d", hd / 10, hd % 10);
    } else {
        Debug_Sprintf(buf, sizeof(buf), "定位: 无效 HDOP--");
    }
    OLED_ShowString(0, 1, buf);

    /* 行 3：经纬度或提示 */
    if (st == STATE_IDLE) {
        OLED_ShowString(0, 2, "按KEY1布防");
    } else if (st == STATE_ARMED && arm_stage == ARM_STAGE_BASE) {
        OLED_ShowString(0, 2, "等待静止");
    } else if (st == STATE_ARMED && arm_stage == ARM_STAGE_REF) {
        OLED_ShowString(0, 2, "建立参考点");
    } else if (valid && Detect_RefReady()) {
        char la[12], lo[12];
        GNSS_FormatCoord(g->lat_e7, 0, la);
        GNSS_FormatCoord(g->lon_e7, 1, lo);
        Debug_Sprintf(buf, sizeof(buf), "%s%s", la, lo);
        OLED_ShowString(0, 2, buf);
    } else if (st == STATE_SUSPECT || st == STATE_ALARM) {
        OLED_ShowString(0, 2, "IMU检出的疑似移动");
    } else {
        OLED_ShowString(0, 2, "搜星中");
    }

    /* 行 4：位移、门限与超门限计数 */
    if (st != STATE_IDLE && Detect_RefReady()) {
        Debug_Sprintf(buf, sizeof(buf), "位移%.1fm 门限%.1fm %d/%d", cur_d, DET_D_THR_M, cnt, DET_CNT_M);
        OLED_ShowString(0, 3, buf);
    } else if (st == STATE_ALARM && silenced) {
        OLED_ShowString(0, 3, "已消音");
    }

    /* 行 5：IMU 实时量 */
    if (st != STATE_IDLE) {
        int v = (int)(Detect_Var() * 100.0f + 0.5f);
        Debug_Sprintf(buf, sizeof(buf), "dA%dmg dW%ddps var%d.%02d",
                      (int)Detect_Da(), (int)Detect_Dw(), v / 100, v % 100);
        OLED_ShowString(0, 4, buf);
    }
}

void State_Init(void)
{
    st = STATE_IDLE;
    arm_stage = ARM_STAGE_BASE;
    cnt = 0;
    stable_n = 0;
    silenced = 0;
    invalid_logged = 0;
    cur_d = 0.0f;
    last_d = 0.0f;
    suspect_ms = 0;
    obs_ms = 0;
    loc_ms = 0;
    ui_ms = 0;
    still_ms = 0;
    last_fix_ms = 0;
}

state_t State_Get(void)
{
    return st;
}

void State_Tick10ms(void)
{
    uint32_t now = millis();
    uint8_t evt = 0;

    Key_Scan();
    Buzzer_Tick();
    handle_keys(now);

    if (st != STATE_IDLE) {
        int16_t acc[3], gyro[3];

        if (IMU_Read(acc, gyro) == 0) {
            float a[3], w[3];
            IMU_ToPhysical(acc, gyro, a, w);
            Detect_FeedSample(a, w, now);
        }
        evt = Detect_TakeEvents();
        if (!Detect_IsStill()) {
            still_ms = now;
        }
    }

    switch (st) {
    case STATE_IDLE:
        break;

    case STATE_ARMED:
        if (arm_stage == ARM_STAGE_BASE) {
            if (Detect_BaselineReady()) {
                arm_stage = ARM_STAGE_REF;
            }
        } else if (arm_stage == ARM_STAGE_REF) {
            if (Detect_RefReady()) {
                arm_stage = ARM_STAGE_READY;
            } else {
                feed_reference();
            }
        }
        if (arm_stage == ARM_STAGE_READY && (now - loc_ms) >= ST_T_LOC_MS) {
            loc_ms = now;
            armed_check(now);
        }
        if (evt & (DET_EVT_SUSPECT | DET_EVT_TOUCH)) {
            enter_suspect(now, evt);
        }
        break;

    case STATE_SUSPECT:
        if (now - loc_ms >= ST_T_LOC_MS) {
            loc_ms = now;
            suspect_check(now);
        }
        if (st == STATE_SUSPECT && cnt < DET_CNT_M &&
            ((evt & DET_EVT_CALM) || (now - obs_ms >= ST_T_OBS_MS))) {
            st = STATE_ARMED;   /* 未达报警条件，回到布防 */
        }
        break;

    case STATE_ALARM:
        if (now - loc_ms >= ST_T_LOC_MS) {
            loc_ms = now;
            alarm_check(now);
        }
        break;

    default:
        break;
    }

    if (now - ui_ms >= ST_UI_MS) {
        ui_ms = now;
        ui_update();
    }
}
