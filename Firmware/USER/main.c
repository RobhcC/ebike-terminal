#include "stm32f10x.h"
#include "board.h"
#include "debug.h"
#include "key.h"
#include "buzzer.h"
#include "oled.h"
#include "imu.h"
#include "gnss.h"
#include "state.h"

#define FW_VERSION  "1.0"

static volatile uint32_t sys_ms = 0;

/* 1 ms 时基 */
void SysTick_Init(void)
{
    SysTick_Config(BOARD_SYSCLK_HZ / 1000);
    NVIC_SetPriority(SysTick_IRQn, 3);
}

void SysTick_Handler(void)
{
    sys_ms++;
}

uint32_t millis(void)
{
    return sys_ms;
}

int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);
    SysTick_Init();
    Debug_Init();
    Key_Init();
    Buzzer_Init();
    OLED_Init();
    GNSS_Init();
    if (IMU_Init() != 0) {
        Debug_Printf("[t=%08lu] IMU_FAIL\r\n", millis());
    }
    State_Init();

    Debug_Printf("[t=%08lu] BOOT ver=%s\r\n", millis(), FW_VERSION);

    while (1) {
        GNSS_Poll();                 /* 取行并解析 NMEA */
        if (IMU_TakeTick()) {        /* TIM3 10 ms 节拍 */
            State_Tick10ms();
        }
        OLED_RefreshStep();          /* 每次最多推送 1 页，避免长时间占用总线 */
    }
}
