#include "stm32f10x.h"
#include "board.h"
#include "buzzer.h"

#define ALARM_PERIOD_MS   600
#define ALARM_ON_MS       300

static uint16_t beep_ms;
static uint16_t alarm_cnt;
static uint8_t  alarm_on;
static uint8_t  muted;

void Buzzer_Init(void)
{
    GPIO_InitTypeDef g;

    RCC_APB2PeriphClockCmd(BUZ_GPIO_CLK, ENABLE);
    g.GPIO_Pin = BUZ_PIN | ALARM_LED_PIN;
    g.GPIO_Mode = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BUZ_GPIO_PORT, &g);

    GPIO_WriteBit(BUZ_GPIO_PORT, BUZ_PIN, Bit_RESET);
    GPIO_WriteBit(BUZ_GPIO_PORT, ALARM_LED_PIN, Bit_RESET);
}

void Buzzer_Beep(uint16_t ms)
{
    beep_ms = ms;
}

void Buzzer_AlarmSet(uint8_t on)
{
    alarm_on = on;
    alarm_cnt = 0;
    muted = 0;
    beep_ms = 0;
    GPIO_WriteBit(BUZ_GPIO_PORT, BUZ_PIN, on ? Bit_SET : Bit_RESET);
    GPIO_WriteBit(BUZ_GPIO_PORT, ALARM_LED_PIN, on ? Bit_SET : Bit_RESET);
}

void Buzzer_Silence(void)
{
    muted = 1;
    GPIO_WriteBit(BUZ_GPIO_PORT, BUZ_PIN, Bit_RESET);
}

void Buzzer_Tick(void)
{
    uint8_t out = 0;

    if (beep_ms >= 10) {
        beep_ms -= 10;
        out = 1;
    } else {
        beep_ms = 0;
    }

    if (alarm_on) {
        alarm_cnt += 10;
        if (alarm_cnt >= ALARM_PERIOD_MS) {
            alarm_cnt = 0;
        }
        out = (alarm_cnt < ALARM_ON_MS) ? 1 : 0;
    }

    GPIO_WriteBit(BUZ_GPIO_PORT, BUZ_PIN, (out && !muted) ? Bit_SET : Bit_RESET);
    GPIO_WriteBit(BUZ_GPIO_PORT, ALARM_LED_PIN, out ? Bit_SET : Bit_RESET);
}
