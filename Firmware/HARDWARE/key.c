#include "stm32f10x.h"
#include "board.h"
#include "key.h"

#define KEY_DEBOUNCE_CNT   3   /* 连续 3 次（30 ms）一致才认可 */

typedef struct {
    uint8_t level;   /* 当前稳定电平：1 = 按下 */
    uint8_t cnt;     /* 变化计数 */
    uint8_t event;   /* 待取走的按下事件 */
} key_state_t;

static key_state_t keys[2];
static const uint16_t key_pins[2] = { KEY1_PIN, KEY2_PIN };

void Key_Init(void)
{
    GPIO_InitTypeDef g;

    RCC_APB2PeriphClockCmd(KEY_GPIO_CLK, ENABLE);
    g.GPIO_Pin = KEY1_PIN | KEY2_PIN;
    g.GPIO_Mode = GPIO_Mode_IPU;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(KEY_GPIO_PORT, &g);
}

void Key_Scan(void)
{
    uint8_t i;

    for (i = 0; i < 2; i++) {
        uint8_t now = (GPIO_ReadInputDataBit(KEY_GPIO_PORT, key_pins[i]) == Bit_RESET) ? 1 : 0;

        if (now != keys[i].level) {
            if (++keys[i].cnt >= KEY_DEBOUNCE_CNT) {
                keys[i].level = now;
                keys[i].cnt = 0;
                if (now) {
                    keys[i].event = 1;
                }
            }
        } else {
            keys[i].cnt = 0;
        }
    }
}

uint8_t Key_GetEvent(uint8_t id)
{
    uint8_t e;

    if (id > KEY2) {
        return 0;
    }
    e = keys[id].event;
    keys[id].event = 0;
    return e;
}
