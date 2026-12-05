#ifndef __STATE_H
#define __STATE_H

#include <stdint.h>

typedef enum {
    STATE_IDLE = 0,   /* 撤防 */
    STATE_ARMED,      /* 已布防 */
    STATE_SUSPECT,    /* IMU 检出疑似移动，等待位移确认 */
    STATE_ALARM       /* 位移确认，蜂鸣器报警 */
} state_t;

void    State_Init(void);
void    State_Tick10ms(void);   /* 10 ms 节拍调用 */
state_t State_Get(void);

#endif
