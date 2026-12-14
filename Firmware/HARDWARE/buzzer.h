#ifndef __BUZZER_H
#define __BUZZER_H

#include <stdint.h>

void Buzzer_Init(void);
void Buzzer_Beep(uint16_t ms);      /* 单次短鸣，用于按键确认 */
void Buzzer_AlarmSet(uint8_t on);   /* 报警周期鸣叫开关 */
void Buzzer_Silence(void);         /* 消音时保留报警指示灯 */
void Buzzer_Tick(void);             /* 10 ms 调用一次 */

#endif
