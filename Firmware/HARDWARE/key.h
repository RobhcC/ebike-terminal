#ifndef __KEY_H
#define __KEY_H

#include <stdint.h>

#define KEY1  0   /* 布防 / 撤防 */
#define KEY2  1   /* 消音 */

void    Key_Init(void);
void    Key_Scan(void);                 /* 10 ms 调用一次，完成消抖 */
uint8_t Key_GetEvent(uint8_t id);       /* 读取并清除一次按下事件 */

#endif
