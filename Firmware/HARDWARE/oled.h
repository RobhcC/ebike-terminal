#ifndef __OLED_H
#define __OLED_H

#include <stdint.h>

void OLED_Init(void);
void OLED_Clear(void);

/* 在第 row 行（0..4，每行 12 像素）绘制 UTF-8 字符串，ASCII 半宽 6 像素、中文 12 像素 */
void OLED_ShowString(uint8_t x, uint8_t row, const char *utf8);

/* 推送一个脏页，需在主循环中反复调用 */
void OLED_RefreshStep(void);

#endif
