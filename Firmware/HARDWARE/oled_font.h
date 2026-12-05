#ifndef __OLED_FONT_H
#define __OLED_FONT_H

#include <stdint.h>

/* 由 tools/gen_font.ps1 生成：ASCII 6x12 与界面用到的中文 12x12 点阵 */
extern const uint8_t  OLED_FontAscii6x12[95][12];
extern const uint16_t OLED_FontZhIndex[];      /* 码点升序 */
extern const uint16_t OLED_FontZh12x12[][12];  /* 每行 12 位，高位在左 */
extern const uint8_t  OLED_FontZhCount;

#endif
