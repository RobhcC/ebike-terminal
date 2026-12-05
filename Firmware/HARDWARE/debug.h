#ifndef __DEBUG_H
#define __DEBUG_H

#include <stdint.h>

/* 调试串口输出，支持 %d %i %u %x %c %s %f %% 以及 0 填充宽度和 .N 小数位 */
void Debug_Init(void);
void Debug_Printf(const char *fmt, ...);

/* 同格式写入缓冲区，返回应写入长度（超出 size 时截断并以 0 结尾） */
int  Debug_Sprintf(char *buf, uint16_t size, const char *fmt, ...);

#endif
