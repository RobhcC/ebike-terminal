#ifndef __I2C_H
#define __I2C_H

#include "stm32f10x.h"
#include <stdint.h>

/* 引脚由各外设驱动自行配置，这里只负责 I2C 外设 */
void    I2C_BusInit(I2C_TypeDef *I2Cx, uint32_t speed);
uint8_t I2C_WriteBytes(I2C_TypeDef *I2Cx, uint8_t addr, const uint8_t *buf, uint16_t len);
uint8_t I2C_ReadBytes(I2C_TypeDef *I2Cx, uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len);

#endif
