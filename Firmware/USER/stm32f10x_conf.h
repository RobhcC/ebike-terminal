#ifndef __STM32F10x_CONF_H
#define __STM32F10x_CONF_H

/* 本工程用到的标准外设库头文件 */
#include "stm32f10x_gpio.h"
#include "stm32f10x_i2c.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_tim.h"
#include "stm32f10x_usart.h"
#include "misc.h"

/* 标准外设库参数检查：默认关闭，定义 USE_FULL_ASSERT 后可启用 */
#ifdef USE_FULL_ASSERT
  #define assert_param(expr) ((expr) ? (void)0 : assert_failed((uint8_t *)__FILE__, __LINE__))
  void assert_failed(uint8_t *file, uint32_t line);
#else
  #define assert_param(expr) ((void)0)
#endif

#endif
