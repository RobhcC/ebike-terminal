#ifndef __BOARD_H
#define __BOARD_H

#include "stm32f10x.h"
#include <stdint.h>

/* 系统时钟：SystemInit 已将 PLL 配置为 72 MHz */
#define BOARD_SYSCLK_HZ        72000000UL

void     SysTick_Init(void);
uint32_t millis(void);

/* 调试串口 USART2：PA2 = TX，PA3 = RX */
#define DBG_USART              USART2
#define DBG_USART_CLK          RCC_APB1Periph_USART2
#define DBG_GPIO_PORT          GPIOA
#define DBG_GPIO_CLK           RCC_APB2Periph_GPIOA
#define DBG_TX_PIN             GPIO_Pin_2
#define DBG_RX_PIN             GPIO_Pin_3
#define DBG_BAUD               115200

/* GNSS 串口 USART1：PA9 = TX（预留配置指令），PA10 = RX */
#define GNSS_USART             USART1
#define GNSS_USART_CLK         RCC_APB2Periph_USART1
#define GNSS_GPIO_PORT         GPIOA
#define GNSS_GPIO_CLK          RCC_APB2Periph_GPIOA
#define GNSS_TX_PIN            GPIO_Pin_9
#define GNSS_RX_PIN            GPIO_Pin_10
#define GNSS_BAUD              9600

/* IMU：I2C1，PB6 = SCL，PB7 = SDA */
#define IMU_I2C                I2C1
#define IMU_GPIO_PORT          GPIOB
#define IMU_GPIO_CLK           RCC_APB2Periph_GPIOB
#define IMU_SCL_PIN            GPIO_Pin_6
#define IMU_SDA_PIN            GPIO_Pin_7
#define IMU_I2C_ADDR           0x68
#define IMU_I2C_SPEED          400000

/* OLED：I2C2，PB10 = SCL，PB11 = SDA */
#define OLED_I2C               I2C2
#define OLED_GPIO_PORT         GPIOB
#define OLED_GPIO_CLK          RCC_APB2Periph_GPIOB
#define OLED_SCL_PIN           GPIO_Pin_10
#define OLED_SDA_PIN           GPIO_Pin_11
#define OLED_I2C_ADDR          0x3C
#define OLED_I2C_SPEED         400000

/* 按键：PB12 = KEY1 布防/撤防，PB13 = KEY2 消音，按下接 GND */
#define KEY_GPIO_PORT          GPIOB
#define KEY_GPIO_CLK           RCC_APB2Periph_GPIOB
#define KEY1_PIN               GPIO_Pin_12
#define KEY2_PIN               GPIO_Pin_13

/* 蜂鸣器 PB14（高电平鸣叫），报警指示灯 PB15 */
#define BUZ_GPIO_PORT          GPIOB
#define BUZ_GPIO_CLK           RCC_APB2Periph_GPIOB
#define BUZ_PIN                GPIO_Pin_14
#define ALARM_LED_PIN          GPIO_Pin_15

/* IMU 采样周期 */
#define IMU_PERIOD_MS          10

#endif
