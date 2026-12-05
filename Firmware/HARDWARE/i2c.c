#include "stm32f10x.h"
#include "i2c.h"

#define I2C_TIMEOUT   20000UL

static uint8_t i2c_wait_free(I2C_TypeDef *I2Cx)
{
    uint32_t t = I2C_TIMEOUT;

    while (I2Cx->SR2 & I2C_SR2_BUSY) {
        if (--t == 0) {
            return 1;
        }
    }
    return 0;
}

static uint8_t i2c_wait_event(I2C_TypeDef *I2Cx, uint32_t event)
{
    uint32_t t = I2C_TIMEOUT;

    while (!I2C_CheckEvent(I2Cx, event)) {
        if (--t == 0) {
            I2C_GenerateSTOP(I2Cx, ENABLE);
            I2C_AcknowledgeConfig(I2Cx, ENABLE);
            return 1;
        }
    }
    return 0;
}

void I2C_BusInit(I2C_TypeDef *I2Cx, uint32_t speed)
{
    I2C_InitTypeDef i;

    if (I2Cx == I2C1) {
        RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C1, ENABLE);
    } else {
        RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C2, ENABLE);
    }

    i.I2C_Mode = I2C_Mode_I2C;
    i.I2C_DutyCycle = I2C_DutyCycle_2;
    i.I2C_OwnAddress1 = 0x00;
    i.I2C_Ack = I2C_Ack_Enable;
    i.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    i.I2C_ClockSpeed = speed;
    I2C_Init(I2Cx, &i);
    I2C_Cmd(I2Cx, ENABLE);
}

uint8_t I2C_WriteBytes(I2C_TypeDef *I2Cx, uint8_t addr, const uint8_t *buf, uint16_t len)
{
    uint16_t i;

    if (i2c_wait_free(I2Cx)) {
        return 1;
    }
    I2C_GenerateSTART(I2Cx, ENABLE);
    if (i2c_wait_event(I2Cx, I2C_EVENT_MASTER_MODE_SELECT)) {
        return 1;
    }
    I2C_Send7bitAddress(I2Cx, addr, I2C_Direction_Transmitter);
    if (i2c_wait_event(I2Cx, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED)) {
        return 1;
    }
    for (i = 0; i < len; i++) {
        I2C_SendData(I2Cx, buf[i]);
        if (i2c_wait_event(I2Cx, I2C_EVENT_MASTER_BYTE_TRANSMITTED)) {
            return 1;
        }
    }
    I2C_GenerateSTOP(I2Cx, ENABLE);
    return 0;
}

uint8_t I2C_ReadBytes(I2C_TypeDef *I2Cx, uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len)
{
    uint16_t i;

    if (len == 0) {
        return 1;
    }
    if (i2c_wait_free(I2Cx)) {
        return 1;
    }

    /* 先写寄存器地址 */
    I2C_GenerateSTART(I2Cx, ENABLE);
    if (i2c_wait_event(I2Cx, I2C_EVENT_MASTER_MODE_SELECT)) {
        return 1;
    }
    I2C_Send7bitAddress(I2Cx, addr, I2C_Direction_Transmitter);
    if (i2c_wait_event(I2Cx, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED)) {
        return 1;
    }
    I2C_SendData(I2Cx, reg);
    if (i2c_wait_event(I2Cx, I2C_EVENT_MASTER_BYTE_TRANSMITTED)) {
        return 1;
    }

    /* 重复起始后读数据 */
    I2C_GenerateSTART(I2Cx, ENABLE);
    if (i2c_wait_event(I2Cx, I2C_EVENT_MASTER_MODE_SELECT)) {
        return 1;
    }
    I2C_Send7bitAddress(I2Cx, addr, I2C_Direction_Receiver);
    if (i2c_wait_event(I2Cx, I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED)) {
        return 1;
    }
    for (i = 0; i < len; i++) {
        if (i == len - 1) {
            I2C_AcknowledgeConfig(I2Cx, DISABLE);   /* 最后一字节不应答 */
            I2C_GenerateSTOP(I2Cx, ENABLE);
        }
        if (i2c_wait_event(I2Cx, I2C_EVENT_MASTER_BYTE_RECEIVED)) {
            I2C_AcknowledgeConfig(I2Cx, ENABLE);
            return 1;
        }
        buf[i] = I2C_ReceiveData(I2Cx);
    }
    I2C_AcknowledgeConfig(I2Cx, ENABLE);
    return 0;
}
