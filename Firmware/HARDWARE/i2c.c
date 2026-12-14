#include "stm32f10x.h"
#include "i2c.h"

#define I2C_TIMEOUT   20000UL

static uint8_t i2c_wait_free(I2C_TypeDef *I2Cx)
{
    uint32_t t = I2C_TIMEOUT;

    while ((I2Cx->SR2 & I2C_SR2_BUSY) || (I2Cx->CR1 & I2C_CR1_STOP)) {
        if (--t == 0) {
            return 1;
        }
    }
    /* 上次 STOP 若超时，待总线恢复后再重置接收模式。 */
    if ((I2Cx->CR1 & (I2C_CR1_POS | I2C_CR1_ACK)) != I2C_CR1_ACK) {
        I2Cx->CR1 = (uint16_t)((I2Cx->CR1 & ~I2C_CR1_POS) | I2C_CR1_ACK);
    }
    return 0;
}

/* 只轮询 SR1，接收时不能让 I2C_CheckEvent 提前读 SR2 清掉 ADDR。 */
#define I2C_ERRORS (I2C_SR1_AF | I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_OVR)

static uint8_t i2c_wait(I2C_TypeDef *bus, uint16_t flag)
{
    uint32_t t = I2C_TIMEOUT;
    do {
        uint16_t sr = bus->SR1;
        if (sr & I2C_ERRORS) {
            break;
        }
        if (sr & flag) {
            return 0;
        }
    } while (--t);
    return 1;
}

static uint8_t i2c_finish(I2C_TypeDef *bus, uint8_t failed)
{
    uint32_t t = I2C_TIMEOUT;

    if (failed) {
        if (bus->SR2 & I2C_SR2_MSL) {
            bus->CR1 |= I2C_CR1_STOP;
        }
        bus->SR1 = (uint16_t)~I2C_ERRORS;
    }
    while (bus->CR1 & I2C_CR1_STOP) {
        if (--t == 0) {
            return 1;
        }
    }
    bus->CR1 = (uint16_t)((bus->CR1 & ~I2C_CR1_POS) | I2C_CR1_ACK);
    return failed;
}

/* board.h 保存的是 7 位地址，标准库只负责改写最低的读写位。 */
static uint8_t i2c_address(I2C_TypeDef *bus, uint8_t addr, uint8_t direction)
{
    I2C_GenerateSTART(bus, ENABLE);
    if (i2c_wait(bus, I2C_SR1_SB)) {
        return 1;
    }
    I2C_Send7bitAddress(bus, (uint8_t)(addr << 1), direction);
    return i2c_wait(bus, I2C_SR1_ADDR);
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

static uint8_t i2c_transmit(I2C_TypeDef *bus, uint8_t addr, const uint8_t *buf, uint16_t len)
{
    if (i2c_address(bus, addr, I2C_Direction_Transmitter)) {
        return 1;
    }
    (void)bus->SR2;    /* SR1 已在 i2c_wait 中读取，清 ADDR */
    while (len--) {
        if (i2c_wait(bus, I2C_SR1_TXE)) {
            return 1;
        }
        I2C_SendData(bus, *buf++);
    }
    return i2c_wait(bus, I2C_SR1_BTF);
}

uint8_t I2C_WriteBytes(I2C_TypeDef *bus, uint8_t addr, const uint8_t *buf, uint16_t len)
{
    if (!len || i2c_wait_free(bus)) {
        return 1;
    }
    if (i2c_transmit(bus, addr, buf, len)) {
        return i2c_finish(bus, 1);
    }
    bus->CR1 |= I2C_CR1_STOP;
    return i2c_finish(bus, 0);
}

/* STM32F1 AN2824：1、2 和多字节的应答与停止时序不同。
 * 只在紧邻的寄存器操作间屏蔽中断，所有轮询均在临界区外。 */
static uint8_t i2c_receive(I2C_TypeDef *bus, uint8_t *buf, uint16_t len)
{
    uint32_t mask = __get_PRIMASK();

    if (len == 1) {
        bus->CR1 &= (uint16_t)~I2C_CR1_ACK;
        __disable_irq();
        (void)bus->SR2;
        bus->CR1 |= I2C_CR1_STOP;
        __set_PRIMASK(mask);
    } else if (len == 2) {
        bus->CR1 |= I2C_CR1_POS;
        __disable_irq();
        (void)bus->SR2;
        bus->CR1 &= (uint16_t)~I2C_CR1_ACK;
        __set_PRIMASK(mask);
        if (i2c_wait(bus, I2C_SR1_BTF)) {
            return 1;
        }
        __disable_irq();
        bus->CR1 |= I2C_CR1_STOP;
        *buf++ = (uint8_t)bus->DR;
        __set_PRIMASK(mask);
    } else {
        (void)bus->SR2;
        while (len > 3) {
            if (i2c_wait(bus, I2C_SR1_RXNE)) {
                return 1;
            }
            *buf++ = (uint8_t)bus->DR;
            len--;
        }
        if (i2c_wait(bus, I2C_SR1_BTF)) {
            return 1;
        }
        bus->CR1 &= (uint16_t)~I2C_CR1_ACK;
        __disable_irq();
        *buf++ = (uint8_t)bus->DR;
        bus->CR1 |= I2C_CR1_STOP;
        *buf++ = (uint8_t)bus->DR;
        __set_PRIMASK(mask);
    }
    if (i2c_wait(bus, I2C_SR1_RXNE)) {
        return 1;
    }
    *buf = (uint8_t)bus->DR;
    return 0;
}

uint8_t I2C_ReadBytes(I2C_TypeDef *bus, uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len)
{
    if (!len || i2c_wait_free(bus)) {
        return 1;
    }
    if (i2c_transmit(bus, addr, &reg, 1) ||
        i2c_address(bus, addr, I2C_Direction_Receiver)) {
        return i2c_finish(bus, 1);
    }
    return i2c_finish(bus, i2c_receive(bus, buf, len));
}
