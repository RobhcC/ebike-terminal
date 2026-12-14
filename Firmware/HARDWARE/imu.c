#include "stm32f10x.h"
#include "board.h"
#include "i2c.h"
#include "imu.h"

/* MPU6050 寄存器 */
#define REG_SMPLRT_DIV    0x19
#define REG_CONFIG        0x1A
#define REG_GYRO_CONFIG   0x1B
#define REG_ACCEL_CONFIG  0x1C
#define REG_ACCEL_XOUT_H  0x3B
#define REG_PWR_MGMT_1    0x6B
#define REG_WHO_AM_I      0x75

#define ACC_LSB_PER_G     16384.0f   /* ±2 g */
#define GYRO_LSB_PER_DPS  131.0f     /* ±250 °/s */

static volatile uint8_t tick_pending;
static uint8_t configured;
static uint32_t last_attempt_ms;

static uint8_t imu_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2];

    buf[0] = reg;
    buf[1] = val;
    return I2C_WriteBytes(IMU_I2C, IMU_I2C_ADDR, buf, 2);
}

static uint8_t imu_read_reg(uint8_t reg, uint8_t *val)
{
    return I2C_ReadBytes(IMU_I2C, IMU_I2C_ADDR, reg, val, 1);
}

/* TIM3 定时 10 ms：APB1 分频不为 1 时定时器时钟为 2 倍 APB1，即 72 MHz */
static void imu_timer_init(void)
{
    TIM_TimeBaseInitTypeDef t;
    NVIC_InitTypeDef n;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    t.TIM_Prescaler = (uint16_t)(BOARD_SYSCLK_HZ / 1000000UL - 1);   /* 1 MHz 计数 */
    t.TIM_CounterMode = TIM_CounterMode_Up;
    t.TIM_Period = (uint16_t)(IMU_PERIOD_MS * 1000 - 1);
    t.TIM_ClockDivision = TIM_CKD_DIV1;
    t.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM3, &t);

    TIM_ClearITPendingBit(TIM3, TIM_IT_Update);
    TIM_ITConfig(TIM3, TIM_IT_Update, ENABLE);

    n.NVIC_IRQChannel = TIM3_IRQn;
    n.NVIC_IRQChannelPreemptionPriority = 2;
    n.NVIC_IRQChannelSubPriority = 0;
    n.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&n);

    TIM_Cmd(TIM3, ENABLE);
}

static uint8_t imu_configure(void)
{
    uint8_t who;

    last_attempt_ms = millis();
    if (imu_read_reg(REG_WHO_AM_I, &who) != 0) {
        return 1;
    }
    if (who != 0x68) {
        return 2;
    }

    if (imu_write_reg(REG_PWR_MGMT_1, 0x01) ||   /* 唤醒，时钟源取陀螺 X 轴 */
        imu_write_reg(REG_SMPLRT_DIV, 0x09) ||   /* 内部采样率 100 Hz */
        imu_write_reg(REG_CONFIG, 0x03) ||       /* DLPF 44 Hz */
        imu_write_reg(REG_GYRO_CONFIG, 0x00) ||  /* ±250 °/s */
        imu_write_reg(REG_ACCEL_CONFIG, 0x00)) { /* ±2 g */
        return 3;
    }
    configured = 1;
    return 0;
}

uint8_t IMU_Init(void)
{
    GPIO_InitTypeDef g;
    configured = 0;

    RCC_APB2PeriphClockCmd(IMU_GPIO_CLK, ENABLE);
    g.GPIO_Pin = IMU_SCL_PIN | IMU_SDA_PIN;
    g.GPIO_Mode = GPIO_Mode_AF_OD;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(IMU_GPIO_PORT, &g);
    I2C_BusInit(IMU_I2C, IMU_I2C_SPEED);

    imu_timer_init();

    return imu_configure();
}

uint8_t IMU_Read(int16_t acc[3], int16_t gyro[3])
{
    uint8_t b[14];
    uint8_t i;

    if (!configured) {
        if (millis() - last_attempt_ms >= 1000UL) {
            imu_configure();
        }
        return 1;   /* 重新唤醒后等下一拍再读 */
    }
    if (I2C_ReadBytes(IMU_I2C, IMU_I2C_ADDR, REG_ACCEL_XOUT_H, b, 14) != 0) {
        configured = 0;
        last_attempt_ms = millis();
        return 1;
    }
    for (i = 0; i < 3; i++) {
        acc[i] = (int16_t)((b[i * 2] << 8) | b[i * 2 + 1]);
    }
    for (i = 0; i < 3; i++) {
        gyro[i] = (int16_t)((b[8 + i * 2] << 8) | b[8 + i * 2 + 1]);
    }
    return 0;
}

void IMU_ToPhysical(const int16_t acc[3], const int16_t gyro[3], float acc_mg[3], float gyro_dps[3])
{
    uint8_t i;

    for (i = 0; i < 3; i++) {
        acc_mg[i] = (float)acc[i] * (1000.0f / ACC_LSB_PER_G);
        gyro_dps[i] = (float)gyro[i] / GYRO_LSB_PER_DPS;
    }
}

void IMU_TimerIRQ(void)
{
    if (TIM_GetITStatus(TIM3, TIM_IT_Update) != RESET) {
        TIM_ClearITPendingBit(TIM3, TIM_IT_Update);
        tick_pending = 1;
    }
}

uint8_t IMU_TakeTick(void)
{
    uint32_t mask = __get_PRIMASK();
    uint8_t pending;

    __disable_irq();
    pending = tick_pending;
    tick_pending = 0;
    __set_PRIMASK(mask);
    return pending;
}
