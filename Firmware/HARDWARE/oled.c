#include "stm32f10x.h"
#include <string.h>
#include "board.h"
#include "i2c.h"
#include "oled.h"
#include "oled_font.h"

#define OLED_W        128
#define OLED_PAGES    8
#define ROW_H         12

static uint8_t fb[OLED_PAGES][OLED_W];
static uint8_t dirty;
static uint8_t initialized;
static uint32_t retry_ms;

static const uint8_t init_seq[] = {
    0x00,             /* 控制字节：后续为命令 */
    0xAE,             /* 关闭显示 */
    0x20, 0x02,       /* 页寻址，与 oled_write_page 的 B0..B7 命令一致 */
    0xB0,             /* 页地址 0 */
    0xC8,             /* COM 扫描方向 */
    0x00, 0x10,       /* 列地址 0 */
    0x40,             /* 起始行 0 */
    0x81, 0xCF,       /* 对比度 */
    0xA1,             /* 段重映射 */
    0xA6,             /* 正常显示 */
    0xA8, 0x3F,       /* 多路复用 64 */
    0xD3, 0x00,       /* 显示偏移 */
    0xD5, 0x80,       /* 时钟分频 */
    0xD9, 0xF1,       /* 预充电周期 */
    0xDA, 0x12,       /* COM 引脚配置 */
    0xDB, 0x40,       /* VCOMH */
    0x8D, 0x14,       /* 电荷泵使能 */
    0xAF              /* 开启显示 */
};

static uint8_t oled_write_page(uint8_t page)
{
    uint8_t cmd[4];
    uint8_t buf[OLED_W + 1];

    cmd[0] = 0x00;
    cmd[1] = (uint8_t)(0xB0 | page);
    cmd[2] = 0x00;
    cmd[3] = 0x10;
    if (I2C_WriteBytes(OLED_I2C, OLED_I2C_ADDR, cmd, 4)) {
        return 1;
    }

    buf[0] = 0x40;   /* 控制字节：数据 */
    memcpy(&buf[1], fb[page], OLED_W);
    return I2C_WriteBytes(OLED_I2C, OLED_I2C_ADDR, buf, OLED_W + 1);
}

static void set_pixel(uint8_t x, uint8_t y)
{
    if (x >= OLED_W || y >= OLED_PAGES * 8) {
        return;
    }
    fb[y >> 3][x] |= (uint8_t)(1 << (y & 7));
    dirty |= (uint8_t)(1 << (y >> 3));
}

static void draw_ascii(uint8_t x, uint8_t y, uint8_t idx)
{
    uint8_t r, b;

    for (r = 0; r < ROW_H; r++) {
        uint8_t bits = OLED_FontAscii6x12[idx][r];
        for (b = 0; b < 6; b++) {
            if (bits & (uint8_t)(0x20 >> b)) {
                set_pixel((uint8_t)(x + b), (uint8_t)(y + r));
            }
        }
    }
}

static void draw_zh(uint8_t x, uint8_t y, uint16_t code)
{
    uint8_t i, r, b;
    uint8_t found = 0;

    for (i = 0; i < OLED_FontZhCount; i++) {
        if (OLED_FontZhIndex[i] == code) {
            found = 1;
            break;
        }
    }

    if (!found) {
        /* 字库缺字时画一个方框，便于发现 */
        for (b = 0; b < 12; b++) {
            set_pixel((uint8_t)(x + b), y);
            set_pixel((uint8_t)(x + b), (uint8_t)(y + 11));
        }
        for (r = 0; r < 12; r++) {
            set_pixel(x, (uint8_t)(y + r));
            set_pixel((uint8_t)(x + 11), (uint8_t)(y + r));
        }
        return;
    }

    for (r = 0; r < ROW_H; r++) {
        uint16_t bits = OLED_FontZh12x12[i][r];
        for (b = 0; b < 12; b++) {
            if (bits & (uint16_t)(0x0800 >> b)) {
                set_pixel((uint8_t)(x + b), (uint8_t)(y + r));
            }
        }
    }
}

void OLED_Init(void)
{
    GPIO_InitTypeDef g;

    RCC_APB2PeriphClockCmd(OLED_GPIO_CLK, ENABLE);
    g.GPIO_Pin = OLED_SCL_PIN | OLED_SDA_PIN;
    g.GPIO_Mode = GPIO_Mode_AF_OD;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(OLED_GPIO_PORT, &g);
    I2C_BusInit(OLED_I2C, OLED_I2C_SPEED);

    OLED_Clear();
    initialized = 0;
    retry_ms = millis() - 1000UL;
    OLED_RefreshStep();
}

void OLED_Clear(void)
{
    memset(fb, 0, sizeof(fb));
    dirty = 0xFF;
}

void OLED_ShowString(uint8_t x, uint8_t row, const char *utf8)
{
    uint8_t px = x;
    uint8_t py = (uint8_t)(row * ROW_H);

    while (*utf8 != 0 && px < OLED_W) {
        uint8_t c = (uint8_t)*utf8;

        if (c < 0x80) {
            if (c >= 0x20 && c <= 0x7E) {
                draw_ascii(px, py, (uint8_t)(c - 0x20));
            }
            px += 6;
            utf8++;
        } else if ((c & 0xE0) == 0xE0 && utf8[1] != 0 && utf8[2] != 0) {
            uint16_t code = (uint16_t)(((c & 0x0F) << 12) |
                                       ((utf8[1] & 0x3F) << 6) |
                                       (utf8[2] & 0x3F));
            draw_zh(px, py, code);
            px += 12;
            utf8 += 3;
        } else {
            px += 6;   /* 非法字节跳过 */
            utf8++;
        }
    }
}

void OLED_RefreshStep(void)
{
    uint8_t p;

    if (dirty == 0) {
        return;
    }
    if (!initialized) {
        if (millis() - retry_ms < 1000UL) {
            return;
        }
        retry_ms = millis();
        if (I2C_WriteBytes(OLED_I2C, OLED_I2C_ADDR, init_seq, sizeof(init_seq))) {
            return;
        }
        initialized = 1;
        dirty = 0xFF;
    }
    for (p = 0; p < OLED_PAGES; p++) {
        if (dirty & (uint8_t)(1 << p)) {
            if (oled_write_page(p)) {
                initialized = 0;
                retry_ms = millis();
                return;
            }
            dirty &= (uint8_t)~(1 << p);
            return;   /* 每次只推一页 */
        }
    }
}
