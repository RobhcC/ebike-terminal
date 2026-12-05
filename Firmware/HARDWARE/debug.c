#include "stm32f10x.h"
#include <stdarg.h>
#include "board.h"
#include "debug.h"

typedef struct {
    char    *buf;    /* 非 NULL 时写入缓冲区，否则输出到调试串口 */
    uint16_t size;
    uint16_t len;
} fmt_out_t;

static void out_char(fmt_out_t *o, char c)
{
    if (o->buf != 0) {
        if (o->len + 1 < o->size) {
            o->buf[o->len] = c;
        }
        o->len++;
    } else {
        while (USART_GetFlagStatus(DBG_USART, USART_FLAG_TXE) == RESET) { }
        USART_SendData(DBG_USART, (uint16_t)c);
    }
}

static void out_num(fmt_out_t *o, uint32_t v, uint8_t base, uint8_t width, uint8_t zero, uint8_t neg)
{
    char tmp[12];
    uint8_t n = 0;

    if (v == 0) {
        tmp[n++] = '0';
    }
    while (v != 0) {
        uint8_t d = (uint8_t)(v % base);
        tmp[n++] = (char)((d < 10) ? ('0' + d) : ('a' + d - 10));
        v /= base;
    }
    if (neg) {
        tmp[n++] = '-';
    }
    while (n < width) {
        out_char(o, zero ? '0' : ' ');
        width--;
    }
    while (n > 0) {
        out_char(o, tmp[--n]);
    }
}

static void out_fixed(fmt_out_t *o, double v, uint8_t decimals)
{
    uint32_t scale = 1;
    uint32_t scaled;
    uint8_t i;

    if (v < 0) {
        out_char(o, '-');
        v = -v;
    }
    for (i = 0; i < decimals; i++) {
        scale *= 10;
    }
    scaled = (uint32_t)(v * (double)scale + 0.5);
    out_num(o, scaled / scale, 10, 0, 0, 0);
    if (decimals > 0) {
        out_char(o, '.');
        out_num(o, scaled % scale, 10, decimals, 1, 0);
    }
}

static void fmt_core(fmt_out_t *o, const char *fmt, va_list ap)
{
    while (*fmt != 0) {
        uint8_t zero = 0, width = 0, prec = 0, isLong = 0, neg = 0;
        uint32_t uv;

        if (*fmt != '%') {
            out_char(o, *fmt++);
            continue;
        }
        fmt++;

        if (*fmt == '0') {
            zero = 1;
            fmt++;
        }
        while (*fmt >= '0' && *fmt <= '9') {
            width = (uint8_t)(width * 10 + (*fmt - '0'));
            fmt++;
        }
        if (*fmt == '.') {
            fmt++;
            while (*fmt >= '0' && *fmt <= '9') {
                prec = (uint8_t)(prec * 10 + (*fmt - '0'));
                fmt++;
            }
        }
        if (*fmt == 'l') {
            isLong = 1;
            fmt++;
        }

        switch (*fmt) {
        case 'd':
        case 'i': {
            int32_t v = isLong ? (int32_t)va_arg(ap, long) : (int32_t)va_arg(ap, int);
            neg = (v < 0) ? 1 : 0;
            uv = (uint32_t)v;
            if (neg) {
                uv = ~uv + 1;
            }
            out_num(o, uv, 10, width, zero, neg);
            break;
        }
        case 'u':
            uv = isLong ? (uint32_t)va_arg(ap, unsigned long) : (uint32_t)va_arg(ap, unsigned int);
            out_num(o, uv, 10, width, zero, 0);
            break;
        case 'x':
            uv = isLong ? (uint32_t)va_arg(ap, unsigned long) : (uint32_t)va_arg(ap, unsigned int);
            out_num(o, uv, 16, width, zero, 0);
            break;
        case 'f':
            out_fixed(o, va_arg(ap, double), (prec == 0) ? 1 : prec);
            break;
        case 'c':
            out_char(o, (char)va_arg(ap, int));
            break;
        case 's': {
            const char *s = va_arg(ap, const char *);
            if (s == 0) {
                s = "(null)";
            }
            while (*s != 0) {
                out_char(o, *s++);
            }
            break;
        }
        case '%':
            out_char(o, '%');
            break;
        default:
            out_char(o, *fmt);
            break;
        }

        if (*fmt != 0) {
            fmt++;
        }
    }
}

void Debug_Init(void)
{
    GPIO_InitTypeDef g;
    USART_InitTypeDef u;

    RCC_APB2PeriphClockCmd(DBG_GPIO_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(DBG_USART_CLK, ENABLE);

    g.GPIO_Pin = DBG_TX_PIN;
    g.GPIO_Mode = GPIO_Mode_AF_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DBG_GPIO_PORT, &g);

    g.GPIO_Pin = DBG_RX_PIN;
    g.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(DBG_GPIO_PORT, &g);

    u.USART_BaudRate = DBG_BAUD;
    u.USART_WordLength = USART_WordLength_8b;
    u.USART_StopBits = USART_StopBits_1;
    u.USART_Parity = USART_Parity_No;
    u.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    u.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(DBG_USART, &u);
    USART_Cmd(DBG_USART, ENABLE);
}

void Debug_Printf(const char *fmt, ...)
{
    fmt_out_t o;
    va_list ap;

    o.buf = 0;
    o.size = 0;
    o.len = 0;
    va_start(ap, fmt);
    fmt_core(&o, fmt, ap);
    va_end(ap);
}

int Debug_Sprintf(char *buf, uint16_t size, const char *fmt, ...)
{
    fmt_out_t o;
    va_list ap;

    o.buf = buf;
    o.size = size;
    o.len = 0;
    va_start(ap, fmt);
    fmt_core(&o, fmt, ap);
    va_end(ap);

    if (size > 0) {
        buf[(o.len < size) ? o.len : (uint16_t)(size - 1)] = 0;
    }
    return (int)o.len;
}
