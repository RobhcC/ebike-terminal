#include "stm32f10x.h"
#include "board.h"
#include "gnss.h"

#define RX_BUF_SIZE          512
#define LINE_MAX             96
#define FIELD_MAX            16

#define GNSS_HDOP_MAX        2.0f
#define GNSS_FIX_TIMEOUT_MS  5000UL

static volatile uint8_t  rx_buf[RX_BUF_SIZE];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;

static gnss_info_t info;
static uint8_t      gsa_seen;

static uint8_t hex_val(char c)
{
    if (c >= '0' && c <= '9') {
        return (uint8_t)(c - '0');
    }
    if (c >= 'A' && c <= 'F') {
        return (uint8_t)(c - 'A' + 10);
    }
    if (c >= 'a' && c <= 'f') {
        return (uint8_t)(c - 'a' + 10);
    }
    return 0xFF;
}

static uint32_t str_to_u32(const char *s)
{
    uint32_t v = 0;

    if (s == 0) {
        return 0;
    }
    while (*s >= '0' && *s <= '9') {
        v = v * 10 + (uint32_t)(*s - '0');
        s++;
    }
    return v;
}

static float str_to_float(const char *s)
{
    float v = 0.0f;
    float f = 0.1f;

    if (s == 0) {
        return 0.0f;
    }
    while (*s >= '0' && *s <= '9') {
        v = v * 10.0f + (float)(*s - '0');
        s++;
    }
    if (*s == '.') {
        s++;
        while (*s >= '0' && *s <= '9') {
            v += (float)(*s - '0') * f;
            f *= 0.1f;
            s++;
        }
    }
    return v;
}

/* NMEA 校验和：$ 与 * 之间全部字符异或 */
static uint8_t checksum_ok(const char *line)
{
    uint8_t sum = 0;
    const char *p = line + 1;

    while (*p != 0 && *p != '*') {
        sum ^= (uint8_t)*p++;
    }
    if (*p != '*' || p[1] == 0 || p[2] == 0) {
        return 0;
    }
    return (uint8_t)(sum == (uint8_t)((hex_val(p[1]) << 4) | hex_val(p[2])));
}

/* 按逗号切分字段，原地置 0 结尾 */
static uint8_t split_fields(char *s, char *f[], uint8_t max)
{
    uint8_t n = 0;

    f[n++] = s;
    while (*s != 0 && n < max) {
        if (*s == ',') {
            *s = 0;
            f[n++] = s + 1;
        } else if (*s == '*') {
            *s = 0;
            break;
        }
        s++;
    }
    return n;
}

static uint8_t type_is(const char *s, char a, char b, char c)
{
    return (uint8_t)(s[0] == a && s[1] == b && s[2] == c && s[3] == 0);
}

/* ddmm.mmmm / dddmm.mmmm 换算为 1e-7 度 */
static uint8_t parse_coord(const char *val, const char *hemi, int32_t *out_e7)
{
    uint32_t ip = 0, fp = 0;
    uint32_t deg, min_e5;
    uint8_t nd = 0, nf = 0;
    int32_t e7;
    const char *p = val;

    if (val == 0 || *val == 0) {
        return 0;
    }
    while (*p >= '0' && *p <= '9') {
        ip = ip * 10 + (uint32_t)(*p - '0');
        nd++;
        p++;
    }
    if (nd < 3) {
        return 0;
    }
    if (*p == '.') {
        p++;
        while (*p >= '0' && *p <= '9' && nf < 5) {
            fp = fp * 10 + (uint32_t)(*p - '0');
            nf++;
            p++;
        }
    }
    while (nf < 5) {
        fp *= 10;
        nf++;
    }

    deg = ip / 100;
    min_e5 = (ip % 100) * 100000UL + fp;
    if (min_e5 >= 6000000UL) {
        return 0;
    }
    e7 = (int32_t)(deg * 10000000UL + (min_e5 * 100UL) / 60UL);
    if (hemi != 0 && (*hemi == 'S' || *hemi == 'W')) {
        e7 = -e7;
    }
    *out_e7 = e7;
    return 1;
}

static void gnss_parse(char *line)
{
    char *f[FIELD_MAX];
    const char *type;
    uint8_t n;

    if (!checksum_ok(line)) {
        return;
    }
    n = split_fields(line, f, FIELD_MAX);
    if (n < 1) {
        return;
    }
    /* 语句标识至少 6 个字符，如 $GNGGA */
    if (f[0][3] == 0 || f[0][4] == 0 || f[0][5] == 0) {
        return;
    }
    type = f[0] + 3;
    info.rx_ms = millis();

    if (type_is(type, 'G', 'G', 'A') && n >= 9) {
        info.fix = (uint8_t)str_to_u32(f[6]);
        info.sats = (uint8_t)str_to_u32(f[7]);
        info.hdop = str_to_float(f[8]);
        if (info.fix >= 1) {
            int32_t lat, lon;
            if (parse_coord(f[2], f[3], &lat) && parse_coord(f[4], f[5], &lon)) {
                info.lat_e7 = lat;
                info.lon_e7 = lon;
                info.fix_ms = millis();
            }
        }
    } else if (type_is(type, 'R', 'M', 'C') && n >= 9) {
        if (f[2][0] == 'A') {
            int32_t lat, lon;
            if (parse_coord(f[3], f[4], &lat) && parse_coord(f[5], f[6], &lon)) {
                info.lat_e7 = lat;
                info.lon_e7 = lon;
                info.fix_ms = millis();
            }
            info.speed_mps = str_to_float(f[7]) * 0.514444f;
            info.course_deg = str_to_float(f[8]);
        }
    } else if (type_is(type, 'G', 'S', 'A') && n >= 3) {
        info.fix3d = (uint8_t)str_to_u32(f[2]);
        gsa_seen = 1;
    }
}

void GNSS_Init(void)
{
    GPIO_InitTypeDef g;
    USART_InitTypeDef u;
    NVIC_InitTypeDef n;

    RCC_APB2PeriphClockCmd(GNSS_GPIO_CLK | GNSS_USART_CLK, ENABLE);

    g.GPIO_Pin = GNSS_TX_PIN;
    g.GPIO_Mode = GPIO_Mode_AF_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GNSS_GPIO_PORT, &g);

    g.GPIO_Pin = GNSS_RX_PIN;
    g.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GNSS_GPIO_PORT, &g);

    u.USART_BaudRate = GNSS_BAUD;
    u.USART_WordLength = USART_WordLength_8b;
    u.USART_StopBits = USART_StopBits_1;
    u.USART_Parity = USART_Parity_No;
    u.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    u.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(GNSS_USART, &u);

    USART_ITConfig(GNSS_USART, USART_IT_RXNE, ENABLE);

    n.NVIC_IRQChannel = USART1_IRQn;
    n.NVIC_IRQChannelPreemptionPriority = 1;
    n.NVIC_IRQChannelSubPriority = 0;
    n.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&n);

    USART_Cmd(GNSS_USART, ENABLE);
}

void GNSS_RxIRQ(void)
{
    if (USART_GetITStatus(GNSS_USART, USART_IT_RXNE) != RESET) {
        uint8_t c = (uint8_t)USART_ReceiveData(GNSS_USART);
        uint16_t next = (uint16_t)((rx_head + 1) % RX_BUF_SIZE);

        if (next != rx_tail) {
            rx_buf[rx_head] = c;
            rx_head = next;
        }
    }
    /* 溢出时读一次数据寄存器以清除标志 */
    if (USART_GetFlagStatus(GNSS_USART, USART_FLAG_ORE) != RESET) {
        (void)USART_ReceiveData(GNSS_USART);
    }
}

void GNSS_Poll(void)
{
    static char line[LINE_MAX];
    static uint8_t len = 0;

    while (rx_tail != rx_head) {
        uint8_t c = rx_buf[rx_tail];

        rx_tail = (uint16_t)((rx_tail + 1) % RX_BUF_SIZE);

        if (c == '$') {                 /* 以 $ 重新同步 */
            len = 0;
            line[len++] = '$';
        } else if (c == '\r' || c == '\n') {
            if (len > 6) {
                line[len] = 0;
                gnss_parse(line);
            }
            len = 0;
        } else if (len > 0) {
            if (len < LINE_MAX - 1) {
                line[len++] = (char)c;
            } else {
                len = 0;                /* 语句过长，丢弃 */
            }
        }
    }
}

const gnss_info_t *GNSS_Info(void)
{
    return &info;
}

uint8_t GNSS_IsValid(void)
{
    if (info.fix < 1) {
        return 0;
    }
    if (gsa_seen && info.fix3d < 3) {
        return 0;
    }
    if (info.hdop > GNSS_HDOP_MAX) {
        return 0;
    }
    if ((millis() - info.fix_ms) > GNSS_FIX_TIMEOUT_MS) {
        return 0;
    }
    return 1;
}

void GNSS_FormatCoord(int32_t e7, uint8_t isLon, char *buf)
{
    uint32_t v, deg, frac, d;
    char *p = buf;
    uint8_t i;

    v = (e7 < 0) ? (uint32_t)(~e7 + 1) : (uint32_t)e7;
    deg = v / 10000000UL;
    frac = v % 10000000UL;

    if (isLon && deg < 100) {
        *p++ = '0';
    }
    if (deg >= 100) {
        *p++ = (char)('0' + deg / 100);
    }
    if (deg >= 10) {
        *p++ = (char)('0' + (deg / 10) % 10);
    }
    *p++ = (char)('0' + deg % 10);
    *p++ = '.';

    d = 100000UL;   /* 6 位小数 */
    for (i = 0; i < 6; i++) {
        *p++ = (char)('0' + (frac / d) % 10);
        d /= 10;
    }

    *p++ = (e7 < 0) ? (isLon ? 'W' : 'S') : (isLon ? 'E' : 'N');
    *p = 0;
}
