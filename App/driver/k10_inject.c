/* BLE module RAM injection through the ROM download mode, see k10_inject.h.
 * Command formats and timing as tested on a real module on 2026-12-07 (a host
 * script over the radio's USB bridge) and against the real ROM in an emulator.
 * Commands end with CR:
 * without it the ROM only acts on them when the next bytes come in. */
#include <string.h>
#include "k10_inject.h"

static const mi_io_t *io;
static char     rbuf[64];
static uint16_t rlen;

static void tx_str(const char *s)
{
    io->tx((const uint8_t *)s, (uint16_t)strlen(s));
}

static char *hexn(char *o, uint32_t v)                  /* lower case, no leading zeros */
{
    int i = 7;
    while (i > 0 && !((v >> (4 * i)) & 0xFu))
        i--;
    for (; i >= 0; i--) {
        const uint8_t d = (uint8_t)((v >> (4 * i)) & 0xFu);
        *o++ = (char)(d < 10 ? '0' + d : 'a' + d - 10);
    }
    *o = 0;
    return o;
}

static void flush_rx(void)
{
    while (io->rx() >= 0) {}
    rlen = 0;
    rbuf[0] = 0;
}

/* collects the module's answer until 'pat' (plus 'extra' characters after it);
 * false on timeout or "#ER" */
static bool wait_for(const char *pat, uint8_t extra, uint32_t ms)
{
    const uint32_t t0 = io->now_ms();
    for (;;) {
        const int c = io->rx();
        if (c < 0) {
            if (io->now_ms() - t0 >= ms)
                return false;
            io->delay_ms(1);
            continue;
        }
        if (c == 0)
            continue;                                   /* keeps strstr working */
        if (rlen >= sizeof(rbuf) - 1u) {                /* keep the newest part */
            memmove(rbuf, rbuf + 16, rlen - 16u);
            rlen = (uint16_t)(rlen - 16u);
        }
        rbuf[rlen++] = (char)c;
        rbuf[rlen] = 0;
        const char *f = strstr(rbuf, pat);
        if (f && strlen(f + strlen(pat)) >= extra)
            return true;
        if (strstr(rbuf, "#ER"))
            return false;
    }
}

/* the stock firmware's first frame after start: AB CD len16 20 03 .. */
static bool wait_boot(uint32_t ms)
{
    static const uint8_t pat[6] = { 0xAB, 0xCD, 0, 0, 0x20, 0x03 };
    uint8_t k = 0;
    const uint32_t t0 = io->now_ms();
    while (io->now_ms() - t0 < ms) {
        const int c = io->rx();
        if (c < 0) {
            io->delay_ms(1);
            continue;
        }
        if (k == 2 || k == 3 || (uint8_t)c == pat[k])  /* length: any */
            k++;
        else
            k = (uint8_t)c == pat[0] ? 1 : 0;
        if (k == sizeof(pat))
            return true;
    }
    return false;
}

static bool enter(void)
{
    io->power(false);
    io->delay_ms(600);
    io->baud(9600);
    flush_rx();
    io->power(true);
    const uint32_t t0 = io->now_ms();
    while (io->now_ms() - t0 < 3000u) {
        tx_str("UXTDWU");
        if (wait_for("cmd>>", 0, 20)) {
            io->delay_ms(200);
            io->baud(115200);                           /* the ROM has switched by itself */
            io->delay_ms(100);
            flush_rx();
            return true;
        }
    }
    return false;
}

static uint8_t run(const uint8_t *img, uint16_t len, uint32_t addr)
{
    if (!enter())
        return MI_NO_ROM;
    tx_str("rdrev+ ");
    if (!wait_for(">>:", 0, 600) || !strstr(rbuf, "6236RV06"))
        return MI_WRONG_CHIP;

    char c[40] = "uartrun 1 ", *p;
    p = hexn(c + 10, addr);
    p[0] = '\r'; p[1] = 0;
    flush_rx();
    tx_str(c);
    if (!wait_for("#OK>>:", 0, 1000))
        return MI_RUN_REFUSED;

    strcpy(c, "uartbin c0 ");
    p = hexn(c + 11, addr); *p++ = ' ';
    p = hexn(p, len);       *p++ = ' ';
    p = hexn(p, addr);
    p[0] = '\r'; p[1] = 0;
    flush_rx();
    tx_str(c);
    if (!wait_for("by hex mode:", 0, 1000))
        return MI_BIN_REFUSED;
    io->delay_ms(20);
    uint32_t sum = 0;
    for (uint16_t i = 0; i < len; i += 64u) {
        const uint16_t k = (uint16_t)(len - i < 64u ? len - i : 64u);
        io->tx(img + i, k);
        io->delay_ms(7);                                /* the ROM takes the bytes slowly */
    }
    for (uint16_t i = 0; i < len; i++)
        sum += img[i];
    if (!wait_for("checksum is: 0x", 8, 2000))
        return MI_CHECKSUM;
    const char *h = strstr(rbuf, "checksum is: 0x") + 15;
    uint32_t got = 0;
    for (uint8_t i = 0; i < 8; i++) {
        const char d = h[i];
        got = (got << 4) | (uint32_t)(d <= '9' ? d - '0' : (d | 0x20) - 'a' + 10);
    }
    if (got != sum)
        return MI_CHECKSUM;
    io->delay_ms(20);
    flush_rx();
    for (int i = 7; i >= 0; i--) {                      /* 8 hex digits, the ROM jumps after its #OK */
        const uint8_t d = (uint8_t)((sum >> (4 * i)) & 0xFu);
        c[7 - i] = (char)(d < 10 ? '0' + d : 'a' + d - 10);
    }
    c[8] = 0;
    tx_str(c);
    return wait_boot(2500) ? MI_OK : MI_NO_BOOT;
}

uint8_t MI_Run(const mi_io_t *p, const uint8_t *img, uint16_t len, uint32_t addr)
{
    io = p;
    if (len < 4u || len > MI_MAX_LEN || addr < MI_ADDR_LO || addr + len > MI_ADDR_HI || (addr & 3u))
        return MI_BAD_ARGS;
    const uint8_t r = run(img, len, addr);
    if (r != MI_OK) {       /* leave the module running stock (also when it went quiet after the jump) */
        io->baud(115200);
        io->power(false);
        io->delay_ms(600);
        io->power(true);
    }
    return r;
}
