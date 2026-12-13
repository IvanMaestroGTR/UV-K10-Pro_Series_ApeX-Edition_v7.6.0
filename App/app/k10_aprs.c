/* UV-K10 Pro resident APRS, see k10_aprs.h. The log, the parsers, the distance
 * and the last-station rows come from the companion K10 BLE firmware
 * (app/k10_aprs.c there); the log moved from stock 0x22000 to its own ring
 * and records the direction. */
#include <string.h>
#include "app/k10_aprs.h"
#include "app/k10_aprs_rx.h"
#include "app/k10_clock.h"
#include "app/k10_gps.h"
#include "app/uart.h"
#include "apps/app_api.h"
#include "driver/py25q16.h"
#include "driver/system.h"
#include "external/printf/printf.h"
#include "functions.h"
#include "misc.h"
#include "ui/ui.h"

/* --------------------------------------------------------------------- log */
/* Own ring in the K10 data area: 0x0E1000 + (seq % 240) * 256, 15 sectors up
 * to 0x0EFFFF (user, 2026-12-09: 240 records rather than stock's 64). The
 * record layout is stock 8.02.16's (as the K10 BLE branch keeps it at stock
 * 0x22000); a frame we sent has 'T' in the first padding byte (stock: 0x00). */
#define LOG_BASE   0x0E1000u
#define LOG_SLOT   256u
#define LOG_SLOTS  240u
#define LOG_FRAME  (LOG_SLOT - 0x18u - 1u)

typedef struct __attribute__((packed)) {
    uint32_t seq;           /* 0, 1, 2 ... (0xFFFFFFFF = empty) */
    uint32_t utc;           /* Unix seconds, 0 without a clock */
    char     call[12];      /* source "CALL-SS" */
    uint8_t  dir;           /* 0x00 received (stock), 'T' sent */
    uint8_t  pad[3];        /* FF FF FF */
    uint8_t  frame[LOG_SLOT - 0x18u];   /* AX.25 without FCS, 0x00-terminated */
} log_rec_t;
_Static_assert(sizeof(log_rec_t) == LOG_SLOT, "log record must fill a 256 B slot");

static log_rec_t gRec;      /* the one record buffer: log, last stations, screens */
static uint32_t gLogSeq;    /* seq of the newest record */
static uint16_t gLogCount;
static bool     gOneshot;
static uint8_t  gView;      /* 1 a frame to pop up, 2 the viewer runs as a popup */
static uint16_t gViewAge;   /* 10 ms ticks a pending popup still waits for an idle radio */

static uint8_t addr_text(const uint8_t *a, char *o)
{
    uint8_t k = 0;
    for (uint8_t i = 0; i < 6; i++) {
        const char c = (char)(a[i] >> 1);
        if (c != ' ') o[k++] = c;
    }
    const uint8_t ssid = (a[6] >> 1) & 0x0F;
    if (ssid) {
        o[k++] = '-';
        if (ssid >= 10) o[k++] = '1';
        o[k++] = (char)('0' + ssid % 10);
    }
    o[k] = 0;
    return k;
}

void K10_APRS_Init(void)
{
    gLogSeq = 0;
    gLogCount = 0;
    bool any = false;
    for (uint16_t i = 0; i < LOG_SLOTS; i++) {
        uint32_t seq;
        PY25Q16_ReadBuffer(LOG_BASE + (uint32_t)i * LOG_SLOT, &seq, sizeof(seq));
        if (seq == 0xFFFFFFFFu || (seq % LOG_SLOTS) != i)
            continue;
        gLogCount++;
        if (!any || seq > gLogSeq) { gLogSeq = seq; any = true; }
    }
}

uint16_t K10_APRS_LogCount(void) { return gLogCount; }

void K10_APRS_Log(char dir, const uint8_t *f, uint16_t n)
{
    log_rec_t *const rp = &gRec;
    #define r (*rp)
    if (n < 16)
        return;
    memset(&r, 0xFF, sizeof(r));
    uint16_t k = 0;                         /* the frame is 0x00-terminated: cut at a 0x00 */
    while (k < n && k < LOG_FRAME && (k < 16 || f[k] != 0))
        k++;
    r.seq = gLogCount ? gLogSeq + 1u : 0u;
    r.utc = K10_Clock_Valid() ? K10_Clock_Utc() : 0;
    memset(r.call, 0, sizeof(r.call));
    addr_text(f + 7, r.call);
    r.dir = dir == 'T' ? (uint8_t)'T' : 0u;
    memcpy(r.frame, f, k);
    r.frame[k] = 0;
    const uint16_t slot = (uint16_t)(r.seq % LOG_SLOTS);
    /* entering a sector: erase it once (it holds the 16 oldest records when the
     * ring is full), every append is then a plain page program. Physical calls
     * without the sector cache: APRS TX / APRS RX log frames while they run,
     * and the cache is then their code (the log is above 0x20000: no bank map). */
    if ((slot % (4096u / LOG_SLOT)) == 0) {
        PY25Q16_SectorErasePhysical(LOG_BASE + (uint32_t)slot * LOG_SLOT);
        if (gLogCount > LOG_SLOTS - 4096u / LOG_SLOT)
            gLogCount = LOG_SLOTS - 4096u / LOG_SLOT;
    }
    PY25Q16_WriteBufferPhysical(LOG_BASE + (uint32_t)slot * LOG_SLOT, &r, sizeof(r));
    gLogSeq = r.seq;
    if (gLogCount < LOG_SLOTS) gLogCount++;
    #undef r
}

/* i = 0 is the newest record; frame without the terminating 0x00 */
static bool log_get(uint16_t i, log_rec_t *r, uint16_t *len)
{
    if (i >= gLogCount || i > gLogSeq)
        return false;
    const uint32_t seq = gLogSeq - i;
    PY25Q16_ReadBuffer(LOG_BASE + (seq % LOG_SLOTS) * LOG_SLOT, r, sizeof(*r));
    if (r->seq != seq)
        return false;
    uint16_t n = 0;
    while (n < LOG_FRAME && r->frame[n] != 0)
        n++;
    *len = n;
    return n >= 16;
}

/* ------------------------------------------------------------------ parse */
/* microdegrees, north / east positive */
static bool parse_plain(const char *s, int32_t *lat, int32_t *lon)
{
    for (int i = 0; i < 8; i++) if (!s[i]) return false;
    if (s[4] != '.' || (s[7] != 'N' && s[7] != 'S')) return false;
    if (s[14] != '.' || (s[17] != 'E' && s[17] != 'W')) return false;
    char t[19];
    memcpy(t, s, 18); t[18] = 0;
    for (int i = 0; i < 18; i++) if (t[i] == ' ') t[i] = '0';
    #define D(c) ((c) - '0')
    const int32_t la = (D(t[0]) * 10 + D(t[1])) * 1000000 +
        ((D(t[2]) * 1000 + D(t[3]) * 100 + D(t[5]) * 10 + D(t[6])) * 10000) / 60;
    const int32_t lo = (D(t[9]) * 100 + D(t[10]) * 10 + D(t[11])) * 1000000 +
        ((D(t[12]) * 1000 + D(t[13]) * 100 + D(t[15]) * 10 + D(t[16])) * 10000) / 60;
    #undef D
    *lat = t[7] == 'S' ? -la : la;
    *lon = t[17] == 'W' ? -lo : lo;
    return true;
}

static bool parse_compressed(const char *s, int32_t *lat, int32_t *lon)
{
    uint32_t y = 0, x = 0;
    for (int i = 1; i <= 4; i++) {
        if (s[i] < '!' || s[i] > '{' || s[i + 4] < '!' || s[i + 4] > '{') return false;
        y = y * 91 + (uint32_t)(s[i] - 33);
        x = x * 91 + (uint32_t)(s[i + 4] - 33);
    }
    const int32_t ly = (int32_t)(y / 380926u) * 1000000 + (int32_t)((y % 380926u) * 10000u / 380926u) * 100;
    const int32_t lx = (int32_t)(x / 190463u) * 1000000 + (int32_t)((x % 190463u) * 10000u / 190463u) * 100;
    *lat = 90000000 - ly;
    *lon = -180000000 + lx;
    return true;
}

static bool parse_mice(const uint8_t *dst, const char *info, uint16_t n, int32_t *lat, int32_t *lon)
{
    uint8_t d[6];
    for (int i = 0; i < 6; i++) {
        const char c = (char)(dst[i] >> 1);
        if (c >= '0' && c <= '9')      d[i] = (uint8_t)(c - '0');
        else if (c >= 'A' && c <= 'J') d[i] = (uint8_t)(c - 'A');
        else if (c >= 'P' && c <= 'Y') d[i] = (uint8_t)(c - 'P');
        else if (c == 'K' || c == 'L' || c == 'Z' || c == ' ') d[i] = 0;
        else return false;
    }
    const bool north = (char)(dst[3] >> 1) >= 'P';
    const bool lon100 = (char)(dst[4] >> 1) >= 'P';
    const bool west = (char)(dst[5] >> 1) >= 'P';
    const int32_t la = (d[0] * 10 + d[1]) * 1000000 +
        ((d[2] * 1000 + d[3] * 100 + d[4] * 10 + d[5]) * 10000) / 60;
    if (n < 4) return false;
    int deg = (uint8_t)info[1] - 28;
    if (lon100) deg += 100;
    if (deg >= 180 && deg <= 189) deg -= 80;
    else if (deg >= 190 && deg <= 199) deg -= 190;
    int min = (uint8_t)info[2] - 28;
    if (min >= 60) min -= 60;
    const int hun = (uint8_t)info[3] - 28;
    const int32_t lo = deg * 1000000 + ((min * 100 + hun) * 10000) / 60;
    *lat = north ? la : -la;
    *lon = west ? -lo : lo;
    return true;
}

static bool decode_pos(const uint8_t *f, uint16_t n, int32_t *lat, int32_t *lon)
{
    uint16_t p = 14;
    if (!(f[13] & 1)) {
        while (p + 7 <= n) { const bool last = f[p + 6] & 1; p += 7; if (last) break; }
    }
    p += 2;
    if (p >= n) return false;
    const char *info = (const char *)f + p;
    const uint16_t ilen = (uint16_t)(n - p);
    const char *pos = 0;
    switch (info[0]) {
        case '!': case '=': pos = info + 1; break;
        case '/': case '@': if (ilen > 8) pos = info + 8; break;
        case ';':           if (ilen > 18) pos = info + 18; break;
        case '`': case '\'': return parse_mice(f, info, ilen, lat, lon);
        default:  return false;
    }
    if (!pos || (uint16_t)(pos - info) + 10 > ilen)
        return false;
    if (pos[0] >= '0' && pos[0] <= '9')
        return (uint16_t)(pos - info) + 19 <= ilen && parse_plain(pos, lat, lon);
    return parse_compressed(pos, lat, lon);
}

/* --------------------------------------------------------------- distance */
static uint32_t isqrt(uint32_t v)
{
    uint32_t r = 0, b = 1u << 30;
    while (b > v) b >>= 2;
    while (b) { if (v >= r + b) { v -= r + b; r = (r >> 1) + b; } else r >>= 1; b >>= 2; }
    return r;
}

static int32_t cos_q15(int32_t lat_ude)
{
    if (lat_ude < 0) lat_ude = -lat_ude;
    const int32_t hi = (lat_ude / 1000) * 572;
    const int32_t x = hi / 1000 + ((hi % 1000) * 1000 + (lat_ude % 1000) * 572) / 1000000;
    const int32_t x2 = (x * x) >> 15;
    const int32_t x4 = (x2 * x2) >> 15;
    int32_t c = 32768 - x2 / 2 + x4 / 24 - ((x4 * x2) >> 15) / 720;
    return c < 0 ? 0 : c;
}

static void dist_bear(int32_t la1, int32_t lo1, int32_t la2, int32_t lo2, uint32_t *m, uint16_t *deg)
{
    const int32_t dy = (la2 - la1) / 100;
    int32_t dlo = lo2 - lo1;
    if (dlo > 180000000) dlo -= 360000000;
    if (dlo < -180000000) dlo += 360000000;
    const int32_t c = cos_q15((la1 + la2) / 2);
    const int32_t q = dlo / 100, aq = q < 0 ? -q : q;
    const int32_t lo = (aq & 0x7FFF) * c;
    const int32_t dx = q < 0 ? -((aq >> 15) * c + ((lo + 0x7FFF) >> 15)) : (aq >> 15) * c + (lo >> 15);
    const uint32_t ax = (uint32_t)(dx < 0 ? -dx : dx), ay = (uint32_t)(dy < 0 ? -dy : dy);
    uint32_t d4;
    if (ax < 46000u && ay < 46000u) d4 = isqrt(ax * ax + ay * ay);
    else d4 = isqrt((ax / 16) * (ax / 16) + (ay / 16) * (ay / 16)) * 16;
    *m = d4 * 11u + d4 * 1195u / 10000u;
    const uint32_t t = ax <= ay ? (ay ? ax * 1000u / ay : 0) : (ax ? ay * 1000u / ax : 0);
    const uint32_t corr = 156u * t / 10000u * (1000u - t) / 100u;
    const uint32_t big = ax <= ay ? ay : ax, sml = ax <= ay ? ax : ay;
    const uint32_t lin = big ? t * 45u + (sml * 1000u - t * big) * 45u / big : 0;
    const uint32_t a = ax <= ay ? lin + corr : 90000u - lin - corr;
    const uint32_t b = a / 1000u;
    if (dx >= 0 && dy >= 0)      *deg = (uint16_t)b;
    else if (dx >= 0 && dy < 0)  *deg = (uint16_t)(180u - b);
    else if (dx < 0 && dy < 0)   *deg = (uint16_t)(180u + b);
    else                         *deg = (uint16_t)((360u - b) % 360u);
}

static void dist_text(int32_t la, int32_t lo, char *dist)
{
    static const char *const cp[8] = { "N", "NE", "E", "SE", "S", "SW", "W", "NW" };
    int32_t ola, olo;
    dist[0] = 0;
    if (!K10_GPS_Pos(&ola, &olo) && !K10_GPS_PhonePos(&ola, &olo))
        return;                             /* no own position: no distance */
    uint32_t m; uint16_t deg;
    dist_bear(ola, olo, la, lo, &m, &deg);
    const char *c = cp[((deg + 22u) / 45u) % 8u];
    if (m < 1000u)          sprintf(dist, "%s%um", c, (unsigned)m);
    else if (m < 100000u)   sprintf(dist, "%s%u.%ukm", c, (unsigned)(m / 1000u), (unsigned)(m / 100u % 10u));
    else                    sprintf(dist, "%s%ukm", c, (unsigned)(m / 1000u));
}

/* ------------------------------------------- last two stations (main screen) */
static struct { bool seeded; uint8_t n; char call[2][12]; int32_t la[2], lo[2]; } gLast;

static void last_take(const char *call, int32_t la, int32_t lo)
{
    if (!gLast.n || strcmp(call, gLast.call[0]) != 0) {   /* a new station moves the newest down */
        memcpy(gLast.call[1], gLast.call[0], 12);
        gLast.la[1] = gLast.la[0]; gLast.lo[1] = gLast.lo[0];
        if (gLast.n < 2) gLast.n++;
    }
    strcpy(gLast.call[0], call);
    gLast.la[0] = la; gLast.lo[0] = lo;
}

bool K10_APRS_LastRow(uint8_t k, char *call, char *dist)
{
    if (!gLast.seeded) {                    /* after power-on: the two newest received */
        log_rec_t *const rp = &gRec;        /* stations with a position, from the log */
        #define r (*rp)
        gLast.seeded = true;
        uint16_t n;
        for (uint16_t i = 0; i < gLogCount && gLast.n < 2u && i < 64u; i++) {
            int32_t la, lo;
            if (!log_get(i, &r, &n))
                break;
            if (r.dir == 'T' || !decode_pos(r.frame, n, &la, &lo) ||
                (gLast.n && strcmp(r.call, gLast.call[0]) == 0))
                continue;
            memcpy(gLast.call[gLast.n], r.call, 11); gLast.call[gLast.n][11] = 0;
            gLast.la[gLast.n] = la; gLast.lo[gLast.n] = lo;
            gLast.n++;
        }
        #undef r
    }
    if (k >= gLast.n)
        return false;
    strcpy(call, gLast.call[k]);
    dist_text(gLast.la[k], gLast.lo[k], dist);
    return true;
}

/* ---------------------------------------------------------------------- RX */
void K10_APRS_Service10ms(void)
{
    if (gView == 1 && gViewAge && --gViewAge == 0)
        gView = 0;                          /* never idle in 10 s: no popup */
    const uint16_t n = ARX_Pending();       /* bytes with the 2 FCS bytes */
    if (!n)
        return;
    const uint8_t *f = ARX_Frame();
    if (n >= 18u) {
        const uint16_t len = (uint16_t)(n - 2u);
        UART_K10_ForwardAprs(f, len);       /* stock 0x02E1 to the phone */
        K10_APRS_Log('R', f, len);
        int32_t la, lo;
        if (decode_pos(f, len, &la, &lo)) {
            char c[12];
            addr_text(f + 7, c);
            last_take(c, la, lo);
        }
        gUpdateDisplay = true;              /* the main-screen lines */
        if (gScreenToDisplay == DISPLAY_MAIN) {
            gView = 1;                      /* the APRS Log app pops it up */
            gViewAge = 1000;
        }
    }
    ARX_Release();
}

/* ------------------------------------------------------ the app's services */
void K10_APRS_SetOneshot(bool on) { gOneshot = on; }

int K10_APRS_AppService(uint8_t op, void *p, uint16_t n)
{
    switch (op) {
    case APP_K10_APRS_POSITION: {           /* the position to send, per menu APRSPs */
        int32_t la, lo;
        app_gps_position_t *o = (app_gps_position_t *)p;
        const bool ok = gSetting_k10_aprs_pos == K10_APRS_POS_GNSS ? K10_GPS_Pos(&la, &lo)
                      : gSetting_k10_aprs_pos == K10_APRS_POS_BT   ? K10_GPS_PhonePos(&la, &lo)
                      : false;              /* FIX: the app keeps its stored position */
        if (!ok)
            return 0;
        o->lat_cas = la / 25 * 9 + (la % 25) * 9 / 25;      /* x 0.36 without overflow */
        o->lon_cas = lo / 25 * 9 + (lo % 25) * 9 / 25;
        return 1;
    }
    case APP_K10_APRS_LOG_TX:               /* a frame the app sent, without FCS */
        K10_APRS_Log('T', (const uint8_t *)p, n);
        return 1;
    case APP_K10_APRS_ONESHOT: {
        const bool o = gOneshot;
        gOneshot = false;
        return o;
    }
    case APP_K10_APRS_LOG_COUNT:
        return gLogCount;
    case APP_K10_APRS_LOG_GET: {            /* n = index, 0 = newest */
        app_k10_aprs_rec_t *o = (app_k10_aprs_rec_t *)p;
        uint16_t len;
        if (!log_get(n, &gRec, &len))
            return 0;
        memset(o, 0, sizeof(*o));
        if (gRec.utc)
            K10_Clock_ShortText(o->when, gRec.utc);
        o->dir = gRec.dir == 'T' ? 'T' : 'R';
        if (len > sizeof(o->frame)) len = sizeof(o->frame);
        o->len = len;
        memcpy(o->frame, gRec.frame, len);
        return 1;
    }
    case APP_K10_APRS_LOG_RX:               /* a frame the app decoded, without FCS */
        if (n < 16u)
            return 0;
        UART_K10_ForwardAprs((const uint8_t *)p, n);
        K10_APRS_Log('R', (const uint8_t *)p, n);
        return 1;
    case APP_K10_APRS_VIEW: {
        const bool v = gView == 2;
        gView = 0;
        return v;
    }
    }
    return 0;
}

/* ------------------------------------------------- the APRS Log app (popup) */
bool K10_APRS_ViewPending(void) { return gView == 1; }

void K10_APRS_ViewStart(bool popup)
{
    gView = popup ? 2 : 0;
}

void K10_APRS_ViewDone(void)
{
    gView = 0;
}

