/* Copyright 2026 N7SIX
 * https://github.com/n7six
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 *     Unless required by applicable law or agreed to in writing, software
 *     distributed under the License is distributed on an "AS IS" BASIS,
 *     WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 *     See the License for the specific language governing permissions and
 *     limitations under the License.
 *
 * UV-K10 Pro resident APRS receiver, set up as stock 8.02.16 does it (0x8017260):
 * TIM15 (48 MHz / 2 / 2500 = 9.6 kHz) triggers the ADC on channel 9 (the RX
 * audio, PB1) and DMA1 channel 1 collects the samples in a circular buffer. The
 * 10 ms service feeds them to the demodulator of k10_aprs_demod.c and sorts the
 * frames: messages for this station go to the SMS inbox (with the ack and auto
 * reply), everything else that passes FILTER to the info box; every decoded frame
 * is forwarded to a connected phone.
 *
 * The ADC is shared with the battery reading (channel 8, software trigger): board.c
 * calls K10_AprsRx_YieldAdc / K10_AprsRx_ResumeAdc around each of those conversions.
 * FILTER with every type off switches the receiver off.
 */

#include <string.h>
#include "app/k10_aprs.h"
#include "app/k10_aprs_demod.h"
#include "app/k10_clock.h"
#include "app/k10_gps.h"
#include "app/uart.h"
#include "audio.h"
#include "external/printf/printf.h"
#include "misc.h"
#ifndef K10_APRS_HOST                  /* the host test of the frame handling stubs the rest */
#include "functions.h"
#include "py32f0xx.h"
#include "py32f071_ll_adc.h"
#include "py32f071_ll_bus.h"
#include "py32f071_ll_dma.h"
#include "py32f071_ll_system.h"
#include "py32f071_ll_tim.h"

#define RING        192u               /* samples: 20 ms */
#define RX_DMA      LL_DMA_CHANNEL_1
#define ADC_CH_AUDIO 9u
#define SMP_POS_AUDIO 27u              /* SMPR3 field of channel 9 */
#define SMP_POS_BAT   24u              /* ... and of the battery channel 8 */

static uint16_t gRing[RING] __attribute__((aligned(4)));
static uint16_t gRd;
static bool     gOn, gSuspended;
static uint32_t gBatCr2, gBatSqr3, gBatSmpr3;   /* the battery conversion setup to give back */
static uint32_t gRxCr2, gRxSqr3, gRxSmpr3;      /* the audio setup */
#endif

#define SEEN         6u
static uint8_t  gUnread;
#ifndef K10_APRS_HOST
/* ----------------------------------------------------------- hardware */
static void hw_start(void)
{
    gBatCr2   = ADC1->CR2;
    gBatSqr3  = ADC1->SQR3;
    gBatSmpr3 = ADC1->SMPR3;
    gRxSqr3   = (gBatSqr3 & ~0x1Fu) | ADC_CH_AUDIO;
    gRxSmpr3  = (gBatSmpr3 & ~(7u << SMP_POS_AUDIO)) | (((gBatSmpr3 >> SMP_POS_BAT) & 7u) << SMP_POS_AUDIO);
    gRxCr2    = (gBatCr2 & ~ADC_CR2_EXTSEL) | LL_ADC_REG_TRIG_EXT_TIM15_TRGO | ADC_CR2_EXTTRIG | ADC_CR2_DMA;

    LL_APB1_GRP2_EnableClock(LL_APB1_GRP2_PERIPH_TIM15);
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_DMA1);
    LL_APB1_GRP2_EnableClock(LL_APB1_GRP2_PERIPH_SYSCFG);

    LL_DMA_DisableChannel(DMA1, RX_DMA);
    LL_DMA_InitTypeDef d;
    LL_DMA_StructInit(&d);
    d.Direction = LL_DMA_DIRECTION_PERIPH_TO_MEMORY;
    d.Mode = LL_DMA_MODE_CIRCULAR;
    d.PeriphOrM2MSrcAddress = (uint32_t)&ADC1->DR;
    d.PeriphOrM2MSrcIncMode = LL_DMA_PERIPH_NOINCREMENT;
    d.PeriphOrM2MSrcDataSize = LL_DMA_PDATAALIGN_HALFWORD;
    d.MemoryOrM2MDstAddress = (uint32_t)gRing;
    d.MemoryOrM2MDstDataSize = LL_DMA_MDATAALIGN_HALFWORD;
    d.MemoryOrM2MDstIncMode = LL_DMA_MEMORY_INCREMENT;
    d.NbData = RING;
    d.Priority = LL_DMA_PRIORITY_MEDIUM;
    LL_DMA_Init(DMA1, RX_DMA, &d);
    LL_SYSCFG_SetDMARemap(DMA1, RX_DMA, LL_SYSCFG_DMA_MAP_ADC1);

    ADC1->SQR3  = gRxSqr3;
    ADC1->SMPR3 = gRxSmpr3;
    ADC1->CR2   = gRxCr2;
    LL_DMA_EnableChannel(DMA1, RX_DMA);

    LL_TIM_SetPrescaler(TIM15, 1);
    LL_TIM_SetAutoReload(TIM15, 2499);
    LL_TIM_SetTriggerOutput(TIM15, LL_TIM_TRGO_UPDATE);
    LL_TIM_EnableCounter(TIM15);

    gRd = (uint16_t)((RING - LL_DMA_GetDataLength(DMA1, RX_DMA)) % RING);
}

static void hw_stop(void)
{
    LL_TIM_DisableCounter(TIM15);
    LL_DMA_DisableChannel(DMA1, RX_DMA);
    ADC1->CR2   = gBatCr2;
    ADC1->SQR3  = gBatSqr3;
    ADC1->SMPR3 = gBatSmpr3;
}

bool K10_AprsRx_YieldAdc(void)
{
    if (!gOn)
        return false;
    ADC1->CR2   = gBatCr2;
    ADC1->SQR3  = gBatSqr3;
    ADC1->SMPR3 = gBatSmpr3;
    return true;
}

void K10_AprsRx_ResumeAdc(void)
{
    ADC1->SQR3  = gRxSqr3;
    ADC1->SMPR3 = gRxSmpr3;
    ADC1->CR2   = gRxCr2;
}

void K10_AprsRx_Suspend(bool on)
{
    gSuspended = on;
    if (on && gOn) {
        hw_stop();
        gOn = false;
    }
}
#endif /* !K10_APRS_HOST */

/* ------------------------------------------------------------- frames */
static uint32_t gSec;                         /* seconds, from the 500 ms tick */
static struct { uint16_t h; uint32_t t; } gSeen[SEEN];
static char     gLastCall[10];
static int32_t  gLastLat, gLastLon;
static uint32_t gLastUtc;
static bool     gLastValid;
static char     gMsgSrc[10], gMsgId[6];       /* the last message stored, to skip repeats */
static struct { char peer[10]; char id[6]; uint8_t ack, reply, tries; } gPend;
static char     gReplyPeer[10];
static uint32_t gReplySec;

static void call_text(char *dst, const uint8_t *a)
{
    uint8_t n = 0;
    for (uint8_t i = 0; i < 6; i++) {
        const char c = (char)(a[i] >> 1);
        if (c != ' ')
            dst[n++] = c >= 0x20 && c < 0x7F ? c : '?';
    }
    const uint8_t ssid = (a[6] >> 1) & 15u;
    if (ssid)
        n = (uint8_t)(n + (uint8_t)sprintf(dst + n, "-%u", (unsigned)ssid));
    dst[n] = 0;
}

/* printable copy, at most max characters */
static void clean(char *dst, const uint8_t *s, uint16_t n, uint8_t max)
{
    uint8_t k = 0;
    for (uint16_t i = 0; i < n && k < max; i++)
        dst[k++] = (char)(s[i] >= 0x20 && s[i] < 0x7F ? s[i] : '.');
    dst[k] = 0;
}

static uint8_t classify(const uint8_t *i, uint16_t n)
{
    switch (i[0]) {
    case '!':  return n > 1 && i[1] == '!' ? K10_APRS_F_WX : K10_APRS_F_POS;
    case '=': case '/': case '@': return K10_APRS_F_POS;
    case '`': case '\'': case 0x1C: case 0x1D: return K10_APRS_F_MICE;
    case ':':  return K10_APRS_F_MSG;
    case ';':  return K10_APRS_F_OBJ;
    case ')':  return K10_APRS_F_ITEM;
    case '_': case '#': case '*': return K10_APRS_F_WX;
    case '$':  return n > 1 && (i[1] == 'G' || i[1] == 'B') ? K10_APRS_F_NMEA : K10_APRS_F_WX;
    case '>':  return K10_APRS_F_STAT;
    default:   return 0;
    }
}

static bool mic_bit(uint8_t c) { return c >= 0x50 || (c >= 0x41 && c <= 0x4B); }

/* Mic-E: latitude from the destination, longitude, speed and course from the
 * information field (APRS 1.0.1 chapter 10) */
static bool mice_decode(const uint8_t *f, const uint8_t *i, uint16_t n, int32_t *lat, int32_t *lon,
                        uint16_t *kn, uint16_t *crs)
{
    if (n < 9)
        return false;
    uint8_t c[6], d[6];
    for (uint8_t k = 0; k < 6; k++) {
        c[k] = (uint8_t)(f[k] >> 1);
        d[k] = c[k] >= '0' && c[k] <= '9' ? (uint8_t)(c[k] - '0')
             : c[k] >= 'A' && c[k] <= 'J' ? (uint8_t)(c[k] - 'A')
             : c[k] >= 'P' && c[k] <= 'Y' ? (uint8_t)(c[k] - 'P') : 0;
    }
    const uint32_t min100 = (uint32_t)(d[2] * 10 + d[3]) * 100u + (uint32_t)(d[4] * 10 + d[5]);
    int32_t a = (int32_t)((uint32_t)(d[0] * 10 + d[1]) * 1000000u + min100 * 1000u / 6u);
    *lat = mic_bit(c[3]) ? a : -a;

    uint32_t deg = (uint8_t)(i[1] - 28);
    if (mic_bit(c[4])) deg += 100;
    if (deg >= 190 && deg <= 199) deg -= 190;
    else if (deg >= 180 && deg <= 189) deg -= 80;
    uint32_t mn = (uint8_t)(i[2] - 28);
    if (mn >= 60) mn -= 60;
    const uint32_t hh = (uint8_t)(i[3] - 28);
    a = (int32_t)(deg * 1000000u + (mn * 100u + hh) * 1000u / 6u);
    *lon = mic_bit(c[5]) ? -a : a;

    uint32_t dc = (uint8_t)(i[5] - 28);
    uint32_t sp = (uint32_t)(uint8_t)(i[4] - 28) * 10u + dc / 10u;
    uint32_t cs = (dc % 10u) * 100u + (uint8_t)(i[6] - 28);
    if (sp >= 800) sp -= 800;
    if (cs >= 400) cs -= 400;
    *kn = (uint16_t)sp;
    *crs = (uint16_t)cs;
    return true;
}

/* uncompressed position after the data type (and a 7 character time stamp) */
static bool plain_decode(const uint8_t *i, uint16_t n, int32_t *lat, int32_t *lon)
{
    const uint8_t p = (i[0] == '!' || i[0] == '=') ? 1u : 8u;
    if (n < (uint16_t)(p + 18u))
        return false;
    char la[9], lo[10];
    memcpy(la, i + p, 8);
    la[8] = 0;
    memcpy(lo, i + p + 9, 9);
    lo[9] = 0;
    return K10_GPS_ParseAprs(la, lo, lat, lon);
}

static uint16_t crc16(const uint8_t *p, uint16_t n, uint16_t c)
{
    while (n--) {
        c ^= *p++;
        for (uint8_t b = 0; b < 8; b++)
            c = (c & 1u) ? (uint16_t)((c >> 1) ^ 0x8408u) : (uint16_t)(c >> 1);
    }
    return c;
}

/* the same station and information twice within two minutes (digipeaters) */
static bool seen_before(const char *src, const uint8_t *info, uint16_t n)
{
    const uint16_t h = crc16(info, n, crc16((const uint8_t *)src, (uint16_t)strlen(src), 0xFFFF));
    uint8_t oldest = 0;
    for (uint8_t k = 0; k < SEEN; k++) {
        if (gSeen[k].t && gSeen[k].h == h && gSec - gSeen[k].t < 120u)
            return true;
        if (gSeen[k].t < gSeen[oldest].t)
            oldest = k;
    }
    gSeen[oldest].h = h;
    gSeen[oldest].t = gSec ? gSec : 1u;
    return false;
}

static void store(uint8_t box, const char *peer, const char *text)
{
    k10_aprs_rec_t r;
    memset(&r, 0, sizeof(r));
    r.utc = K10_Clock_Utc();
    r.state = K10_APRS_REC_NEW;
    strncpy(r.peer, peer, sizeof(r.peer) - 1);
    strncpy(r.text, text, K10_APRS_TEXT_MAX);
    K10_Aprs_BoxAdd(box, &r);
}

/* a message: true when it was for this station (and is handled) */
static bool message(const char *src, const uint8_t *i, uint16_t n)
{
    if (n < 11 || i[10] != ':')
        return false;
    char addr[10], mine[10], text[K10_APRS_TEXT_MAX + 1], id[6] = "";
    uint8_t a = 9;
    while (a && i[a] == ' ') a--;                 /* i[1..9], trailing spaces cut */
    memcpy(addr, i + 1, a);
    addr[a] = 0;
    K10_Aprs_CallText(mine, gK10Aprs.call, gK10Aprs.ssid);
    if (!gK10Aprs.call[0] || strcmp(addr, mine) != 0)
        return false;

    uint16_t tl = (uint16_t)(n - 11u);
    for (uint16_t k = 0; k < tl; k++) {           /* "{id" at the end */
        if (i[11 + k] == '{') {
            clean(id, i + 12 + k, (uint16_t)(tl - k - 1u), 5);
            tl = k;
            break;
        }
    }
    clean(text, i + 11, tl, K10_APRS_TEXT_MAX);
    if (!strncmp(text, "ack", 3) || !strncmp(text, "rej", 3))
        return true;                              /* an answer to one of ours */

    const bool repeat = id[0] && !strcmp(src, gMsgSrc) && !strcmp(id, gMsgId);
    if (!repeat) {
        store(K10_APRS_BOX_IN, src, text);
        strcpy(gMsgSrc, src);
        strcpy(gMsgId, id);
        if (gUnread < 99) gUnread++;
        gBeepToPlay = BEEP_1KHZ_60MS_OPTIONAL;
        gUpdateDisplay = true;
    }
    if (gK10Aprs.sms_ack && id[0] && !gPend.ack) {
        strcpy(gPend.peer, src);
        strcpy(gPend.id, id);
        gPend.ack = (uint8_t)(1 + gK10Aprs.sms_delay * 2u);
        gPend.tries = 0;
    }
    if (gK10Aprs.sms_auto && !repeat && !gPend.reply &&
        !(gReplySec && !strcmp(gReplyPeer, src) && gSec - gReplySec < 600u)) {
        strcpy(gPend.peer, src);
        gPend.reply = (uint8_t)(1 + gK10Aprs.sms_delay * 2u);
        gPend.tries = 0;
    }
    return true;
}

static void on_frame(const uint8_t *f, uint16_t n)
{
    UART_K10_ForwardAprs(f, (uint16_t)(n - 2u));       /* the phone gets every frame */

    uint16_t e = 13;
    while (!(f[e] & 1u) && e + 7u < n - 2u)
        e += 7;
    const uint8_t *info = f + e + 3;
    const uint16_t il = (uint16_t)(n - 2u - (e + 3u));
    if (!il)
        return;
    const uint8_t type = classify(info, il);
    if (!type || !(gK10Aprs.filter & type))
        return;

    char src[10], text[K10_APRS_TEXT_MAX + 1];
    call_text(src, f + 7);
    if (type == K10_APRS_F_MSG && message(src, info, il))
        return;
    if (seen_before(src, info, il))
        return;

    int32_t lat = 0, lon = 0;
    uint16_t kn = 0, crs = 0;
    bool pos = false;
    if (type == K10_APRS_F_MICE && mice_decode(f, info, il, &lat, &lon, &kn, &crs)) {
        uint32_t la = (uint32_t)(lat < 0 ? -lat : lat), lo = (uint32_t)(lon < 0 ? -lon : lon);
        const uint32_t lm = (la % 1000000u) * 6u / 1000u, om = (lo % 1000000u) * 6u / 1000u;
        uint8_t k = (uint8_t)sprintf(text, "%02u%02u.%02u%c %03u%02u.%02u%c %ukn %u ", (unsigned)(la / 1000000u),
                                     (unsigned)(lm / 100), (unsigned)(lm % 100), lat < 0 ? 'S' : 'N',
                                     (unsigned)(lo / 1000000u), (unsigned)(om / 100), (unsigned)(om % 100),
                                     lon < 0 ? 'W' : 'E', (unsigned)kn, (unsigned)crs);
        if (il > 9 && k < K10_APRS_TEXT_MAX)
            clean(text + k, info + 9, (uint16_t)(il - 9u), (uint8_t)(K10_APRS_TEXT_MAX - k));
        pos = true;
    } else {
        clean(text, info, il, K10_APRS_TEXT_MAX);
        pos = type == K10_APRS_F_POS && plain_decode(info, il, &lat, &lon);
    }
    if (pos) {
        gLastLat = lat;
        gLastLon = lon;
        gLastUtc = K10_Clock_Utc();
        gLastValid = true;
        gUpdateDisplay = true;
    }
    strcpy(gLastCall, src);
    store(K10_APRS_BOX_INFO, src, text);
}

#ifndef K10_APRS_HOST
/* ------------------------------------------------------------ services */
void K10_AprsRx_Service10ms(void)
{
    bool want = gK10Aprs.filter != 0 && !gSuspended && gCurrentFunction != FUNCTION_TRANSMIT;
#ifdef ENABLE_FEAT_F4HWN_SLEEP
    want = want && !gWakeUp;
#endif
    if (want != gOn) {
        if (want) {
            K10_Demod_Reset(on_frame);
            hw_start();
        } else {
            hw_stop();
        }
        gOn = want;
    }
    if (!gOn)
        return;
    const uint16_t wr = (uint16_t)((RING - LL_DMA_GetDataLength(DMA1, RX_DMA)) % RING);
    while (gRd != wr) {
        K10_Demod_Feed((uint16_t)(gRing[gRd] & 0x0FFFu));
        gRd = (uint16_t)((gRd + 1u) % RING);
    }
}
#endif /* !K10_APRS_HOST */

/* delayed ack and auto reply, one frame per tick */
void K10_AprsRx_Tick500ms(void)
{
    static uint8_t half;
    if (++half >= 2) {
        half = 0;
        gSec++;
    }
    if (gPend.ack && --gPend.ack == 0) {
        char t[10];
        sprintf(t, "ack%s", gPend.id);
        if (K10_Aprs_SendTo(gPend.peer, t, 0) == K10_APRS_TX_BUSY && ++gPend.tries < 20)
            gPend.ack = 1;
        return;
    }
    if (gPend.reply && --gPend.reply == 0) {
        char t[K10_APRS_TEXT_MAX + 1];
        K10_Aprs_TextRead(K10_APRS_TXT_AUTO, t);
        const uint8_t rc = K10_Aprs_SendTo(gPend.peer, t, 0);
        if (rc == K10_APRS_TX_BUSY && ++gPend.tries < 20) {
            gPend.reply = 1;
        } else if (rc == K10_APRS_TX_OK) {
            strcpy(gReplyPeer, gPend.peer);
            gReplySec = gSec ? gSec : 1u;
        }
    }
}

uint8_t K10_AprsRx_Unread(void)
{
    return gUnread;
}

void K10_AprsRx_ClearUnread(void)
{
    gUnread = 0;
}

/* two lines for the main screen: "CALL  3m" and the position */
bool K10_AprsRx_LastLines(char call_line[22], char pos_line[22])
{
    if (!gLastCall[0])
        return false;
    const uint32_t now = K10_Clock_Utc();
    if (now > gLastUtc && gLastUtc)
        sprintf(call_line, "%s %um", gLastCall, (unsigned)((now - gLastUtc) / 60u));
    else
        strcpy(call_line, gLastCall);
    if (gLastValid) {
        uint32_t la = (uint32_t)(gLastLat < 0 ? -gLastLat : gLastLat);
        uint32_t lo = (uint32_t)(gLastLon < 0 ? -gLastLon : gLastLon);
        const uint32_t lm = (la % 1000000u) * 6u / 1000u, om = (lo % 1000000u) * 6u / 1000u;
        sprintf(pos_line, "%02u%02u.%02u%c %03u%02u.%02u%c", (unsigned)(la / 1000000u), (unsigned)(lm / 100),
                (unsigned)(lm % 100), gLastLat < 0 ? 'S' : 'N', (unsigned)(lo / 1000000u), (unsigned)(om / 100),
                (unsigned)(om % 100), gLastLon < 0 ? 'W' : 'E');
    } else {
        strcpy(pos_line, "NO FIX");
    }
    return true;
}
