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
 * AX.25 UI frames of the UV-K10 Pro resident APRS. See k10_aprs_frame.h.
 */

#include <string.h>
#include "app/k10_aprs_frame.h"
#include "app/k10_nmea.h"
#include "external/printf/printf.h"

#define INFO_MAX 90u
#define COMMENT  "APRS"

static uint8_t *put_addr(uint8_t *o, const char *call, uint8_t ssid, bool last)
{
    bool end = false;
    for (uint8_t i = 0; i < K10_APRS_CALL_LEN; i++) {
        if (!end && call[i] == 0)
            end = true;
        *o++ = (uint8_t)((end ? ' ' : call[i]) << 1);
    }
    *o++ = (uint8_t)(0x60u | (ssid << 1) | (last ? 1u : 0u));
    return o;
}

/* the digipeaters of each SIGNAL PATH: 1 = WIDE1-1, 2 = WIDE2-1, 3 = ARISS, 0 = none */
static const uint8_t kPath[K10_APRS_PATHS][2] = {
    {0, 0}, {1, 0}, {1, 2}, {2, 0}, {3, 0}
};

static uint8_t build(uint8_t *out, const k10_aprs_cfg_t *c, const char *dest, const char *info, uint8_t n)
{
    uint8_t *o = out;
    o = put_addr(o, dest, 0, false);
    o = put_addr(o, c->call, c->ssid, kPath[c->path][0] == 0);
    for (uint8_t i = 0; i < 2 && kPath[c->path][i]; i++) {
        const uint8_t d = kPath[c->path][i];
        const bool last = i == 1 || !kPath[c->path][1];
        if (d == 3)
            o = put_addr(o, "ARISS", 0, last);
        else
            o = put_addr(o, d == 1 ? "WIDE1" : "WIDE2", 1, last);
    }
    *o++ = 0x03;
    *o++ = 0xF0;
    memcpy(o, info, n);
    o += n;
    uint16_t crc = 0xFFFF;                      /* CRC-16/X.25 */
    for (const uint8_t *p = out; p < o; p++) {
        crc ^= *p;
        for (uint8_t b = 0; b < 8; b++)
            crc = (crc & 1u) ? (uint16_t)((crc >> 1) ^ 0x8408u) : (uint16_t)(crc >> 1);
    }
    crc ^= 0xFFFFu;
    *o++ = (uint8_t)crc;
    *o++ = (uint8_t)(crc >> 8);
    return (uint8_t)(o - out);
}

/* microdegrees -> whole degrees and hundredths of a minute */
static void split(int32_t v, uint32_t *deg, uint32_t *min100)
{
    const uint32_t a = (uint32_t)(v < 0 ? -v : v);
    *deg = a / 1000000u;
    *min100 = (a % 1000000u) * 6u / 1000u;
}

static uint8_t info_position(char *o, const k10_aprs_cfg_t *c, int32_t lat, int32_t lon,
                             uint16_t spd_dkmh, uint16_t crs)
{
    uint32_t ld, lm, od, om;
    char tab, code, cse[8];
    split(lat, &ld, &lm);
    split(lon, &od, &om);
    K10_Aprs_SymbolChars(c->symbol, &tab, &code);
    uint8_t n = (uint8_t)sprintf(o, "!%02u%02u.%02u%c%c%03u%02u.%02u%c%c", (unsigned)ld, (unsigned)(lm / 100),
                                 (unsigned)(lm % 100), lat < 0 ? 'S' : 'N', tab, (unsigned)od,
                                 (unsigned)(om / 100), (unsigned)(om % 100), lon < 0 ? 'W' : 'E', code);
    if (K10_NMEA_AprsCse(spd_dkmh, crs, cse)) {
        memcpy(o + n, cse, 7);
        n += 7;
    }
    return (uint8_t)(n + (uint8_t)sprintf(o + n, "%s", COMMENT));
}

/* Mic-E (APRS 1.0.1 chapter 10): latitude and the "Off Duty" message in the
 * destination, longitude, speed (knots) and course in the information field */
static uint8_t info_mice(char *dest, char *o, const k10_aprs_cfg_t *c, int32_t lat, int32_t lon,
                         uint16_t spd_dkmh, uint16_t crs)
{
    uint32_t ld, lm, od, om;
    char tab, code, cse[8];
    split(lat, &ld, &lm);
    split(lon, &od, &om);
    K10_Aprs_SymbolChars(c->symbol, &tab, &code);

    const uint8_t dig[6] = { (uint8_t)(ld / 10), (uint8_t)(ld % 10), (uint8_t)(lm / 1000),
                             (uint8_t)(lm / 100 % 10), (uint8_t)(lm / 10 % 10), (uint8_t)(lm % 10) };
    const bool flag[6] = { true, true, true, lat >= 0, od >= 100 || od < 10, lon < 0 };
    for (uint8_t i = 0; i < 6; i++)
        dest[i] = (char)('0' + dig[i] + (flag[i] ? 0x20 : 0));
    dest[6] = 0;

    uint32_t kn = 0, cs = 0;
    if (K10_NMEA_AprsCse(spd_dkmh, crs, cse)) {
        kn = ((uint32_t)spd_dkmh * 5400u + 50000u) / 100000u;
        cs = crs % 360u;
        if (kn > 799u) kn = 799u;
    }
    uint32_t lf;                                /* longitude degrees field */
    if (od >= 100)
        lf = od >= 110 ? od - 100 : od - 20;
    else
        lf = od < 10 ? od + 90 : od;
    const uint32_t mf = om / 100 < 10 ? om / 100 + 60 : om / 100;

    uint8_t n = 0;
    o[n++] = '`';
    o[n++] = (char)(lf + 28);
    o[n++] = (char)(mf + 28);
    o[n++] = (char)(om % 100 + 28);
    o[n++] = (char)(kn / 10 + 28);
    o[n++] = (char)(kn % 10 * 10 + cs / 100 + 28);
    o[n++] = (char)(cs % 100 + 28);
    o[n++] = code;
    o[n++] = tab;
    return (uint8_t)(n + (uint8_t)sprintf(o + n, "%s", COMMENT));
}

uint8_t K10_Aprs_FramePosition(uint8_t *out, const k10_aprs_cfg_t *c, int32_t lat, int32_t lon,
                               uint16_t spd_dkmh, uint16_t crs)
{
    char dest[8], info[INFO_MAX];
    if (c->pos_fmt == K10_APRS_FMT_MICE) {
        const uint8_t n = info_mice(dest, info, c, lat, lon, spd_dkmh, crs);
        return build(out, c, dest, info, n);
    }
    const uint8_t n = info_position(info, c, lat, lon, spd_dkmh, crs);
    return build(out, c, "APZK10", info, n);
}

uint8_t K10_Aprs_FrameMessage(uint8_t *out, const k10_aprs_cfg_t *c, const char *peer, const char *text, uint16_t id)
{
    char info[INFO_MAX];
    const uint8_t tl_to = (uint8_t)strlen(peer);
    uint8_t n = 0, tl = (uint8_t)strlen(text);
    info[n++] = ':';
    for (uint8_t i = 0; i < 9; i++)                 /* addressee, padded to 9 */
        info[n++] = i < tl_to ? peer[i] : ' ';
    info[n++] = ':';
    if (tl > K10_APRS_TEXT_MAX) tl = K10_APRS_TEXT_MAX;
    memcpy(info + n, text, tl);
    n = (uint8_t)(n + tl);
    if (id)
        n = (uint8_t)(n + (uint8_t)sprintf(info + n, "{%u", (unsigned)id));
    return build(out, c, "APZK10", info, n);
}
