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
 * Hardware independent NMEA 0183 parser for the UV-K10 Pro GNSS module.
 * See k10_nmea.h.
 */

#include <string.h>
#include "app/k10_nmea.h"

static uint8_t hexval(char c)
{
    if (c >= '0' && c <= '9') return (uint8_t)(c - '0');
    if (c >= 'A' && c <= 'F') return (uint8_t)(c - 'A' + 10);
    return 0xFF;
}

/* Copy NMEA field n (0 = talker+type) of the line into dst. */
static void field(const char *line, unsigned n, char *dst, unsigned size)
{
    const char *p = line;
    while (n && *p) { if (*p++ == ',') n--; }
    unsigned i = 0;
    while (*p && *p != ',' && *p != '*' && i + 1 < size) dst[i++] = *p++;
    dst[i] = 0;
}

/* "123.456" -> 123456 for dec = 3; extra digits are cut, no sign, 0 if empty */
static uint32_t scaled(const char *s, unsigned dec)
{
    uint32_t v = 0;
    for (; *s >= '0' && *s <= '9'; s++)
        v = v * 10u + (uint32_t)(*s - '0');
    if (*s == '.') s++;
    for (; dec; dec--) {
        v *= 10u;
        if (*s >= '0' && *s <= '9') v += (uint32_t)(*s++ - '0');
    }
    return v;
}

/* "hhmmss..." -> "hh:mm:ss" (sep ':') or "ddmmyy" -> "dd/mm/yy" */
static void split3(char *dst, const char *f, char sep)
{
    dst[0] = f[0]; dst[1] = f[1]; dst[2] = sep;
    dst[3] = f[2]; dst[4] = f[3]; dst[5] = sep;
    dst[6] = f[4]; dst[7] = f[5]; dst[8] = 0;
}

/* "ddmm.mmmmm" + hemisphere letter -> "ddmm.mmmmm N" */
static void position(char *dst, unsigned size, const char *v, const char *hemi)
{
    unsigned n = (unsigned)strlen(v);
    if (n + 3 > size) return;
    memcpy(dst, v, n);
    dst[n] = ' ';
    dst[n + 1] = hemi[0] ? hemi[0] : '?';
    dst[n + 2] = 0;
}

static void parse_rmc(k10_nmea_t *n)
{
    char f[16], h[3];
    const char *l = n->line;

    field(l, 1, f, sizeof(f));
    if (strlen(f) >= 6)
        split3(n->time, f, ':');
    field(l, 2, f, sizeof(f));
    n->valid = f[0];
    field(l, 3, f, 11); field(l, 4, h, sizeof(h));
    if (f[0]) position(n->lat, sizeof(n->lat), f, h);
    field(l, 5, f, 12); field(l, 6, h, sizeof(h));
    if (f[0]) position(n->lon, sizeof(n->lon), f, h);
    field(l, 9, f, sizeof(f));
    if (strlen(f) >= 6)
        split3(n->date, f, '/');

    if (n->valid != 'A') {
        n->speed_dkmh = K10_NMEA_UNKNOWN;
        n->course = K10_NMEA_UNKNOWN;
    } else {
        field(l, 7, f, sizeof(f));      /* knots; 1 kn = 1.852 km/h */
        if (f[0]) {
            const uint32_t v = scaled(f, 2) * 1852u / 10000u;
            n->speed_dkmh = v < K10_NMEA_UNKNOWN ? (uint16_t)v : (uint16_t)(K10_NMEA_UNKNOWN - 1);
        } else {
            n->speed_dkmh = K10_NMEA_UNKNOWN;
        }
        field(l, 8, f, sizeof(f));      /* empty while standing still */
        n->course = f[0] ? (uint16_t)(scaled(f, 0) % 360u) : K10_NMEA_UNKNOWN;
    }
    n->sentences++;
}

static void parse_gga(k10_nmea_t *n)
{
    field(n->line, 7, n->sats, sizeof(n->sats));
    field(n->line, 9, n->alt, sizeof(n->alt));
    n->sentences++;
}

static void parse_gsa(k10_nmea_t *n)
{
    char f[4];
    field(n->line, 2, f, sizeof(f));
    if (f[0] >= '1' && f[0] <= '3') {
        n->fix = (uint8_t)(f[0] - '0');
        n->sentences++;
    }
}

static void parse_line(k10_nmea_t *n)
{
    /* checksum: "$....*hh" */
    char *star = strchr(n->line, '*');
    if (n->line[0] != '$' || !star || hexval(star[1]) > 15 || hexval(star[2]) > 15)
        return;
    uint8_t sum = 0;
    for (const char *p = n->line + 1; p < star; p++) sum ^= (uint8_t)*p;
    if (sum != (uint8_t)(hexval(star[1]) << 4 | hexval(star[2])))
        return;

    const char *type = n->line + 3;   /* skip "$GN" / "$GP" / "$BD" */
    if (memcmp(type, "RMC", 3) == 0)
        parse_rmc(n);
    else if (memcmp(type, "GGA", 3) == 0)
        parse_gga(n);
    else if (memcmp(type, "GSA", 3) == 0)
        parse_gsa(n);
}

void K10_NMEA_Reset(k10_nmea_t *n)
{
    memset(n, 0, sizeof(*n));
    n->speed_dkmh = K10_NMEA_UNKNOWN;
    n->course = K10_NMEA_UNKNOWN;
}

uint8_t K10_NMEA_AprsCse(uint16_t speed_dkmh, uint16_t course, char out[K10_NMEA_APRS_CSE_LEN])
{
    if (speed_dkmh == K10_NMEA_UNKNOWN || course == K10_NMEA_UNKNOWN)
        return 0;
    /* 0.1 km/h -> knots, rounded: x 0.05399568 */
    uint32_t kn = ((uint32_t)speed_dkmh * 5400u + 50000u) / 100000u;
    if (kn == 0)
        return 0;
    if (kn > 999u)
        kn = 999u;
    const unsigned c = (course % 360u) ? (course % 360u) : 360u;   /* 360 = north */
    out[0] = (char)('0' + c / 100u);
    out[1] = (char)('0' + c / 10u % 10u);
    out[2] = (char)('0' + c % 10u);
    out[3] = '/';
    out[4] = (char)('0' + kn / 100u);
    out[5] = (char)('0' + kn / 10u % 10u);
    out[6] = (char)('0' + kn % 10u);
    return K10_NMEA_APRS_CSE_LEN;
}

void K10_NMEA_Feed(k10_nmea_t *n, uint8_t c)
{
    if (c == '$') n->line_len = 0;
    if (c == '\r' || c == '\n') {
        if (n->line_len) {
            n->line[n->line_len] = 0;
            parse_line(n);
        }
        n->line_len = 0;
        return;
    }
    if (n->line_len < sizeof(n->line) - 1)
        n->line[n->line_len++] = (char)c;
}
