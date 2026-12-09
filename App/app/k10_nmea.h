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
 * Mirrors the stock 8.02.16 parser (RMC 0x8019014, GSA 0x8018f08, GGA 0x8018e70):
 * RMC gives time, date, position, speed and course, GSA gives the fix type and
 * GGA gives satellites and altitude. Lines with a bad checksum are dropped.
 */

#ifndef APP_K10_NMEA_H
#define APP_K10_NMEA_H

#include <stdbool.h>
#include <stdint.h>

#define K10_NMEA_UNKNOWN 0xFFFFu    /* speed / course not available */

typedef struct {
    char     time[9];       /* hh:mm:ss */
    char     date[9];       /* dd/mm/yy */
    char     lat[13];       /* ddmm.mmmmm N */
    char     lon[14];       /* dddmm.mmmmm E */
    char     alt[9];        /* metres */
    char     sats[3];
    char     valid;         /* RMC status 'A' / 'V' */
    uint8_t  fix;           /* GSA fix type: 0 not seen, 1 none, 2 2D, 3 3D */
    uint16_t speed_dkmh;    /* 0.1 km/h, K10_NMEA_UNKNOWN without a valid RMC */
    uint16_t course;        /* degrees true 0..359, K10_NMEA_UNKNOWN when not reported */
    uint32_t sentences;     /* accepted RMC + GGA + GSA sentences */
    char     line[96];      /* line being assembled */
    uint8_t  line_len;
} k10_nmea_t;

void K10_NMEA_Reset(k10_nmea_t *n);
/* One received byte; a complete, checksum-valid sentence updates the fields. */
void K10_NMEA_Feed(k10_nmea_t *n, uint8_t c);

#define K10_NMEA_APRS_CSE_LEN 7u

/* APRS data extension "CCC/SSS" (course in degrees, 001-360, speed in knots,
 * APRS 1.0.1 chapter 7) written to out. Returns 7, or 0 when the speed or the
 * course is unknown or the speed rounds to 0 kn: a stationary station sends
 * no extension. */
uint8_t K10_NMEA_AprsCse(uint16_t speed_dkmh, uint16_t course, char out[K10_NMEA_APRS_CSE_LEN]);

#endif
