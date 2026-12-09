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
 *
 * GPS (Global Positioning System) support for the UV-K10 Pro radio.
 * Uses a CASIC AT6558-class GNSS module connected via USART1.
 *
 * Hardware (stock 8.02.16): module power = BK4829 GPIO6, NMEA on USART1
 * (PA9/PA10, shared with the K-port programming cable). The module talks at
 * 9600 baud (measured 2026-12-05: at 115200 only 0x00 bytes arrive, so no
 * sentence was ever parsed). Like stock, 1 s after power-on it gets
 * "$PCAS03,1,1,1,0,1,1,1,1*03" (no GSV, so 9600 is never full). USART1
 * goes back to 38400 for the K port when GPS is off.
 *
 * This is a modal status page opened with the K10 beacon key on the main
 * screen: GPS powered and USART1 at 9600 while it is open, RMC/GGA parsed
 * from the USART1 RX DMA ring, EXIT (or the beacon key again) leaves and
 * restores 38400 so the K-port programming protocol works again.
 * Soft power-off still works here through the SysTick fallback (board.c). */

#include <string.h>
#include "app/k10_gps.h"
#include "app/k10_nmea.h"
#include "app/k10_aprs.h"
#include "driver/bk4819.h"
#include "driver/keyboard.h"
#include "driver/st7565.h"
#include "driver/system.h"
#include "driver/uart.h"
#include "driver/si4732.h"
#include "external/printf/printf.h"
#include "misc.h"
#include "settings.h"
#include "ui/helper.h"
#include "ui/ui.h"
#include "py32f071_ll_dma.h"

#define GPS_DMA_CHANNEL LL_DMA_CHANNEL_2   /* same channel as driver/uart.c */

static k10_nmea_t gGps;
static bool       gSi;   /* Si4732 fitted (detected when the page opens) */

static void draw(bool on)
{
    char s[24];
    uint16_t v;
    const uint8_t ft = K10_GPS_FixType();
    UI_DisplayClear();
    (void)on;
    sprintf(s, "GPS %s  %s", gSetting_k10_gps ? "ON" : "PAGE",
            K10_GPS_HasFix() ? (ft == 3 ? "3D FIX" : ft == 2 ? "2D FIX" : "FIX")
                             : (gGps.sentences ? "NO FIX" : "--"));
    UI_PrintStringSmallBold(s, 0, 0, 0);
    sprintf(s, "UTC %s %s", gGps.time[0] ? gGps.time : "--:--:--", gGps.date);
    UI_PrintStringSmallNormal(s, 0, 0, 1);
    sprintf(s, "LAT %s", gGps.lat[0] ? gGps.lat : "-");
    UI_PrintStringSmallNormal(s, 0, 0, 2);
    sprintf(s, "LON %s", gGps.lon[0] ? gGps.lon : "-");
    UI_PrintStringSmallNormal(s, 0, 0, 3);
    sprintf(s, "ALT %sm SAT %s", gGps.alt[0] ? gGps.alt : "-", gGps.sats[0] ? gGps.sats : "-");
    UI_PrintStringSmallNormal(s, 0, 0, 4);
    if (K10_GPS_Speed(&v))
        sprintf(s, "SPD %u.%ukm/h", (unsigned)(v / 10), (unsigned)(v % 10));
    else
        strcpy(s, "SPD -");
    if (K10_GPS_Course(&v))
        sprintf(s + strlen(s), " CRS %03u", (unsigned)v);
    UI_PrintStringSmallNormal(s, 0, 0, 5);
    sprintf(s, "NMEA %u  SI4732 %s", (unsigned)gGps.sentences, gSi ? "YES" : "NO");
    UI_PrintStringSmallNormal(s, 0, 0, 6);
    UI_PrintStringSmallNormal(gSetting_k10_gps ? "* GPS OFF  EXIT" : "* GPS ON   EXIT", 0, 0, 7);
    ST7565_BlitFullScreen();
}

/* ---- background service: the "GPS" setting keeps the module on ---- */
static bool    gApplied;        /* hardware state currently applied */
static uint8_t gRd;             /* our read index in the USART1 RX DMA ring */

static void apply(bool on)
{
    if (on == gApplied)
        return;
    gApplied = on;
    K10_GpsPower(on);
    UART_SetBaudRate(on ? 9600 : 38400);     /* GPS 9600 / K-port programming 38400 */
    gRd = (uint8_t)(sizeof(UART_DMA_Buffer) - LL_DMA_GetDataLength(DMA1, GPS_DMA_CHANNEL));
    if (on)
        K10_NMEA_Reset(&gGps);
}

static void drain(void)
{
    const uint8_t wr = (uint8_t)(sizeof(UART_DMA_Buffer) - LL_DMA_GetDataLength(DMA1, GPS_DMA_CHANNEL));
    while (gRd != wr)
        K10_NMEA_Feed(&gGps, UART_DMA_Buffer[gRd++]);
}

void K10_GPS_SetEnabled(bool on)
{
    gSetting_k10_gps = on;
    apply(on);
}

/* GPS on and NMEA coming (status bar "G") */
bool K10_GPS_Active(void)
{
    return gApplied && gGps.sentences != 0;
}

/* RMC says valid and GSA (when seen) does not report "no fix", as stock */
bool K10_GPS_HasFix(void)
{
    return gApplied && gGps.valid == 'A' && gGps.fix != 1;
}

uint8_t K10_GPS_FixType(void)
{
    return gApplied ? gGps.fix : 0;
}

/* ground speed in 0.1 km/h (fix only) */
bool K10_GPS_Speed(uint16_t *dkmh)
{
    if (!K10_GPS_HasFix() || gGps.speed_dkmh == K10_NMEA_UNKNOWN)
        return false;
    *dkmh = gGps.speed_dkmh;
    return true;
}

/* course over ground in degrees (fix only, absent while standing still) */
bool K10_GPS_Course(uint16_t *deg)
{
    if (!K10_GPS_HasFix() || gGps.course == K10_NMEA_UNKNOWN)
        return false;
    *deg = gGps.course;
    return true;
}

uint8_t K10_GPS_AprsMotion(char out[7])
{
    uint16_t s, c;
    if (!K10_GPS_Speed(&s) || !K10_GPS_Course(&c))
        return 0;
    return K10_NMEA_AprsCse(s, c, out);
}

/* APRS position "ddmm.mmN" / "dddmm.mmE" from the last RMC (fix only) */
bool K10_GPS_AprsPos(char lat[9], char lon[10])
{
    if (!K10_GPS_HasFix() || strlen(gGps.lat) < 9 || strlen(gGps.lon) < 10)
        return false;
    /* gGps.lat = "ddmm.mmmm N", gGps.lon = "dddmm.mmmm E" */
    memcpy(lat, gGps.lat, 7);  lat[7] = gGps.lat[strlen(gGps.lat) - 1];  lat[8] = 0;
    memcpy(lon, gGps.lon, 8);  lon[8] = gGps.lon[strlen(gGps.lon) - 1];  lon[9] = 0;
    return lat[4] == '.' && lon[5] == '.';
}

/* own position in microdegrees (fix only) */
bool K10_GPS_Pos(int32_t *lat_ude, int32_t *lon_ude)
{
    char la[9], lo[10];
    if (!K10_GPS_AprsPos(la, lo))
        return false;
    return K10_GPS_ParseAprs(la, lo, lat_ude, lon_ude);
}

/* "ddmm.mmN" / "dddmm.mmE" -> microdegrees */
bool K10_GPS_ParseAprs(const char *la, const char *lo, int32_t *lat_ude, int32_t *lon_ude)
{
    if (la[4] != '.' || lo[5] != '.' || (la[7] != 'N' && la[7] != 'S') || (lo[8] != 'E' && lo[8] != 'W'))
        return false;
    #define D(c) ((c) - '0')
    int32_t a = (D(la[0]) * 10 + D(la[1])) * 1000000 + ((D(la[2]) * 1000 + D(la[3]) * 100 + D(la[5]) * 10 + D(la[6])) * 10000) / 60;
    int32_t b = (D(lo[0]) * 100 + D(lo[1]) * 10 + D(lo[2])) * 1000000 + ((D(lo[3]) * 1000 + D(lo[4]) * 100 + D(lo[6]) * 10 + D(lo[7])) * 10000) / 60;
    #undef D
    *lat_ude = la[7] == 'S' ? -a : a;
    *lon_ude = lo[8] == 'W' ? -b : b;
    return true;
}

/* UTC hh mm ss of the last RMC (fix only) */
bool K10_GPS_Utc(uint8_t hms[3])
{
    if (!K10_GPS_HasFix() || gGps.time[2] != ':')
        return false;
    hms[0] = (uint8_t)((gGps.time[0] - '0') * 10 + gGps.time[1] - '0');
    hms[1] = (uint8_t)((gGps.time[3] - '0') * 10 + gGps.time[4] - '0');
    hms[2] = (uint8_t)((gGps.time[6] - '0') * 10 + gGps.time[7] - '0');
    return true;
}

/* Unix seconds from the last RMC (fix, date and time) */
bool K10_GPS_Epoch(uint32_t *t)
{
    uint8_t hms[3];
    if (!K10_GPS_Utc(hms) || gGps.date[2] != '/' || gGps.date[5] != '/')
        return false;
    uint32_t d = (uint32_t)((gGps.date[0] - '0') * 10 + gGps.date[1] - '0');
    uint32_t m = (uint32_t)((gGps.date[3] - '0') * 10 + gGps.date[4] - '0');
    int32_t  y = 2000 + (gGps.date[6] - '0') * 10 + gGps.date[7] - '0';
    if (m < 1 || m > 12 || d < 1 || d > 31 || y < 2024)
        return false;
    y -= m <= 2;
    const uint32_t yoe = (uint32_t)(y - 2000);            /* era 5 starts in 2000 */
    const uint32_t doy = (153 * (m > 2 ? m - 3 : m + 9) + 2) / 5 + d - 1;
    const uint32_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    const uint32_t days = 5u * 146097u + doe - 719468u;
    *t = days * 86400u + hms[0] * 3600u + hms[1] * 60u + hms[2];
    return true;
}

void K10_GPS_Service10ms(void)
{
    static uint8_t boot;
    const bool was = gApplied;
#ifdef ENABLE_FEAT_F4HWN_SLEEP
    apply(gSetting_k10_gps && !gWakeUp);      /* follows the menu / side-key setting, off in deep sleep */
#else
    apply(gSetting_k10_gps);      /* follows the menu / side-key setting */
#endif
    if (gApplied && !was)
        boot = 100;                           /* send the stock sentence setup in 1 s */
    if (gApplied) {
        if (boot && --boot == 0) {
            static const char pcas[] = "$PCAS03,1,1,1,0,1,1,1,1*03\r\n";
            UART_Send(pcas, sizeof(pcas) - 1);
        }
        drain();
    }
    {   /* status-bar "G" icon: redraw when NMEA starts or the fix changes */
        static uint8_t shown = 0xFF;
        const uint8_t now = (uint8_t)(K10_GPS_Active() | (K10_GPS_HasFix() << 1));
        if (now != shown) { shown = now; gUpdateStatus = true; }
    }
}

/* Status page. With the GPS setting off the module is powered only while the
 * page is open; '*' toggles the setting itself (saved). */
void K10_GPS_Page(void)
{
    KEY_Code_t last = KEYBOARD_Poll();       /* the key that opened us is still down */
    bool beacon_was = true, armed = false;   /* opened by a beacon-key press */
    uint8_t tick = 0;

    gSi = SI4732_Detect();
    apply(true);
    draw(true);

    for (;;) {
        drain();
        SYSTEM_DelayMs(10);
        K10_AprsRx_Service10ms();

        /* keys act on release */
        const KEY_Code_t key = KEYBOARD_Poll();
        const bool beacon = KEYBOARD_K10BeaconDown();
        if (key != last) {
            if (key == KEY_INVALID) {
                if (last == KEY_EXIT)
                    break;
                if (last == KEY_STAR) {
                    gSetting_k10_gps = !gSetting_k10_gps;
                    SETTINGS_SaveSettings();
                    draw(true);
                }
            }
            last = key;
        }
        if (beacon_was && !beacon) {   /* beacon key released: the first one is the opening press */
            if (armed)
                break;
            armed = true;
        }
        beacon_was = beacon;

        if (++tick >= 50) {          /* redraw twice a second */
            tick = 0;
            draw(true);
        }
    }

    apply(gSetting_k10_gps);         /* back to the saved setting */
}

/* ------------------------------------------------ position for the apps */
static bool    gPhoneValid;
static int32_t gPhoneLat, gPhoneLon;     /* microdegrees */

static int32_t ddmm_to_ude(uint32_t v)   /* ddmm.mmmm x 10000 -> microdegrees */
{
    return (int32_t)((v / 1000000u) * 1000000u + (v % 1000000u) * 10u / 6u);
}

void K10_GPS_SetPhonePos(uint32_t lat, char ns, uint32_t lon, char ew)
{
    if (lat > 90000000u || lon > 180000000u)
        return;
    gPhoneLat = ddmm_to_ude(lat);
    gPhoneLon = ddmm_to_ude(lon);
    if (ns == 'S') gPhoneLat = -gPhoneLat;
    if (ew == 'W') gPhoneLon = -gPhoneLon;
    gPhoneValid = true;
}

/* the phone's position from the BLE handshake, in microdegrees */
bool K10_GPS_PhonePos(int32_t *lat_ude, int32_t *lon_ude)
{
    if (!gPhoneValid)
        return false;
    *lat_ude = gPhoneLat;
    *lon_ude = gPhoneLon;
    return true;
}

bool K10_GPS_AppPos(int32_t *lat_cas, int32_t *lon_cas)
{
    int32_t la, lo;
    if (!K10_GPS_Pos(&la, &lo)) {
        if (!gPhoneValid)
            return false;
        la = gPhoneLat;
        lo = gPhoneLon;
    }
    *lat_cas = la / 25 * 9 + (la % 25) * 9 / 25;   /* x 0.36 without overflow */
    *lon_cas = lo / 25 * 9 + (lo % 25) * 9 / 25;
    return true;
}
