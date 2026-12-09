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
 * UV-K10 Pro resident APRS transmitter: the frames of k10_aprs_frame.c sent as
 * Bell 202 AFSK, 1200 baud, with the BK4829 tone generator (the tone frequency
 * is rewritten at each NRZI transition, as the APRS TX overlay app does). The
 * radio is busy for the ~1 s of a frame.
 */

#include <string.h>
#include "app/k10_aprs.h"
#include "app/k10_aprs_frame.h"
#include "app/k10_gps.h"
#include "app/k10_nmea.h"
#include "audio.h"
#include "driver/backlight.h"
#include "driver/bk4819.h"
#include "driver/bk4819-regs.h"
#include "driver/st7565.h"
#include "frequencies.h"
#include "functions.h"
#include "helper/battery.h"
#include "misc.h"
#include "radio.h"
#include "settings.h"
#include "ui/helper.h"
#include "ui/ui.h"

#define SYST_LOAD    (*(volatile uint32_t *)0xE000E014u)
#define SYST_VAL     (*(volatile uint32_t *)0xE000E018u)
#define CYC_PER_BIT  (48000000u / 1200u)   /* 40000: exact */
#define REG_51       0x51u                 /* sub-audio: 0 = no CTCSS/DCS */
#define REG_70       0x70u                 /* tone 1: <15> enable, <14:8> gain */
#define REG_71       0x71u                 /* tone 1 frequency, Hz x 10.32444 */
#define F_MARK       12389u                /* 1200 Hz */
#define F_SPACE      22714u                /* 2200 Hz */
#define TONE_LEVEL   100u
#define TXDELAY_FLAGS 60u                  /* 400 ms of flags before the frame */
#define TAIL_FLAGS   3u

static uint8_t  gFrame[K10_APRS_FRAME_MAX];
static uint8_t  gLen;
static uint16_t gSinceBeacon = 0xFFFF;    /* seconds since the last position frame */
static uint16_t gDue;                     /* seconds towards the next automatic beacon */

/* ------------------------------------------------------------------ AFSK */
static uint32_t gPrev, gCyc, gNext;
static uint8_t  gSpace, gOnes;

static uint32_t cycles(void)
{
    const uint32_t v = SYST_VAL;
    gCyc += (v <= gPrev) ? gPrev - v : gPrev + (SYST_LOAD + 1u - v);
    gPrev = v;
    return gCyc;
}

static void tone(void)
{
    BK4819_WriteRegister((BK4819_REGISTER_t)REG_71, (uint16_t)(gSpace ? F_SPACE : F_MARK));
    BK4819_WriteRegister((BK4819_REGISTER_t)REG_70, (uint16_t)(0x8000u | (TONE_LEVEL << 8)));
}

/* one bit on the air: NRZI, a 0 changes the tone */
static void send_bit(uint8_t b)
{
    while ((int32_t)(cycles() - gNext) < 0) {}
    if (!b) { gSpace ^= 1u; tone(); }
    gNext += CYC_PER_BIT;
}

static void send_byte(uint8_t v, bool stuff)
{
    for (uint8_t i = 0; i < 8; i++) {
        const uint8_t b = v & 1u;
        v >>= 1;
        send_bit(b);
        if (stuff) {
            if (!b) gOnes = 0;
            else if (++gOnes == 5u) { send_bit(0); gOnes = 0; }
        }
    }
}

/* same checks as the overlay API tx_state() */
static bool tx_denied(void)
{
    if (gCurrentFunction == FUNCTION_TRANSMIT || FUNCTION_IsRx())
        return true;
    if (TX_freq_check(gTxVfo->pTX->Frequency) != 0 && gTxVfo->TX_LOCK) return true;
    if (gBatteryDisplayLevel == 0 || gBatteryDisplayLevel > 6) return true;
    return gTxVfo->Modulation != MODULATION_FM;
}

static void show(const char *what)
{
    char s[24];
    UI_DisplayClear();
    UI_PrintString("APRS TX", 0, 127, 1, 8);
    UI_PrintStringSmallNormal(what, 0, 127, 4);
    K10_Aprs_CallText(s, gK10Aprs.call, gK10Aprs.ssid);
    UI_PrintStringSmallBold(s, 0, 127, 6);
    ST7565_BlitFullScreen();
}

static void on_air(const char *what)
{
    show(what);
    BACKLIGHT_TurnOn();
    K10_AprsRx_Suspend(true);                   /* the ADC and the ring are idle while we send */
    if (gK10Aprs.side_tone)
        AUDIO_PlayBeep(BEEP_1KHZ_60MS_OPTIONAL);

    RADIO_SetTxParameters();                    /* carrier + PA on the TX VFO */
    BK4819_WriteRegister((BK4819_REGISTER_t)REG_51, 0);
    BK4819_TransmitTone(false, 1200);           /* tone path on, mic off */
    gSpace = 0;
    tone();
    gPrev = SYST_VAL;
    gCyc = 0;
    gNext = CYC_PER_BIT;
    for (uint8_t i = 0; i < TXDELAY_FLAGS; i++) send_byte(0x7E, false);
    gOnes = 0;
    for (uint8_t i = 0; i < gLen; i++) send_byte(gFrame[i], true);
    for (uint8_t i = 0; i < TAIL_FLAGS; i++) send_byte(0x7E, false);
    while ((int32_t)(cycles() - gNext) < 0) {}   /* the last bit plays out */
    BK4819_EnterTxMute();
    BK4819_ToggleGpioOut(BK4819_GPIO1_PIN29_PA_ENABLE, false);
    RADIO_SetupRegisters(true);
    K10_AprsRx_Suspend(false);
    gUpdateDisplay = true;
    gUpdateStatus = true;
}

/* ------------------------------------------------------------ public API */
static bool own_position(int32_t *lat, int32_t *lon, uint16_t *spd, uint16_t *crs)
{
    *spd = *crs = K10_NMEA_UNKNOWN;
    switch (gK10Aprs.pos_src) {
    case K10_APRS_SRC_FIX:
        /* Only transmit FIX position if it has actually been set (non-zero). */
        if (gK10Aprs.fix_lat == 0 && gK10Aprs.fix_lon == 0)
            return false;
        *lat = gK10Aprs.fix_lat;
        *lon = gK10Aprs.fix_lon;
        return true;
    case K10_APRS_SRC_BT:
        return K10_GPS_PhonePos(lat, lon);
    default:
        if (!K10_GPS_Pos(lat, lon))
            return false;
        if (!K10_GPS_Speed(spd) || !K10_GPS_Course(crs))
            *spd = *crs = K10_NMEA_UNKNOWN;
        return true;
    }
}

uint8_t K10_Aprs_SendPosition(void)
{
    int32_t lat, lon;
    uint16_t spd, crs;

    if (!gK10Aprs.call[0])
        return K10_APRS_TX_NOCALL;
    if (!own_position(&lat, &lon, &spd, &crs))
        return K10_APRS_TX_NOPOS;
    if (tx_denied() || (gK10Aprs.pos_inter && gSinceBeacon < gK10Aprs.pos_inter))
        return K10_APRS_TX_BUSY;

    gLen = K10_Aprs_FramePosition(gFrame, &gK10Aprs, lat, lon, spd, crs);
    gSinceBeacon = 0;
    gDue = 0;
    on_air("POSITION");
    return K10_APRS_TX_OK;
}

uint8_t K10_Aprs_SendTo(const char *peer, const char *text, uint16_t id)
{
    if (!gK10Aprs.call[0])
        return K10_APRS_TX_NOCALL;
    if (tx_denied())
        return K10_APRS_TX_BUSY;
    gLen = K10_Aprs_FrameMessage(gFrame, &gK10Aprs, peer, text, id);
    on_air("MESSAGE");
    return K10_APRS_TX_OK;
}

uint8_t K10_Aprs_SendMessage(const char *text)
{
    static uint16_t id;
    char to[K10_APRS_CALL_LEN + 4];

    if (!gK10Aprs.to[0])
        return K10_APRS_TX_NOCALL;
    if (gK10Aprs.sms_ack && (++id > 999 || id == 0))
        id = 1;
    K10_Aprs_CallText(to, gK10Aprs.to, gK10Aprs.to_ssid);
    return K10_Aprs_SendTo(to, text, gK10Aprs.sms_ack ? id : 0);
}

/* called twice a second: POS PERIOD */
void K10_Aprs_Tick500ms(void)
{
    static uint8_t half;
    K10_AprsRx_Tick500ms();
    if (++half < 2)
        return;
    half = 0;
    if (gSinceBeacon < 0xFFFF)
        gSinceBeacon++;
    if (!gK10Aprs.pos_period) {
        gDue = 0;
        return;
    }
    if (++gDue >= gK10Aprs.pos_period && K10_Aprs_SendPosition() != K10_APRS_TX_OK)
        gDue = gK10Aprs.pos_period > 10 ? (uint16_t)(gK10Aprs.pos_period - 10) : 0;   /* no fix / busy: retry in 10 s */
}
