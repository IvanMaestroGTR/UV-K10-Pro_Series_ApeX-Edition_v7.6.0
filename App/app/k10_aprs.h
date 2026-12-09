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
 * UV-K10 Pro resident APRS: settings, texts and the SMS / info boxes, kept in
 * the K10 data area of the external flash (0xE1000-0xE4FFF, free in the K10
 * flash map, see driver/mb_flash.h). The stock APRS logs at 0x22000 are left
 * untouched.
 */

#ifndef APP_K10_APRS_H
#define APP_K10_APRS_H

#include <stdbool.h>
#include <stdint.h>

#define K10_APRS_CALL_LEN    6u
#define K10_APRS_TEXT_MAX    67u    /* APRS message text */
#define K10_APRS_POS_INTER_MAX   60u
#define K10_APRS_POS_PERIOD_MAX  7200u
#define K10_APRS_SMS_DELAY_MAX   60u

enum { K10_APRS_FMT_NORMAL = 0, K10_APRS_FMT_MICE };
enum { K10_APRS_SRC_GNSS = 0, K10_APRS_SRC_FIX = 1, K10_APRS_SRC_BT = 2 };

/* FILTER: frame types shown / stored by the receiver */
enum {
    K10_APRS_F_POS  = 1u << 0,
    K10_APRS_F_MICE = 1u << 1,
    K10_APRS_F_OBJ  = 1u << 2,
    K10_APRS_F_ITEM = 1u << 3,
    K10_APRS_F_MSG  = 1u << 4,
    K10_APRS_F_WX   = 1u << 5,
    K10_APRS_F_NMEA = 1u << 6,
    K10_APRS_F_STAT = 1u << 7,
};

typedef struct {
    uint16_t magic;
    uint8_t  version;
    uint8_t  pos_inter;      /* POS INTER: minimum seconds between two beacons, 0 = OFF */
    uint16_t pos_period;     /* POS PERIOD: automatic beacon every n seconds, 0 = OFF */
    uint8_t  pos_fmt;        /* POS SND FORMAT */
    uint8_t  pos_src;        /* POS SOURCE */
    uint8_t  side_tone;      /* SIDE TONE: beep while a frame is sent */
    uint8_t  sms_ack;        /* SMS ACK ID: send a message id and ack received ones */
    uint8_t  sms_auto;       /* SMS AUTO REPLY */
    uint8_t  sms_delay;      /* SMS REPLY DELAY, seconds */
    uint8_t  ssid;           /* LOCAL SSID */
    uint8_t  to_ssid;        /* TO CALL SSID */
    uint8_t  path;           /* SIGNAL PATH */
    uint8_t  symbol;         /* SYMBOL */
    uint8_t  filter;         /* FILTER, K10_APRS_F_* */
    char     call[7];        /* LOCAL CALLSIGN */
    char     to[7];          /* TO CALL CALLSIGN */
    uint8_t  pad;
    int32_t  fix_lat;        /* FIX POS, microdegrees */
    int32_t  fix_lon;
} k10_aprs_cfg_t;

extern k10_aprs_cfg_t gK10Aprs;

void K10_Aprs_Init(void);
void K10_Aprs_Save(void);

/* ---- texts: AUTO REPLY TEXT, EDIT SMS draft and the PRESET SMS list ---- */
enum { K10_APRS_TXT_AUTO = 0, K10_APRS_TXT_DRAFT, K10_APRS_TXT_PRESET0 };
#define K10_APRS_PRESETS 8u
void K10_Aprs_TextRead(uint8_t id, char dst[K10_APRS_TEXT_MAX + 1]);
void K10_Aprs_TextWrite(uint8_t id, const char *s);

/* ---- boxes: newest first; index 0 is the newest valid record ---- */
enum { K10_APRS_BOX_IN = 0, K10_APRS_BOX_OUT, K10_APRS_BOX_INFO };
enum { K10_APRS_REC_NEW = 1, K10_APRS_REC_READ = 2 };

typedef struct {
    uint32_t utc;                           /* 0 when the clock was not set */
    uint8_t  state;                         /* K10_APRS_REC_* */
    char     peer[10];                      /* "CALL-SS" sender or addressee */
    char     text[K10_APRS_TEXT_MAX + 1];
} k10_aprs_rec_t;

uint8_t K10_Aprs_BoxCount(uint8_t box);
bool    K10_Aprs_BoxRead(uint8_t box, uint8_t n, k10_aprs_rec_t *rec);
bool    K10_Aprs_BoxAdd(uint8_t box, const k10_aprs_rec_t *rec);
void    K10_Aprs_BoxSetState(uint8_t box, uint8_t n, uint8_t state);
void    K10_Aprs_BoxDelete(uint8_t box, uint8_t n);
void    K10_Aprs_BoxClear(uint8_t box);

/* "BG7XYZ-9" from a callsign and an SSID (SSID 0 is not printed) */
void K10_Aprs_CallText(char *dst, const char *call, uint8_t ssid);

/* ---- option texts shared by the menu and the transmitter ---- */
#define K10_APRS_PATHS    5u
#define K10_APRS_SYMBOLS  16u
extern const char gK10AprsPathName[K10_APRS_PATHS][17];
extern const char gK10AprsSymbolName[K10_APRS_SYMBOLS][9];
/* symbol table + code characters of symbol n */
void K10_Aprs_SymbolChars(uint8_t n, char *table, char *code);

/* ---- transmitter (k10_aprs_tx.c) ---- */
enum { K10_APRS_TX_OK = 0, K10_APRS_TX_NOCALL, K10_APRS_TX_NOPOS, K10_APRS_TX_BUSY };
uint8_t K10_Aprs_SendPosition(void);
uint8_t K10_Aprs_SendMessage(const char *text);   /* to TO CALL / TO CALL SSID */
/* peer "CALL" / "CALL-SS"; id 0 = none. Used by replies and acknowledgements. */
uint8_t K10_Aprs_SendTo(const char *peer, const char *text, uint16_t id);
void    K10_Aprs_Tick500ms(void);                 /* POS PERIOD scheduler, delayed replies */

/* ---- screens (k10_aprs_ui.c) ---- */
void K10_Aprs_Menu(void);          /* the APRS settings list */
void K10_Aprs_EditSms(void);       /* EDIT SMS: compose and send */

/* ---- receiver (k10_aprs_rx.c) ----
 * TIM15 triggers the ADC on the RX audio (PB1, channel 9) at 9.6 kHz, a DMA ring
 * collects the samples as stock does, and the 10 ms service demodulates them
 * (the APRS RX app's tested demodulator: three slicers, DPLL, NRZI, HDLC). */
void    K10_AprsRx_Service10ms(void);
void    K10_AprsRx_Tick500ms(void);       /* delayed acks and auto replies */
void    K10_AprsRx_Suspend(bool on);      /* release the ADC (overlay apps, our own TX) */
bool    K10_AprsRx_YieldAdc(void);        /* the battery conversion, see board.c */
void    K10_AprsRx_ResumeAdc(void);
uint8_t K10_AprsRx_Unread(void);          /* new messages not yet opened */
void    K10_AprsRx_ClearUnread(void);
/* the last station heard with a position, for the main screen */
bool    K10_AprsRx_LastLines(char call_line[22], char pos_line[22]);

#endif
