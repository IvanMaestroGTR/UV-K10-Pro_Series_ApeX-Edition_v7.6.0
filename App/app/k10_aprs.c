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
 * UV-K10 Pro resident APRS: settings, texts and the SMS / info boxes.
 * See k10_aprs.h.
 */

#include <string.h>
#include "app/k10_aprs.h"
#include "driver/py25q16.h"
#include "external/printf/printf.h"

#define CFG_ADDR     0x0E1000u
#define CFG_MAGIC    0x5041u            /* "AP" */
#define CFG_VERSION  1u
#define TXT_ADDR     0x0E1100u          /* ids 0.. : 80 bytes each */
#define TXT_SLOT     0x50u
#define BOX_ADDR     0x0E2000u          /* one 4 KiB sector per box */
#define BOX_SLOT     96u
#define BOX_SLOTS    42u                /* 42 x 96 = 4032 <= 4096 */
#define REC_EMPTY    0xFFu
#define REC_DELETED  0x00u

k10_aprs_cfg_t gK10Aprs;

const char gK10AprsPathName[K10_APRS_PATHS][17] = {
    "DIRECT", "WIDE1-1", "WIDE1-1,WIDE2-1", "WIDE2-1", "ARISS"
};

/* table '/' = primary, '\' = alternate; name for the list, 2 characters */
static const char kSymChars[K10_APRS_SYMBOLS][2] = {
    {'/','['}, {'/','>'}, {'/','-'}, {'/','<'}, {'/','b'}, {'/','k'}, {'/','j'}, {'/','Y'},
    {'/','O'}, {'/','^'}, {'/','\''}, {'/','y'}, {'/','r'}, {'/','#'}, {'\\','n'}, {'\\','#'}
};
const char gK10AprsSymbolName[K10_APRS_SYMBOLS][9] = {
    "PERSON", "CAR", "HOUSE", "MOTORBK", "BIKE", "TRUCK", "JEEP", "YACHT",
    "BALLOON", "AIRCRAFT", "SMALL AC", "HOUSE YG", "ANTENNA", "DIGI", "NODE", "DIGI ALT"
};

void K10_Aprs_SymbolChars(uint8_t n, char *table, char *code)
{
    if (n >= K10_APRS_SYMBOLS)
        n = 0;
    *table = kSymChars[n][0];
    *code  = kSymChars[n][1];
}

static void defaults(void)
{
    memset(&gK10Aprs, 0, sizeof(gK10Aprs));
    gK10Aprs.magic      = CFG_MAGIC;
    gK10Aprs.version    = CFG_VERSION;
    gK10Aprs.pos_period = 600;
    gK10Aprs.sms_delay  = 5;
    gK10Aprs.ssid       = 7;
    gK10Aprs.path       = 1;
    gK10Aprs.filter     = 0xFF;
    strcpy(gK10Aprs.to, "APK10");
}

void K10_Aprs_Init(void)
{
    PY25Q16_ReadBuffer(CFG_ADDR, &gK10Aprs, sizeof(gK10Aprs));
    const k10_aprs_cfg_t *c = &gK10Aprs;
    if (c->magic != CFG_MAGIC || c->version != CFG_VERSION ||
        c->pos_inter > K10_APRS_POS_INTER_MAX || c->pos_period > K10_APRS_POS_PERIOD_MAX ||
        c->pos_fmt > K10_APRS_FMT_MICE || c->pos_src > K10_APRS_SRC_BT ||
        c->sms_delay > K10_APRS_SMS_DELAY_MAX || c->ssid > 15 || c->to_ssid > 15 ||
        c->path >= K10_APRS_PATHS || c->symbol >= K10_APRS_SYMBOLS)
        defaults();
    gK10Aprs.call[6] = 0;
    gK10Aprs.to[6] = 0;
}

void K10_Aprs_Save(void)
{
    PY25Q16_WriteBuffer(CFG_ADDR, &gK10Aprs, sizeof(gK10Aprs), false);
}

void K10_Aprs_CallText(char *dst, const char *call, uint8_t ssid)
{
    if (ssid)
        sprintf(dst, "%s-%u", call, (unsigned)ssid);
    else
        strcpy(dst, call);
}

/* ------------------------------------------------------------------ texts */
static const char kPresetDefault[K10_APRS_PRESETS][12] = {
    "OK", "QSL", "73", "WHERE R U?", "ON MY WAY", "CALL ME", "NEED HELP", "SAFE"
};

void K10_Aprs_TextRead(uint8_t id, char dst[K10_APRS_TEXT_MAX + 1])
{
    PY25Q16_ReadBuffer(TXT_ADDR + (uint32_t)id * TXT_SLOT, dst, K10_APRS_TEXT_MAX + 1);
    dst[K10_APRS_TEXT_MAX] = 0;
    if ((uint8_t)dst[0] == 0xFF) {            /* never written */
        dst[0] = 0;
        if (id == K10_APRS_TXT_AUTO)
            strcpy(dst, "NOT AVAILABLE NOW");
        else if (id >= K10_APRS_TXT_PRESET0 && id < K10_APRS_TXT_PRESET0 + K10_APRS_PRESETS)
            strcpy(dst, kPresetDefault[id - K10_APRS_TXT_PRESET0]);
    }
}

void K10_Aprs_TextWrite(uint8_t id, const char *s)
{
    char b[K10_APRS_TEXT_MAX + 1];
    memset(b, 0, sizeof(b));
    strncpy(b, s, K10_APRS_TEXT_MAX);
    PY25Q16_WriteBuffer(TXT_ADDR + (uint32_t)id * TXT_SLOT, b, sizeof(b), false);
}

/* ------------------------------------------------------------------ boxes */
static uint32_t slot_addr(uint8_t box, uint8_t slot)
{
    return BOX_ADDR + (uint32_t)box * 0x1000u + (uint32_t)slot * BOX_SLOT;
}

static uint8_t slot_state(uint8_t box, uint8_t slot)
{
    uint8_t s;
    // state field is at offset 4 in k10_aprs_rec_t (utc:0-3, state:4, peer:5-14, text:15-82)
    // Read from fixed offset 4 instead of relying on offsetof which may have alignment issues
    PY25Q16_ReadBuffer(slot_addr(box, slot) + 4u, &s, 1);
    return s;
}

/* physical slot of the n-th newest valid record, or 0xFF */
static uint8_t find_slot(uint8_t box, uint8_t n)
{
    for (int16_t s = BOX_SLOTS - 1; s >= 0; s--) {
        const uint8_t st = slot_state(box, (uint8_t)s);
        if (st == REC_EMPTY || st == REC_DELETED)
            continue;
        if (n-- == 0)
            return (uint8_t)s;
    }
    return 0xFF;
}

uint8_t K10_Aprs_BoxCount(uint8_t box)
{
    uint8_t n = 0;
    for (uint8_t s = 0; s < BOX_SLOTS; s++) {
        const uint8_t st = slot_state(box, s);
        if (st != REC_EMPTY && st != REC_DELETED)
            n++;
    }
    return n;
}

bool K10_Aprs_BoxRead(uint8_t box, uint8_t n, k10_aprs_rec_t *rec)
{
    const uint8_t s = find_slot(box, n);
    if (s == 0xFF)
        return false;
    PY25Q16_ReadBuffer(slot_addr(box, s), rec, sizeof(*rec));
    rec->peer[sizeof(rec->peer) - 1] = 0;
    rec->text[K10_APRS_TEXT_MAX] = 0;
    return true;
}

bool K10_Aprs_BoxAdd(uint8_t box, const k10_aprs_rec_t *rec)
{
    uint8_t s = 0;
    while (s < BOX_SLOTS && slot_state(box, s) != REC_EMPTY)
        s++;
    if (s == BOX_SLOTS) {                     /* full: start again from empty */
        K10_Aprs_BoxClear(box);
        s = 0;
    }
    PY25Q16_WriteBuffer(slot_addr(box, s), rec, sizeof(*rec), false);
    return true;
}

void K10_Aprs_BoxSetState(uint8_t box, uint8_t n, uint8_t state)
{
    const uint8_t s = find_slot(box, n);
    if (s != 0xFF)
        // state field is at offset 4 in k10_aprs_rec_t (utc:0-3, state:4, peer:5-14, text:15-82)
        PY25Q16_WriteBuffer(slot_addr(box, s) + 4u, &state, 1, false);
}

void K10_Aprs_BoxDelete(uint8_t box, uint8_t n)
{
    K10_Aprs_BoxSetState(box, n, REC_DELETED);
}

void K10_Aprs_BoxClear(uint8_t box)
{
    PY25Q16_SectorErase(BOX_ADDR + (uint32_t)box * 0x1000u);
}
