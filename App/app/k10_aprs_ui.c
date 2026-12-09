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
 * UV-K10 Pro resident APRS screens: the settings list (full item names, the
 * regular menu only has a 6 character name column), number / choice / text /
 * coordinate editors, the SMS and info boxes. Modal, like the GPS page: the
 * loop polls the keypad itself and returns to the menu on EXIT.
 *
 * Keys: UP / DOWN move or change a value (hold to repeat), MENU select or
 * accept, EXIT back or cancel, digits type or multi-tap text (2-9, 0 = space),
 * * = upper / lower case, F = delete.
 */

#include <string.h>
#include "app/k10_aprs.h"
#include "app/k10_clock.h"
#include "app/k10_gps.h"
#include "driver/keyboard.h"
#include "driver/st7565.h"
#include "driver/system.h"
#include "external/printf/printf.h"
#include "misc.h"
#include "ui/helper.h"
#include "ui/ui.h"

#define COLS   21u

static KEY_Code_t gLast = KEY_INVALID;
static uint16_t   gHold;
static uint32_t   gTicks;                  /* 10 ms */

/* next key press; UP / DOWN repeat while held */
static KEY_Code_t next_key(void)
{
    for (;;) {
        SYSTEM_DelayMs(10);
        K10_AprsRx_Service10ms();             /* keep decoding while a screen is open */
        gTicks++;
        const KEY_Code_t k = KEYBOARD_Poll();
        if (k == KEY_INVALID) {
            gLast = KEY_INVALID;
            gHold = 0;
            continue;
        }
        if (k != gLast) {
            gLast = k;
            gHold = 0;
            return k;
        }
        if ((k == KEY_UP || k == KEY_DOWN) && ++gHold >= 40 && gHold % 5 == 0)
            return k;
    }
}

static void wait_release(void)
{
    while (KEYBOARD_Poll() != KEY_INVALID)
        SYSTEM_DelayMs(10);
    gLast = KEY_INVALID;
}

static void head(const char *title)
{
    UI_DisplayClear();
    UI_PrintStringSmallBold(title, 0, 0, 0);
}

static void toast(const char *s)
{
    UI_DisplayClear();
    UI_PrintStringSmallBold(s, 0, 127, 3);
    ST7565_BlitFullScreen();
    SYSTEM_DelayMs(900);
}

static bool confirm(const char *q)
{
    UI_DisplayClear();
    UI_PrintStringSmallBold(q, 0, 127, 2);
    UI_PrintStringSmallNormal("MENU yes   EXIT no", 0, 127, 5);
    ST7565_BlitFullScreen();
    for (;;) {
        const KEY_Code_t k = next_key();
        if (k == KEY_MENU) return true;
        if (k == KEY_EXIT) return false;
    }
}

/* ------------------------------------------------------------ editors */
/* number; 0 shows as OFF when off0 */
static bool edit_num(const char *title, uint32_t *v, uint32_t max, uint32_t step, bool off0, bool two)
{
    uint32_t x = *v;
    bool fresh = true;
    char s[24];
    for (;;) {
        head(title);
        if (off0 && x == 0) strcpy(s, "OFF");
        else sprintf(s, two ? "%02u" : "%u", (unsigned)x);
        UI_PrintString(s, 0, 127, 3, 8);
        sprintf(s, "0-%u  UP / DOWN", (unsigned)max);
        UI_PrintStringSmallNormal(s, 0, 127, 5);
        UI_PrintStringSmallNormal("MENU ok   EXIT cancel", 0, 127, 7);
        ST7565_BlitFullScreen();
        const KEY_Code_t k = next_key();
        if (k >= KEY_0 && k <= KEY_9) {
            if (fresh) x = 0;
            fresh = false;
            x = x * 10u + (uint32_t)(k - KEY_0);
            if (x > max) x = (uint32_t)(k - KEY_0);
        } else if (k == KEY_UP) {
            x = x + step <= max ? x + step : 0;
        } else if (k == KEY_DOWN) {
            x = x >= step ? x - step : max;
        } else if (k == KEY_MENU) {
            *v = x;
            return true;
        } else if (k == KEY_EXIT) {
            return false;
        }
    }
}

/* one of n names, base + i * stride */
static bool edit_choice(const char *title, const char *base, uint8_t stride, uint8_t n, uint8_t *v)
{
    uint8_t x = *v;
    for (;;) {
        head(title);
        UI_PrintString(base + x * stride, 0, 127, 3, 8);
        UI_PrintStringSmallNormal("UP / DOWN", 0, 127, 5);
        UI_PrintStringSmallNormal("MENU ok   EXIT cancel", 0, 127, 7);
        ST7565_BlitFullScreen();
        const KEY_Code_t k = next_key();
        if (k == KEY_UP) x = (uint8_t)((x + 1u) % n);
        else if (k == KEY_DOWN) x = x ? (uint8_t)(x - 1u) : (uint8_t)(n - 1u);
        else if (k == KEY_MENU) { *v = x; return true; }
        else if (k == KEY_EXIT) return false;
    }
}

static const char kMulti[10][12] = {
    " 0", ".,?!-@/:'1", "ABC2", "DEF3", "GHI4", "JKL5", "MNO6", "PQRS7", "TUV8", "WXYZ9"
};

/* text; mode 0 = callsign (A-Z 0-9 /), 1 = free text; presets: UP / DOWN load a PRESET SMS */
static bool edit_text(const char *title, char *buf, uint8_t max, uint8_t mode, bool presets)
{
    uint8_t n = (uint8_t)strlen(buf), idx = 0, preset = 0;
    bool lower = false;
    KEY_Code_t lastk = KEY_INVALID;
    uint32_t tap = 0;
    char row[COLS + 1], s[24];

    for (;;) {
        head(title);
        for (uint8_t r = 0; r < 4; r++) {
            const uint8_t from = (uint8_t)(r * COLS);
            uint8_t len = n > from ? (uint8_t)(n - from) : 0;
            if (len > COLS) len = COLS;
            memcpy(row, buf + from, len);
            row[len] = 0;
            if (n >= from && n < from + COLS && len < COLS) {
                row[len] = '_';
                row[len + 1] = 0;
            }
            UI_PrintStringSmallNormal(row, 0, 0, (uint8_t)(r + 1u));
        }
        sprintf(s, "%u/%u %s", (unsigned)n, (unsigned)max, mode ? (lower ? "abc" : "ABC") : "");
        UI_PrintStringSmallNormal(s, 0, 0, 6);
        UI_PrintStringSmallNormal(presets ? "MENU ok F del UP preset" : "MENU ok  F del  EXIT x", 0, 0, 7);
        ST7565_BlitFullScreen();

        const KEY_Code_t k = next_key();
        if (k >= KEY_0 && k <= KEY_9) {
            const uint8_t d = (uint8_t)(k - KEY_0);
            const char *set = kMulti[d];
            if (!mode && d == 0) set = "0";
            if (!mode && d == 1) set = "1/";
            const uint8_t len = (uint8_t)strlen(set);
            if (k == lastk && n && gTicks - tap < 100u) {
                idx = (uint8_t)((idx + 1u) % len);
            } else if (n < max) {
                idx = 0;
                buf[n++] = ' ';
            } else {
                continue;
            }
            char c = set[idx];
            if (lower && c >= 'A' && c <= 'Z') c = (char)(c + 32);
            buf[n - 1] = c;
            buf[n] = 0;
            lastk = k;
            tap = gTicks;
        } else if (k == KEY_STAR && mode) {
            lower = !lower;
        } else if (k == KEY_F) {
            if (n) buf[--n] = 0;
            lastk = KEY_INVALID;
        } else if ((k == KEY_UP || k == KEY_DOWN) && presets) {
            preset = (uint8_t)((preset + (k == KEY_UP ? 1u : K10_APRS_PRESETS - 1u)) % K10_APRS_PRESETS);
            K10_Aprs_TextRead((uint8_t)(K10_APRS_TXT_PRESET0 + preset), buf);
            buf[max] = 0;
            n = (uint8_t)strlen(buf);
            lastk = KEY_INVALID;
        } else if (k == KEY_MENU) {
            return true;
        } else if (k == KEY_EXIT) {
            return false;
        }
    }
}

/* microdegrees <-> "DDMM.MM" digits */
static void coord_digits(int32_t v, bool lon, char *d)
{
    const uint32_t a = (uint32_t)(v < 0 ? -v : v);
    sprintf(d, lon ? "%03u%04u" : "%02u%04u", (unsigned)(a / 1000000u), (unsigned)((a % 1000000u) * 6u / 1000u));
}

static void coord_text(int32_t v, bool lon, char *s)
{
    char d[8];
    coord_digits(v, lon, d);
    const uint8_t dg = lon ? 3 : 2;
    sprintf(s, "%.*s %.2s.%.2s%c", (int)dg, d, d + dg, d + dg + 2, lon ? (v < 0 ? 'W' : 'E') : (v < 0 ? 'S' : 'N'));
}

static bool edit_coord(bool lon, int32_t *v)
{
    const uint8_t need = lon ? 7 : 6, dg = lon ? 3 : 2;
    char d[8], s[24];
    bool neg = *v < 0, fresh = true;
    uint8_t n = need;
    coord_digits(*v, lon, d);
    for (;;) {
        head(lon ? "FIX POS  LONGITUDE" : "FIX POS  LATITUDE");
        sprintf(s, "%.*s %.2s.%.2s%c", (int)dg, d, d + dg, d + dg + 2, lon ? (neg ? 'W' : 'E') : (neg ? 'S' : 'N'));
        if (n < need) {                         /* digits typed so far */
            char t[8];
            memset(t, '_', need);
            memcpy(t, d, n);
            sprintf(s, "%.*s %.2s.%.2s%c", (int)dg, t, t + dg, t + dg + 2, lon ? (neg ? 'W' : 'E') : (neg ? 'S' : 'N'));
        }
        UI_PrintString(s, 0, 127, 3, 8);
        UI_PrintStringSmallNormal("UP/DOWN hemisphere", 0, 127, 5);
        UI_PrintStringSmallNormal("MENU ok   EXIT cancel", 0, 127, 7);
        ST7565_BlitFullScreen();
        const KEY_Code_t k = next_key();
        if (k >= KEY_0 && k <= KEY_9) {
            if (fresh) n = 0;
            fresh = false;
            if (n < need) d[n++] = (char)('0' + (k - KEY_0));
        } else if (k == KEY_UP || k == KEY_DOWN) {
            neg = !neg;
        } else if (k == KEY_F && n) {
            n--;
            fresh = false;
        } else if (k == KEY_MENU && n == need) {
            unsigned deg = 0, min100;
            for (uint8_t i = 0; i < dg; i++) deg = deg * 10u + (unsigned)(d[i] - '0');
            min100 = (unsigned)((d[dg] - '0') * 1000 + (d[dg + 1] - '0') * 100 + (d[dg + 2] - '0') * 10 + (d[dg + 3] - '0'));
            if (deg > (lon ? 180u : 90u) || min100 >= 6000u || (deg == (lon ? 180u : 90u) && min100)) {
                toast("OUT OF RANGE");
                continue;
            }
            const int32_t a = (int32_t)(deg * 1000000u + min100 * 1000u / 6u);
            *v = neg ? -a : a;
            return true;
        } else if (k == KEY_EXIT) {
            return false;
        }
    }
}

/* ------------------------------------------------------------- sending */
/* peer "CALL-SS" or NULL for TO CALL; true when the frame went out */
static bool send_to(const char *peer, const char *text)
{
    char to[K10_APRS_CALL_LEN + 4];
    uint8_t rc;
    if (peer) {
        rc = K10_Aprs_SendTo(peer, text, 0);
    } else {
        rc = K10_Aprs_SendMessage(text);
        K10_Aprs_CallText(to, gK10Aprs.to, gK10Aprs.to_ssid);
        peer = to;
    }
    if (rc == K10_APRS_TX_OK) {
        k10_aprs_rec_t r;
        memset(&r, 0, sizeof(r));
        r.utc = K10_Clock_Utc();
        r.state = K10_APRS_REC_READ;
        strncpy(r.peer, peer, sizeof(r.peer) - 1);
        strncpy(r.text, text, K10_APRS_TEXT_MAX);
        K10_Aprs_BoxAdd(K10_APRS_BOX_OUT, &r);
        toast("SENT");
    } else {
        toast(rc == K10_APRS_TX_NOCALL ? "SET CALLSIGNS" : "RADIO BUSY");
    }
    return rc == K10_APRS_TX_OK;
}

void K10_Aprs_EditSms(void)
{
    char t[K10_APRS_TEXT_MAX + 1];
    wait_release();
    K10_Aprs_TextRead(K10_APRS_TXT_DRAFT, t);
    if (!edit_text("EDIT SMS", t, K10_APRS_TEXT_MAX, 1, true))
        return;
    K10_Aprs_TextWrite(K10_APRS_TXT_DRAFT, t);
    if (t[0])
        send_to(NULL, t);
}

/* ---------------------------------------------------------------- boxes */
static const char *const kBoxName[3] = { "SMS INBOX", "SMS OUTBOX", "INFO BOX" };

static void wrap(const char *t, uint8_t first_line)
{
    char row[COLS + 1];
    const uint8_t n = (uint8_t)strlen(t);
    for (uint8_t r = 0; r < 4 && r * COLS < n; r++) {
        uint8_t len = (uint8_t)(n - r * COLS);
        if (len > COLS) len = COLS;
        memcpy(row, t + r * COLS, len);
        row[len] = 0;
        UI_PrintStringSmallNormal(row, 0, 0, (uint8_t)(first_line + r));
    }
}

static void view_box(uint8_t box)
{
    uint8_t cur = 0;
    k10_aprs_rec_t r;
    char s[24];
    wait_release();
    for (;;) {
        const uint8_t cnt = K10_Aprs_BoxCount(box);
        if (!cnt) {
            toast("EMPTY");
            return;
        }
        if (cur >= cnt) cur = (uint8_t)(cnt - 1u);
        K10_Aprs_BoxRead(box, cur, &r);
        if (r.state == K10_APRS_REC_NEW)
            K10_Aprs_BoxSetState(box, cur, K10_APRS_REC_READ);
        sprintf(s, "%s %u/%u", kBoxName[box], (unsigned)(cur + 1u), (unsigned)cnt);
        head(s);
        K10_Clock_ShortText(s, r.utc);
        UI_PrintStringSmallNormal(r.peer, 0, 0, 1);
        UI_PrintStringSmallNormal(s, 64, 0, 1);
        wrap(r.text, 2);
        UI_PrintStringSmallNormal("UP/DOWN  MENU act", 0, 0, 7);
        ST7565_BlitFullScreen();

        const KEY_Code_t k = next_key();
        if (k == KEY_UP && cur) cur--;
        else if (k == KEY_DOWN && cur + 1u < cnt) cur++;
        else if (k == KEY_EXIT) return;
        else if (k == KEY_MENU) {
            /* REPLY / RESEND, FORWARD, DELETE; info box: DELETE */
            const bool msg = box != K10_APRS_BOX_INFO;
            const char *first = box == K10_APRS_BOX_IN ? "REPLY" : "RESEND";
            uint8_t sel = 0;
            const uint8_t n = msg ? 3 : 1;
            for (;;) {
                head("ACTION");
                const char *a[3] = { msg ? first : "DELETE", "FORWARD", "DELETE" };
                UI_PrintString(a[sel], 0, 127, 3, 8);
                UI_PrintStringSmallNormal("UP/DOWN  MENU ok", 0, 127, 7);
                ST7565_BlitFullScreen();
                const KEY_Code_t q = next_key();
                if (q == KEY_UP) sel = (uint8_t)((sel + 1u) % n);
                else if (q == KEY_DOWN) sel = sel ? (uint8_t)(sel - 1u) : (uint8_t)(n - 1u);
                else if (q == KEY_EXIT) break;
                else if (q == KEY_MENU) {
                    if (!msg || sel == 2) {
                        if (confirm("DELETE?"))
                            K10_Aprs_BoxDelete(box, cur);
                    } else if (sel == 1) {                      /* FORWARD: edit, send to TO CALL */
                        char t[K10_APRS_TEXT_MAX + 1];
                        strcpy(t, r.text);
                        if (edit_text("FORWARD", t, K10_APRS_TEXT_MAX, 1, false))
                            send_to(NULL, t);
                    } else if (box == K10_APRS_BOX_IN) {        /* REPLY: edit, send to the sender */
                        char t[K10_APRS_TEXT_MAX + 1];
                        t[0] = 0;
                        if (edit_text("REPLY", t, K10_APRS_TEXT_MAX, 1, true) && t[0])
                            send_to(r.peer, t);
                    } else {                                    /* RESEND: same text, same addressee */
                        send_to(r.peer, r.text);
                    }
                    break;
                }
            }
        }
    }
}

/* ----------------------------------------------------------- sub lists */
static void preset_list(void)
{
    uint8_t cur = 0;
    char t[K10_APRS_TEXT_MAX + 1], row[COLS + 1];
    for (;;) {
        UI_DisplayClear();                      /* 8 rows: the whole screen */
        for (uint8_t i = 0; i < K10_APRS_PRESETS; i++) {
            K10_Aprs_TextRead((uint8_t)(K10_APRS_TXT_PRESET0 + i), t);
            sprintf(row, "%u %.18s", (unsigned)(i + 1u), t);
            if (i == cur) UI_PrintStringSmallNormalInverse(row, 0, 0, i);
            else UI_PrintStringSmallNormal(row, 0, 0, i);
        }
        ST7565_BlitFullScreen();
        const KEY_Code_t k = next_key();
        if (k == KEY_UP) cur = cur ? (uint8_t)(cur - 1u) : (uint8_t)(K10_APRS_PRESETS - 1u);
        else if (k == KEY_DOWN) cur = (uint8_t)((cur + 1u) % K10_APRS_PRESETS);
        else if (k == KEY_EXIT) return;
        else if (k == KEY_MENU) {
            K10_Aprs_TextRead((uint8_t)(K10_APRS_TXT_PRESET0 + cur), t);
            if (edit_text("PRESET SMS", t, K10_APRS_TEXT_MAX, 1, false))
                K10_Aprs_TextWrite((uint8_t)(K10_APRS_TXT_PRESET0 + cur), t);
        }
    }
}

static const char kFilterName[8][6] = { "POS", "Mic-E", "OBJ", "ITEM", "MSG", "WX", "NMEA", "STAT" };

static void filter_list(void)
{
    uint8_t cur = 0;
    char row[COLS + 1];
    for (;;) {
        UI_DisplayClear();
        for (uint8_t i = 0; i < 8; i++) {
            sprintf(row, "%s %c", kFilterName[i], (gK10Aprs.filter >> i) & 1u ? '+' : '-');
            if (i == cur) UI_PrintStringSmallNormalInverse(row, 0, 0, i);
            else UI_PrintStringSmallNormal(row, 0, 0, i);
        }
        ST7565_BlitFullScreen();
        const KEY_Code_t k = next_key();
        if (k == KEY_UP) cur = cur ? (uint8_t)(cur - 1u) : 7u;
        else if (k == KEY_DOWN) cur = (uint8_t)((cur + 1u) & 7u);
        else if (k == KEY_MENU) gK10Aprs.filter ^= (uint8_t)(1u << cur);
        else if (k == KEY_EXIT) { K10_Aprs_Save(); return; }
    }
}

/* ------------------------------------------------------------ main list */
enum {
    I_POS_INTER, I_POS_PERIOD, I_POS_FMT, I_POS_SRC, I_SIDE_TONE, I_SMS_ACK, I_SMS_AUTO, I_SMS_DELAY,
    I_CALL, I_SSID, I_TO, I_TO_SSID, I_PATH, I_SYMBOL, I_FIX_POS, I_EDIT_SMS, I_INBOX, I_CLR_IN,
    I_OUTBOX, I_CLR_OUT, I_PRESET, I_INFO, I_CLR_INFO, I_FILTER, I_AUTO_TEXT, I_COUNT
};

static const char kName[I_COUNT][17] = {
    "POS INTER", "POS PERIOD", "POS SND FORMAT", "POS SOURCE", "SIDE TONE", "SMS ACK ID",
    "SMS AUTO REPLY", "SMS REPLY DELAY", "LOCAL CALLSIGN", "LOCAL SSID", "TO CALL CALLSIGN",
    "TO CALL SSID", "SIGNAL PATH", "SYMBOL", "FIX POS", "EDIT SMS", "SMS INBOX", "CLEAR INBOX",
    "SMS OUTBOX", "CLEAR OUTBOX", "PRESET SMS", "INFO BOX", "CLEAR INFO BOX", "FILTER",
    "AUTO REPLY TEXT"
};
static const char kFmt[2][7] = { "NORMAL", "Mic-E" };
static const char kSrc[3][5] = { "GNSS", "FIX", "BT" };

static void on_off(char *s, uint8_t v) { strcpy(s, v ? "ON" : "OFF"); }

static void value_text(uint8_t it, char *s)
{
    const k10_aprs_cfg_t *c = &gK10Aprs;
    s[0] = 0;
    switch (it) {
    case I_POS_INTER:  if (c->pos_inter) sprintf(s, "%us", (unsigned)c->pos_inter); else strcpy(s, "OFF"); break;
    case I_POS_PERIOD: if (c->pos_period) sprintf(s, "%us", (unsigned)c->pos_period); else strcpy(s, "OFF"); break;
    case I_POS_FMT:    strcpy(s, kFmt[c->pos_fmt]); break;
    case I_POS_SRC:    strcpy(s, kSrc[c->pos_src]); break;
    case I_SIDE_TONE:  on_off(s, c->side_tone); break;
    case I_SMS_ACK:    on_off(s, c->sms_ack); break;
    case I_SMS_AUTO:   on_off(s, c->sms_auto); break;
    case I_SMS_DELAY:  sprintf(s, "%us", (unsigned)c->sms_delay); break;
    case I_CALL:       strcpy(s, c->call[0] ? c->call : "-"); break;
    case I_SSID:       sprintf(s, "%02u", (unsigned)c->ssid); break;
    case I_TO:         strcpy(s, c->to[0] ? c->to : "-"); break;
    case I_TO_SSID:    sprintf(s, "%02u", (unsigned)c->to_ssid); break;
    case I_PATH:       strcpy(s, gK10AprsPathName[c->path]); break;
    case I_SYMBOL:     strcpy(s, gK10AprsSymbolName[c->symbol]); break;
    case I_FIX_POS: {
        char a[14], b[14];
        coord_text(c->fix_lat, false, a);
        coord_text(c->fix_lon, true, b);
        sprintf(s, "%s %s", a, b);
        break;
    }
    case I_INBOX: {
        const unsigned u = K10_AprsRx_Unread();
        if (u) sprintf(s, "%u (%u new)", (unsigned)K10_Aprs_BoxCount(K10_APRS_BOX_IN), u);
        else   sprintf(s, "%u", (unsigned)K10_Aprs_BoxCount(K10_APRS_BOX_IN));
        break;
    }
    case I_OUTBOX:     sprintf(s, "%u", (unsigned)K10_Aprs_BoxCount(K10_APRS_BOX_OUT)); break;
    case I_INFO:       sprintf(s, "%u", (unsigned)K10_Aprs_BoxCount(K10_APRS_BOX_INFO)); break;
    case I_FILTER: {
        uint8_t n = 0;
        for (uint8_t i = 0; i < 8; i++) n = (uint8_t)(n + ((c->filter >> i) & 1u));
        sprintf(s, "%u/8", (unsigned)n);
        break;
    }
    case I_AUTO_TEXT: {
        char t[K10_APRS_TEXT_MAX + 1];
        K10_Aprs_TextRead(K10_APRS_TXT_AUTO, t);
        sprintf(s, "%.20s", t);
        break;
    }
    default: break;
    }
}

static void edit_call(const char *title, char *dst)
{
    char t[K10_APRS_CALL_LEN + 1];
    strcpy(t, dst);
    if (edit_text(title, t, K10_APRS_CALL_LEN, 0, false)) {
        strcpy(dst, t);
        K10_Aprs_Save();
    }
}

static void run_item(uint8_t it)
{
    k10_aprs_cfg_t *c = &gK10Aprs;
    uint32_t v;
    uint8_t b;
    bool ok = false;

    switch (it) {
    case I_POS_INTER:  v = c->pos_inter;  ok = edit_num("POS INTER (s)", &v, K10_APRS_POS_INTER_MAX, 1, true, false); if (ok) c->pos_inter = (uint8_t)v; break;
    case I_POS_PERIOD: v = c->pos_period; ok = edit_num("POS PERIOD (s)", &v, K10_APRS_POS_PERIOD_MAX, 10, true, false); if (ok) c->pos_period = (uint16_t)v; break;
    case I_SMS_DELAY:  v = c->sms_delay;  ok = edit_num("SMS REPLY DELAY (s)", &v, K10_APRS_SMS_DELAY_MAX, 1, false, false); if (ok) c->sms_delay = (uint8_t)v; break;
    case I_SSID:       v = c->ssid;       ok = edit_num("LOCAL SSID", &v, 15, 1, false, true); if (ok) c->ssid = (uint8_t)v; break;
    case I_TO_SSID:    v = c->to_ssid;    ok = edit_num("TO CALL SSID", &v, 15, 1, false, true); if (ok) c->to_ssid = (uint8_t)v; break;
    case I_POS_FMT:    b = c->pos_fmt;    ok = edit_choice("POS SND FORMAT", kFmt[0], sizeof(kFmt[0]), 2, &b); if (ok) c->pos_fmt = b; break;
    case I_POS_SRC:    b = c->pos_src;    ok = edit_choice("POS SOURCE", kSrc[0], sizeof(kSrc[0]), 3, &b); if (ok) c->pos_src = b; break;
    case I_SIDE_TONE:  b = c->side_tone;  ok = edit_choice("SIDE TONE", "OFF\0ON", 4, 2, &b); if (ok) c->side_tone = b; break;
    case I_SMS_ACK:    b = c->sms_ack;    ok = edit_choice("SMS ACK ID", "OFF\0ON", 4, 2, &b); if (ok) c->sms_ack = b; break;
    case I_SMS_AUTO:   b = c->sms_auto;   ok = edit_choice("SMS AUTO REPLY", "OFF\0ON", 4, 2, &b); if (ok) c->sms_auto = b; break;
    case I_PATH:       b = c->path;       ok = edit_choice("SIGNAL PATH", gK10AprsPathName[0], sizeof(gK10AprsPathName[0]), K10_APRS_PATHS, &b); if (ok) c->path = b; break;
    case I_SYMBOL:     b = c->symbol;     ok = edit_choice("SYMBOL", gK10AprsSymbolName[0], sizeof(gK10AprsSymbolName[0]), K10_APRS_SYMBOLS, &b); if (ok) c->symbol = b; break;
    case I_CALL:       edit_call("LOCAL CALLSIGN", c->call); break;
    case I_TO:         edit_call("TO CALL CALLSIGN", c->to); break;
    case I_FIX_POS: {
        int32_t la = c->fix_lat, lo = c->fix_lon;
        if (edit_coord(false, &la) && edit_coord(true, &lo)) {
            c->fix_lat = la;
            c->fix_lon = lo;
            ok = true;
        }
        break;
    }
    case I_EDIT_SMS:   K10_Aprs_EditSms(); break;
    case I_INBOX:      K10_AprsRx_ClearUnread(); view_box(K10_APRS_BOX_IN); break;
    case I_OUTBOX:     view_box(K10_APRS_BOX_OUT); break;
    case I_INFO:       view_box(K10_APRS_BOX_INFO); break;
    case I_CLR_IN:     if (confirm("CLEAR INBOX?")) K10_Aprs_BoxClear(K10_APRS_BOX_IN); break;
    case I_CLR_OUT:    if (confirm("CLEAR OUTBOX?")) K10_Aprs_BoxClear(K10_APRS_BOX_OUT); break;
    case I_CLR_INFO:   if (confirm("CLEAR INFO BOX?")) K10_Aprs_BoxClear(K10_APRS_BOX_INFO); break;
    case I_PRESET:     preset_list(); break;
    case I_FILTER:     filter_list(); break;
    case I_AUTO_TEXT: {
        char t[K10_APRS_TEXT_MAX + 1];
        K10_Aprs_TextRead(K10_APRS_TXT_AUTO, t);
        if (edit_text("AUTO REPLY TEXT", t, K10_APRS_TEXT_MAX, 1, true))
            K10_Aprs_TextWrite(K10_APRS_TXT_AUTO, t);
        break;
    }
    default: break;
    }
    if (ok)
        K10_Aprs_Save();
}

void K10_Aprs_Menu(void)
{
    uint8_t cur = 0, top = 0;
    char s[40];
    wait_release();
    for (;;) {
        if (cur < top) top = cur;
        if (cur >= top + 6u) top = (uint8_t)(cur - 5u);
        head("APRS");
        sprintf(s, "%u/%u", (unsigned)(cur + 1u), (unsigned)I_COUNT);
        UI_PrintStringSmallNormal(s, 96, 0, 0);
        for (uint8_t r = 1; r <= 6u && top + r - 1u < I_COUNT; r++) {
            if (top + r - 1u == cur) UI_PrintStringSmallNormalInverse(kName[top + r - 1u], 0, 0, r);
            else UI_PrintStringSmallNormal(kName[top + r - 1u], 0, 0, r);
        }
        value_text(cur, s);
        UI_PrintStringSmallBold(s, 0, 0, 7);
        ST7565_BlitFullScreen();

        const KEY_Code_t k = next_key();
        if (k == KEY_UP) cur = cur ? (uint8_t)(cur - 1u) : (uint8_t)(I_COUNT - 1u);
        else if (k == KEY_DOWN) cur = (uint8_t)((cur + 1u) % I_COUNT);
        else if (k == KEY_MENU) run_item(cur);
        else if (k == KEY_EXIT) return;
    }
}
