/* app/k10_audio.c + app/k10_aprs_rx.c + app/k10_aprs.c on the computer:
 *  - tones at 13.2 kHz through the real capture blocks, resampler, ADPCM and
 *    frame queue; the frames decoded as the app will (UVK10 BLE Plus);
 *  - an APRS packet as AFSK through the same blocks into the real demodulator,
 *    the log, the phone forward and the main-screen rows;
 *  - the position parsers on the APRS spec's examples; the log ring wrapping. */
#include "host.h"
#include "../../App/app/k10_aprs_rx.c"
#include "../../App/app/k10_audio.c"
#include "../../App/app/k10_aprs.c"

/* ---- stubs ---- */
int gCurrentFunction = FUNCTION_INCOMING, gScreenToDisplay = DISPLAY_MAIN;
bool gUpdateDisplay, gUpdateStatus; uint8_t gSetting_k10_aprs_pos;
adc_t ADC1R;
uint32_t LL_DMA_GetDataLength(int d, int ch) { static uint32_t n; return ++n; }
int LL_ADC_REG_GetTriggerSource(void *a) { return LL_ADC_REG_TRIG_SOFTWARE; }
int LL_ADC_REG_GetDMATransfer(void *a) { return LL_ADC_REG_DMA_TRANSFER_NONE; }
void BOARD_ADC_Init(void) {}
bool K10_BLE_Linked(void) { return true; }
KEY_Code_t KEYBOARD_Poll(void) { return KEY_INVALID; }
static uint8_t flash[0x200000];
void PY25Q16_ReadBuffer(uint32_t a, void *p, uint32_t n) { memcpy(p, flash + a, n); }
void PY25Q16_WriteBuffer(uint32_t a, const void *p, uint32_t n, bool app)
{   /* NOR: only 1 -> 0 without an erase; count the erases the driver would do */
    const uint8_t *s = p;
    for (uint32_t i = 0; i < n; i++) { if ((flash[a + i] & s[i]) != s[i]) { fprintf(stderr, "write needs an erase at %x\n", a + i); exit(9); } flash[a + i] = s[i]; }
}
static int erases;
void PY25Q16_SectorErase(uint32_t a) { memset(flash + (a & ~0xFFFu), 0xFF, 4096); erases++; }
void ST7565_BlitFullScreen(void) {} void SYSTEM_DelayMs(uint32_t ms) {} 
/* the screen as text lines, to check what the popups show */
static char scr[8][64];
void UI_PrintStringSmallNormal(const char *s, uint8_t a, uint8_t b, uint8_t l) { if (l < 8) snprintf(scr[l], 64, "%s", s); }
void UI_PrintStringSmallBold(const char *s, uint8_t a, uint8_t b, uint8_t l) { if (l < 8 && a == 0) snprintf(scr[l], 64, "%s", s); else if (l < 8) strncat(scr[l], s, 63 - strlen(scr[l])); }
void UI_PrintString(const char *s, uint8_t a, uint8_t b, uint8_t l, uint8_t w) { if (l < 8) snprintf(scr[l], 64, "%s", s); }
void GUI_DisplaySmallest(const char *s, uint8_t x, uint8_t y, bool sb, bool fill) {}
void UI_DisplayClear(void) { memset(scr, 0, sizeof scr); }
uint8_t gFrameBuffer[7][128];
uint32_t K10_Clock_ToLocal(uint32_t utc) { return utc + 8 * 3600; }
void K10_Clock_Split(uint32_t t, k10_tm_t *tm) { tm->year = 2025; tm->month = 12; tm->day = 6; tm->hour = (uint8_t)(t / 3600 % 24); tm->min = (uint8_t)(t / 60 % 60); tm->sec = (uint8_t)(t % 60); }
static void show(const char *title) { printf("     -- %s --\n", title); for (int i = 0; i < 7; i++) if (scr[i][0]) printf("     | %s\n", scr[i]); memset(scr, 0, sizeof scr); }
uint32_t K10_Clock_Utc(void) { return 1765000000u; } bool K10_Clock_Valid(void) { return true; }
bool K10_GPS_Pos(int32_t *la, int32_t *lo) { *la = 31100000; *lo = 121500000; return true; }   /* 31.1 N 121.5 E */
bool K10_GPS_PhonePos(int32_t *la, int32_t *lo) { return false; }
static uint8_t fwd[300]; static int fwdn, nfwd;
void UART_K10_ForwardAprs(const uint8_t *f, uint16_t n) { memcpy(fwd, f, n); fwdn = n; nfwd++; }

static int fails;
static void ck(bool ok, const char *m) { printf("  %s %s\n", ok ? "ok  " : "FAIL", m); fails += !ok; }

/* ---- ADPCM frames as the app decodes them ---- */
static int16_t outbuf[400000]; static int nout, nframes, seqerr, hdrerr; static int last_seq = -1;
static int16_t dp; static int di; static FILE *dump_f, *dump_r;
static int16_t dec(uint8_t c)
{
    int step = kStep[di], d = step >> 3;
    if (c & 4) d += step; if (c & 2) d += step >> 1; if (c & 1) d += step >> 2;
    int p = dp + ((c & 8) ? -d : d); dp = p > 32767 ? 32767 : p < -32768 ? -32768 : p;
    di += kIndex[c & 7]; di = di < 0 ? 0 : di > 88 ? 88 : di; return dp;
}
bool K10_BLE_SendAudio(const uint8_t *f, uint16_t n)
{
    if (n != K10_AUDIO_PAYLOAD || f[0] != 0xE6 || f[1] != 0x07 || f[2] != 165) { hdrerr++; return true; }
    if (last_seq >= 0 && f[4] != (uint8_t)(last_seq + 1)) seqerr++;
    last_seq = f[4];
    int16_t hp = (int16_t)(f[6] | f[7] << 8);
    if (nframes && (hp != dp || f[8] != di)) hdrerr++;
    dp = hp; di = f[8];
    int start = nout;
    for (int i = 0; i < 320; i++) outbuf[nout++] = dec((f[9 + i / 2] >> ((i & 1) * 4)) & 15);
    if (dump_f) { fwrite(f + 4, 1, 165, dump_f); fwrite(outbuf + start, 2, 320, dump_r); }
    nframes++; return true;
}

/* feed 13.2 kHz samples through the DMA halves, the service each 10 ms */
static long fed;
static void feed(double (*sig)(long), long count)
{
    for (long n = 0; n < count; ) {
        for (int half = 0; half < 2 && n < count; half++) {
            for (int i = 0; i < 64; i++, n++, fed++) {
                double v = sig(fed);
                au_buf[half * 64 + i] = (uint16_t)(v < 0 ? 0 : v > 4095 ? 4095 : lround(v));
            }
            block((uint8_t)(half * 64));
            while (sHead != sTail) { K10_BLE_SendAudio(sFrame[sTail % AU_SLOTS], K10_AUDIO_PAYLOAD); sTail++; }
            K10_APRS_Service10ms();
        }
    }
}

static double gF, gA;
static double sine(long n) { return 2048 + gA * sin(2 * M_PI * gF * n / 13201.3); }
static double fit(double f, double *snr)
{
    int a = nout / 2; double sc = 0, ss = 0, e = 0, w = 0;
    for (int i = a; i < nout; i++) { double t = 2 * M_PI * f * i / 8000.8; sc += outbuf[i] * cos(t); ss += outbuf[i] * sin(t); }
    int m = nout - a; sc *= 2.0 / m; ss *= 2.0 / m;
    for (int i = a; i < nout; i++) { double t = 2 * M_PI * f * i / 8000.8; double r = outbuf[i] - sc * cos(t) - ss * sin(t); e += r * r; w += pow(sc * cos(t) + ss * sin(t), 2); }
    if (snr) *snr = 10 * log10(w / (e + 1e-9));
    return hypot(sc, ss);
}
static double play_tone(double f, double amp, double secs, double *snr)
{
    nout = 0; nframes = 0; last_seq = -1;
    K10_AUDIO_Set(true); capture_start();
    gF = f; gA = amp; feed(sine, (long)(secs * 13201.3));
    capture_stop(); K10_AUDIO_Set(false);
    return fit(f, snr);
}

/* ---- AFSK: one AX.25 UI frame, 1200 bd, mark 1200 / space 2200 Hz, NRZI ---- */
static uint8_t txf[200]; static int txn;
static void addr(uint8_t *o, const char *call, int ssid, bool last)
{
    for (int i = 0; i < 6; i++) o[i] = (uint8_t)((i < (int)strlen(call) ? call[i] : ' ') << 1);
    o[6] = (uint8_t)(0x60 | ssid << 1 | (last ? 1 : 0));
}
static uint8_t bits[4000]; static int nbits;
static void put_byte(uint8_t v, bool stuff, int *ones)
{
    for (int b = 0; b < 8; b++) {
        int bit = (v >> b) & 1;
        bits[nbits++] = (uint8_t)bit;
        if (stuff) { if (bit) { if (++*ones == 5) { bits[nbits++] = 0; *ones = 0; } } else *ones = 0; }
    }
}
static double afsk_phase; static int afsk_tone = 1200; static long afsk_n0;
static double afsk(long n)
{
    long k = n - afsk_n0;
    double noise = ((rand() % 2001) - 1000) / 1000.0 * 60;       /* +-60 counts */
    if (k < 0 || k >= (long)nbits * 11) return 2048 + noise;
    static int lastbit = -1;
    int bi = (int)(k / 11);
    if (k % 11 == 0 && bi != lastbit) {                              /* NRZI: 0 changes the tone */
        lastbit = bi;
        if (!bits[bi]) afsk_tone = afsk_tone == 1200 ? 2200 : 1200;
    }
    afsk_phase += 2 * M_PI * afsk_tone / 13201.3;
    return 2048 + 700 * sin(afsk_phase) + noise;
}

int main(void)
{
    printf("audio (13.2 kHz capture -> 8000.8 Hz ADPCM frames)\n");
    double snr, ref = play_tone(1000, 1000, 2, &snr);
    char m[160];
    snprintf(m, sizeof m, "1000 Hz: %d frames in 2 s (expect 50), seq errors %d, header errors %d, SNR %.1f dB", nframes, seqerr, hdrerr, snr);
    ck(nframes >= 49 && nframes <= 51 && !seqerr && !hdrerr && snr > 18, m);
    double fs[] = { 300, 1200, 2200, 2300, 2800, 3000, 3600 };
    for (int i = 0; i < 7; i++) { double s, a = play_tone(fs[i], 1000, 1, &s); printf("     %4.0f Hz: %+6.2f dB  SNR %5.1f dB\n", fs[i], 20 * log10(a / ref), s); }
    {   /* frames for the app's Swift test */
        FILE *ff = fopen("/tmp/k10_adpcm_frames.bin", "wb"), *fr = fopen("/tmp/k10_adpcm_ref.raw", "wb");
        dump_f = ff; dump_r = fr; double s2; play_tone(1234, 1500, 0.5, &s2); dump_f = dump_r = NULL; fclose(ff); fclose(fr);
        printf("     wrote %d frames to /tmp/k10_adpcm_frames.bin (+ reference samples)\n", nframes);
    }

    printf("APRS: an AFSK packet through the capture into the demodulator\n");
    memset(flash, 0xFF, sizeof flash);
    K10_APRS_Init();
    ck(K10_APRS_LogCount() == 0, "empty log after init");
    txn = 0;
    addr(txf, "APK10P", 0, false); addr(txf + 7, "BG9KJD", 9, false); addr(txf + 14, "WIDE1", 1, true);
    txn = 21; txf[txn++] = 0x03; txf[txn++] = 0xF0;
    const char *info = "!3106.52N/12128.31E>fork1 resident RX test";
    memcpy(txf + txn, info, strlen(info)); txn += (int)strlen(info);
    uint16_t c = 0xFFFF;
    for (int i = 0; i < txn; i++) { c ^= txf[i]; for (int b = 0; b < 8; b++) c = (c & 1) ? (uint16_t)((c >> 1) ^ 0x8408) : (uint16_t)(c >> 1); }
    c ^= 0xFFFF;
    int ones = 0; nbits = 0;
    for (int i = 0; i < 40; i++) put_byte(0x7E, false, &ones);
    ones = 0;
    for (int i = 0; i < txn; i++) put_byte(txf[i], true, &ones);
    put_byte((uint8_t)c, true, &ones); put_byte((uint8_t)(c >> 8), true, &ones);
    for (int i = 0; i < 3; i++) put_byte(0x7E, false, &ones);
    K10_AUDIO_Set(false); capture_start();               /* standby screen: decoder only */
    afsk_n0 = fed + 2000; nfwd = 0;
    feed(afsk, 2000 + (long)nbits * 11 + 4000);
    capture_stop();
    ck(nfwd == 1 && fwdn == txn && memcmp(fwd, txf, (size_t)txn) == 0, "decoded once, bytes identical, forwarded to the phone (0x02E1)");
    ck(K10_APRS_LogCount() == 1, "in the log");
    char call[12], dist[16];
    const bool row = K10_APRS_LastRow(0, call, dist);
    snprintf(m, sizeof m, "main-screen row: \"%s\" \"%s\" (own position 31.1N 121.5E)", row ? call : "-", row ? dist : "-");
    ck(row && strcmp(call, "BG9KJD-9") == 0 && strcmp(dist, "W2.8km") == 0, m);   /* 2.67 km W, 0.97 km N */
    ck(K10_APRS_PopupActive(), "the stock popup is up");
    K10_APRS_DrawPopup(); show("popup");
    K10_APRS_PopupKey(KEY_UP, true, false); K10_APRS_DrawPopup(); show("popup, right: the text page");
    ck(!K10_APRS_PopupKey(KEY_PTT, true, false) && !K10_APRS_PopupActive(), "PTT closes the popup and still keys up");
    { uint8_t t[64]; memcpy(t, txf, 23); t[7] = 'B' << 1; memcpy(t + 23, "!3110.00N/12130.00E>own", 23); K10_APRS_Log('T', t, 46); }
    K10_APRS_ShowHistory(); K10_APRS_DrawPopup(); show("history list (side key 3 long)");
    K10_APRS_PopupKey(KEY_UP, true, false); K10_APRS_PopupKey(KEY_MENU, true, false); K10_APRS_DrawPopup(); show("entry 2: stock detail (HIS)");
    K10_APRS_PopupKey(KEY_UP, true, false); K10_APRS_DrawPopup(); show("entry 2: text");
    ck(K10_APRS_PopupKey(KEY_EXIT, true, false) && K10_APRS_PopupKey(KEY_EXIT, true, false) && !K10_APRS_PopupActive(), "EXIT: back to the list, EXIT: closed");
    for (int i = 0; i < 13; i++) K10_APRS_PopupTick500ms();

    printf("position parsers (APRS spec examples)\n");
    {
        int32_t la, lo; uint8_t f[80];
        addr(f, "S32U6T", 0, false); addr(f + 7, "N0CALL", 0, true); f[14] = 3; f[15] = 0xF0;
        memcpy(f + 16, "`(_fn\"Oj/", 9);
        bool ok = decode_pos(f, 25, &la, &lo);   /* 5th char '6': no +100 offset */
        snprintf(m, sizeof m, "Mic-E S32U6T `(_f -> %.4f %.4f (expect 33.4273 -12.1290)", la / 1e6, lo / 1e6);
        ck(ok && abs(la - 33427333) < 200 && abs(lo + 12129000) < 200, m);
        addr(f, "S32UPT", 0, false);             /* 'P' = digit 0 with the +100 flag */
        ok = decode_pos(f, 25, &la, &lo);
        snprintf(m, sizeof m, "Mic-E S32UPT `(_f -> %.4f %.4f (expect 33.4173 -112.1290)", la / 1e6, lo / 1e6);
        ck(ok && abs(la - 33417333) < 200 && abs(lo + 112129000) < 200, m);
        addr(f, "APRS", 0, false); memcpy(f + 16, "!/5L!!<*e7>7P[", 14);
        const bool ok2 = decode_pos(f, 30, &la, &lo);
        snprintf(m, sizeof m, "compressed /5L!!<*e7 -> %.4f %.4f (expect 49.5 -72.75)", la / 1e6, lo / 1e6);
        ck(ok2 && abs(la - 49500000) < 300 && abs(lo + 72750000) < 300, m);
    }

    printf("log ring (240 x 256 B at 0x0E1000, stock record layout)\n");
    {
        uint8_t f[40]; memcpy(f, txf, 23); f[23] = '>';
        erases = 0;
        for (int i = 0; i < 600; i++) { f[24] = (uint8_t)('A' + i % 26); f[25] = (uint8_t)('0' + i % 10); K10_APRS_Log(i & 1 ? 'T' : 'R', f, 26); }
        uint16_t n; bool newest = log_get(0, &gRec, &n);
        snprintf(m, sizeof m, "after 601 records: %u kept, newest readable (%c%c, dir %c), %d sector erases",
                 K10_APRS_LogCount(), newest ? gRec.frame[24] : '?', newest ? gRec.frame[25] : '?', newest ? gRec.dir : '?', erases);
        ck(newest && gRec.frame[24] == 'A' + 599 % 26 && gRec.frame[25] == '0' + 599 % 10 && gRec.dir == 'T' &&
           K10_APRS_LogCount() >= 224 && K10_APRS_LogCount() <= 240, m);
        bool all = true;
        for (uint16_t i = 0; i < K10_APRS_LogCount(); i++) if (!log_get(i, &gRec, &n) || gRec.frame[24] != 'A' + (599 - i) % 26) all = false;
        ck(all, "every kept record readable, newest first");
        const uint16_t cnt = K10_APRS_LogCount(); const uint32_t seq = gLogSeq;
        K10_APRS_Init();                                  /* power cycle: rescan */
        ck(K10_APRS_LogCount() == cnt && gLogSeq == seq, "after a power cycle the scan finds the same newest record and count");
        bool inside = true;
        for (uint32_t a = 0; a < 0x200000; a++) if ((a < 0x0E1000 || a >= 0x0F0000) && flash[a] != 0xFF) { inside = false; break; }
        ck(inside, "nothing written outside 0x0E1000-0x0EFFFF");
        uint16_t n2; log_get(0, &gRec, &n2);
        ck(gRec.dir == 'T' && gRec.pad[0] == 0xFF && strcmp(gRec.call, "BG9KJD-9") == 0, "stock layout: call text, then 'T' (sent) / 00 (received), FF FF FF");
    }
    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails ? 1 : 0;
}
