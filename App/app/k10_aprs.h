#ifndef APP_K10_APRS_H
#define APP_K10_APRS_H
/* UV-K10 Pro resident APRS: what the overlay apps cannot do from the standby
 * screen. Transmitting stays in the APRS TX overlay app (it asks the position
 * through the app API, see K10_APRS_AppService).
 *  - receiving: frames decoded while squelch is open on the main screen
 *    (k10_aprs_rx.c, fed by k10_audio.c) go to the log, to the phone (stock
 *    0x02E1) and to the main-screen lines (last two stations with a position);
 *  - the log: received and sent frames, 240 x 256 B at 0x0E1000-0x0EFFFF in
 *    the stock record layout, shown by the APRS Log overlay app (the APRS RX
 *    screen): it pops up for each frame received on the main screen and opens
 *    from the side-key action APRS log (APP_K10_APRS_LOG_*);
 *  - the position APRS TX sends: menu APRSPs = GNSS / FIX / BT. */
#include <stdbool.h>
#include <stdint.h>

enum { K10_APRS_POS_GNSS = 0, K10_APRS_POS_FIX = 1, K10_APRS_POS_BT = 2 };

void     K10_APRS_Init(void);                 /* finds the newest log record */
void     K10_APRS_Service10ms(void);          /* takes decoded frames */
void     K10_APRS_Log(char dir, const uint8_t *f, uint16_t n);   /* 'R' / 'T', without FCS */
uint16_t K10_APRS_LogCount(void);
bool     K10_APRS_LastRow(uint8_t k, char *call, char *dist);    /* k 0 = newest */
/* the APRS Log app: a frame received on the main screen waits to pop up;
 * ViewStart before launching the app (popup or log), ViewDone after */
bool     K10_APRS_ViewPending(void);
void     K10_APRS_ViewStart(bool popup);
void     K10_APRS_ViewDone(void);

/* side-key action "APRS": the next APRS TX launch sends one frame and returns */
void     K10_APRS_SetOneshot(bool on);
/* overlay API k10_aprs (APP_K10_APRS_*) */
int      K10_APRS_AppService(uint8_t op, void *p, uint16_t n);
#endif
