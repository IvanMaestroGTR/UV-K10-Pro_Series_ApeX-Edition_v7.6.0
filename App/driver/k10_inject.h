#ifndef DRIVER_K10_INJECT_H
#define DRIVER_K10_INJECT_H
/* Loading a small program into the BLE module's RAM through its ROM download
 * mode and letting the ROM run it (the stock module firmware stays untouched
 * in flash; it is back after the next module power cycle). The app supplies
 * the program: a loader that starts the stock firmware and hooks it to ask the
 * phone for a 15 ms connection interval (240 B, embedded in the app).
 *
 * Only these ROM commands are ever sent: UXTDWU (handshake), rdrev+,
 * "uartrun 1 <addr>" and "uartbin c0 <addr> <len> <addr>" with the program
 * bytes and their checksum. uartbin writes RAM only. No hardware here:
 * everything goes through mi_io_t, so the same code is tested on a computer
 * against the module's real ROM in an emulator. */
#include <stdbool.h>
#include <stdint.h>

#define MI_ADDR_LO   0x29000u     /* module RAM the program may be put in */
#define MI_ADDR_HI   0x29C00u     /* exclusive: the ROM's stack is above */
#define MI_MAX_LEN   0x400u

typedef struct {
    void     (*tx)(const uint8_t *p, uint16_t n);
    int      (*rx)(void);                        /* next byte from the module, -1 = none yet */
    void     (*delay_ms)(uint32_t ms);
    uint32_t (*now_ms)(void);
    void     (*power)(bool on);                  /* module supply */
    void     (*baud)(uint32_t baud);
} mi_io_t;

enum {
    MI_OK = 0,
    MI_BAD_ARGS = 1,       /* length or address out of range */
    MI_NO_ROM = 10,        /* no answer to the handshake */
    MI_WRONG_CHIP = 11,
    MI_RUN_REFUSED = 12,   /* uartrun not accepted */
    MI_BIN_REFUSED = 13,   /* uartbin not accepted */
    MI_CHECKSUM = 14,      /* the ROM received other bytes */
    MI_NO_BOOT = 15,       /* program sent, but the stock firmware did not start (no 0x0320) */
};

/* Powers the module off and on, loads img (len bytes) to addr and lets the ROM
 * jump there. MI_OK once the stock firmware has announced itself (0x0320). The
 * link is left at 115200. */
uint8_t MI_Run(const mi_io_t *io, const uint8_t *img, uint16_t len, uint32_t addr);
#endif
