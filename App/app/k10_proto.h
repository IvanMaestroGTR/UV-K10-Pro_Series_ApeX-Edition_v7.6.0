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
 * Radio side of the stock UV-K10 Pro serial/BLE commands (8.02.16 dispatcher
 * 0x8003468). The framing and dispatch live in app/uart.c.
 *   0x02C7 / 0x02DF  RX calibration: tune, optional squelch thresholds + crystal
 *   0x02C9           TX calibration: tune, PA bias / gain + crystal, key the TX */

#ifndef APP_K10_PROTO_H
#define APP_K10_PROTO_H

#include <stdbool.h>
#include <stdint.h>


void K10_PROTO_Tune(uint32_t hz, const uint8_t *sq, const int16_t *xtal);

/* TX calibration carrier: bias < 0 keeps the power-table bias. Ends on the
 * next tune/session command, any key, or after 30 s. */
void K10_PROTO_CalTx(uint32_t hz, int16_t bias, uint8_t gain, int16_t xtal);
void K10_PROTO_StopTx(void);
bool K10_PROTO_CalTxActive(void);

void K10_PROTO_PaHook(void);      /* radio.c, after BK4819_SetupPowerAmplifier */
void K10_PROTO_Tick500ms(void);

/* Real-time RAM-only single-VFO tune (0x07D0), no flash wear. flags: bit 0 no
 * reply, bits 7..4 squelch level + 1 (0 = keep). Simplex or cross-band RX/TX and
 * independent CTCSS tones (0.1 Hz units; 0 = off, 0xFFFF = keep).
 * Returns 0 on success, 1 if busy transmitting, 2 if frequency invalid. */
uint8_t K10_PROTO_LiveTune(uint32_t rx_hz, uint32_t tx_hz,
                           uint16_t tx_ctcss_tenths, uint16_t rx_ctcss_tenths,
                           uint8_t flags, uint8_t req_vfo,
                           uint8_t modulation, uint8_t bandwidth);

/* stock 0x02D9 / 0x02E0 / 0x02DB: Si4732 AM receiver. SiTune returns the stock
 * status byte (0 ok, 1 chip missing / failed); refclk NULL = keep. */
uint8_t K10_PROTO_SiTune(uint32_t hz, const uint16_t *refclk);
bool    K10_PROTO_SiRsq(uint8_t *rssi, uint8_t *snr);
bool    K10_PROTO_SiActive(void);
void    K10_PROTO_SiStop(void);
uint16_t K10_PROTO_SiRefclk(void);    /* stored REFCLK_FREQ, 32768 if none */

#endif
