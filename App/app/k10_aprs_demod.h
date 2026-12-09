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
 * Bell 202 AFSK 1200 baud demodulator and AX.25 HDLC receiver for the UV-K10 Pro
 * resident APRS. Hardware independent: one ADC sample at a time at 9.6 kHz
 * (8 samples per bit); a UI frame with a good FCS goes to the callback.
 *
 * It is the demodulator of the APRS RX overlay app (apps/aprsrx, modelled and
 * tested in its test/model_rx.py): DC tracker, band-pass at 1625 Hz, sliding
 * 1200 / 2200 Hz quadrature correlators over one bit, per-tone AGC, then three
 * slicers (mark / space weights 2:3, 1:1, 3:2), each with its DPLL, NRZI,
 * bit-unstuffing, CRC-16/X.25 and a plausibility check of the address field.
 */

#ifndef APP_K10_APRS_DEMOD_H
#define APP_K10_APRS_DEMOD_H

#include <stdint.h>

#define K10_DEMOD_FRAME_MAX 192u    /* address, control, PID, info and FCS */

/* frame: n bytes, the last two are the FCS */
typedef void (*k10_demod_frame_cb)(const uint8_t *frame, uint16_t n);

void K10_Demod_Reset(k10_demod_frame_cb cb);
void K10_Demod_Feed(uint16_t adc);

#endif
