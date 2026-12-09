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
 * AX.25 UI frames of the UV-K10 Pro resident APRS: plain position, Mic-E
 * position and message, FCS included. Hardware independent.
 */

#ifndef APP_K10_APRS_FRAME_H
#define APP_K10_APRS_FRAME_H

#include <stdint.h>
#include "app/k10_aprs.h"

#define K10_APRS_FRAME_MAX 128u

/* Each returns the frame length written to out[K10_APRS_FRAME_MAX]. spd_dkmh /
 * crs are K10_NMEA_UNKNOWN without motion. */
uint8_t K10_Aprs_FramePosition(uint8_t *out, const k10_aprs_cfg_t *c, int32_t lat, int32_t lon,
                               uint16_t spd_dkmh, uint16_t crs);
/* id 0 = no message id; peer is "CALL" or "CALL-SS" */
uint8_t K10_Aprs_FrameMessage(uint8_t *out, const k10_aprs_cfg_t *c, const char *peer, const char *text, uint16_t id);

#endif
