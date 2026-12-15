/* Copyright 2026 IvanMaestroGTR
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
#include "driver/mdc.h"

#ifdef ENABLE_K10

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "py32f0xx.h"
#include "driver/bk4819.h"
#include "settings.h"

#define MDC1200_FEC_K        7u
#define MDC1200_SYNC_LEN     5u
#define MDC1200_PACKET_LEN   (MDC1200_SYNC_LEN + (MDC1200_FEC_K * 2u))
#define MDC1200_TX_GAIN      96u
#define MDC1200_TX_BIT_TICKS 39870u

extern void BK4819_EnterTxMute(void);
extern void BK4819_ExitTxMute(void);
extern void BK4819_EnableTXLink(void);

static const uint8_t mdc1200_sync[MDC1200_SYNC_LEN] =
    { 0x07u, 0x09u, 0x2Au, 0x44u, 0x6Fu };

/* CRC-16/XMODEM: init 0x0000, polynomial 0x1021, no reflection or xorout.
 * This is the software-equivalent CRC routine used by TrueMDC. */
static uint16_t MDC1200_ComputeCRC(const uint8_t *data, size_t length)
{
    uint16_t crc = 0u;

    for (size_t i = 0u; i < length; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (unsigned int bit = 0u; bit < 8u; ++bit) {
            if ((crc & 0x8000u) != 0u)
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            else
                crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* TrueMDC K=7 convolutional encoder and 16x7 interleaver. */
static uint8_t *MDC1200_EncodeData(uint8_t *data)
{
    uint8_t shift_reg = 0u;

    for (unsigned int i = 0u; i < MDC1200_FEC_K; ++i) {
        uint8_t encoded = 0u;
        const uint8_t input = data[i];

        for (unsigned int bit = 0u; bit < 8u; ++bit) {
            shift_reg = (uint8_t)((shift_reg << 1) | ((input >> bit) & 1u));
            encoded |= (uint8_t)((((shift_reg >> 6) ^ (shift_reg >> 5) ^
                                   (shift_reg >> 2) ^ shift_reg) & 1u) << bit);
        }
        data[MDC1200_FEC_K + i] = encoded;
    }

    {
        uint8_t interleaved[(MDC1200_FEC_K * 2u) * 8u];
        unsigned int k = 0u;

        for (unsigned int i = 0u; i < (MDC1200_FEC_K * 2u); ++i) {
            const uint8_t value = data[i];
            for (unsigned int bit = 0u; bit < 8u; ++bit) {
                interleaved[k] = (uint8_t)((value >> bit) & 1u);
                k += 16u;
                if (k >= sizeof(interleaved))
                    k -= (unsigned int)sizeof(interleaved) - 1u;
            }
        }

        for (unsigned int i = 0u, bit_index = 0u;
             i < (MDC1200_FEC_K * 2u); ++i) {
            uint8_t value = 0u;
            for (int bit = 7; bit >= 0; --bit) {
                if (interleaved[bit_index++])
                    value |= (uint8_t)(1u << bit);
            }
            data[i] = value;
        }
    }

    return data + (MDC1200_FEC_K * 2u);
}

/* TrueMDC Motorola XOR differential modulation. */
static void MDC1200_XorModulation(uint8_t *data, size_t size)
{
    uint8_t previous_bit = 0u;

    for (size_t i = 0u; i < size; ++i) {
        const uint8_t input = data[i];
        uint8_t output = 0u;

        for (int bit = 7; bit >= 0; --bit) {
            const uint8_t current_bit = (uint8_t)((input >> bit) & 1u);
            if (current_bit != previous_bit)
                output |= (uint8_t)(1u << bit);
            previous_bit = current_bit;
        }
        data[i] = (uint8_t)(output ^ 0xFFu);
    }
}

/* Build the exact single-packet output used by TrueMDC.
 * POST ID is opcode 0x01, argument 0x00, followed by the configured unit ID. */
static size_t MDC1200_EncodePostID(uint8_t *packet, uint16_t unit_id)
{
    uint8_t *payload;
    uint8_t *end;

    memcpy(packet, mdc1200_sync, sizeof(mdc1200_sync));
    payload = packet + MDC1200_SYNC_LEN;

    payload[0] = 0x01u;
    payload[1] = 0x00u;
    payload[2] = (uint8_t)(unit_id >> 8);
    payload[3] = (uint8_t)unit_id;

    {
        const uint16_t crc = MDC1200_ComputeCRC(payload, 4u);
        payload[4] = (uint8_t)crc;
        payload[5] = (uint8_t)(crc >> 8);
        payload[6] = 0u;
    }

    end = MDC1200_EncodeData(payload);
    {
        const size_t packet_size = (size_t)(end - packet);
        MDC1200_XorModulation(packet, packet_size);
        return packet_size;
    }
}

static uint16_t MDC1200_ScaleFrequency(uint16_t frequency)
{
    return (uint16_t)((((uint32_t)frequency * 1353245u) + (1u << 16)) >> 17);
}

/* Transmit the TrueMDC FFSK stream through BK4819 Tone-1.
 * The preamble is emitted at symbol granularity so the 33/20 bit runs are
 * not rounded to whole bytes. SysTick is 48 MHz on the K10, matching the
 * timing calibration used by TrueMDC. */
void MDC1200_SendPostID(void)
{
    uint8_t packet[MDC1200_PACKET_LEN];
    const size_t packet_size = MDC1200_EncodePostID(packet, gEeprom.MDC1200_ID);
    uint8_t preamble_cycles = gEeprom.MDC1200_PREAMBLE_DURATION;
    const uint16_t saved_reg30 = BK4819_ReadRegister(BK4819_REG_30);

    /* TrueMDC uses a normal 20/33 preamble for OFF. Values +1..+7
     * select repeated extended 33/20 preamble cycles. */
    BK4819_EnterTxMute();
    BK4819_WriteRegister(BK4819_REG_70,
        BK4819_REG_70_ENABLE_TONE1 |
        ((MDC1200_TX_GAIN & 0x7Fu) << BK4819_REG_70_SHIFT_TONE1_TUNING_GAIN));
    BK4819_WriteRegister(BK4819_REG_71, MDC1200_ScaleFrequency(1800u));
    BK4819_EnableTXLink();
    BK4819_ExitTxMute();

    {
        const uint32_t bit_ticks_q8 = MDC1200_TX_BIT_TICKS << 8;
        const uint32_t reload = SysTick->LOAD + 1u;
        const uint16_t tone_1200 = MDC1200_ScaleFrequency(1200u);
        const uint16_t tone_1800 = MDC1200_ScaleFrequency(1800u);
        const uint32_t primask = __get_PRIMASK();
        uint32_t accumulator_q8 = 0u;
        uint32_t last;
        uint8_t current_bit = 0u;
        unsigned int byte_index;

        __disable_irq();
        last = SysTick->VAL;

#define MDC1200_SEND_SYMBOL(symbol_value) do { \
            const uint8_t bit = (uint8_t)(symbol_value); \
            if (bit != current_bit) { \
                BK4819_WriteRegister(BK4819_REG_71, bit ? tone_1200 : tone_1800); \
                current_bit = bit; \
            } \
            for (;;) { \
                const uint32_t now = SysTick->VAL; \
                const uint32_t delta = (last >= now) ? (last - now) : (last + reload - now); \
                last = now; \
                accumulator_q8 += delta << 8; \
                if (accumulator_q8 >= bit_ticks_q8) { \
                    accumulator_q8 -= bit_ticks_q8; \
                    break; \
                } \
            } \
        } while (0)

        if (preamble_cycles == 0u) {
            /* Standard MDC preamble: 20 x 1800 Hz, then 33 x 1200 Hz. */
            for (unsigned int symbol = 0u; symbol < 20u; ++symbol)
                MDC1200_SEND_SYMBOL(0u);
            for (unsigned int symbol = 0u; symbol < 33u; ++symbol)
                MDC1200_SEND_SYMBOL(1u);
        } else {
            /* Extended MDC preamble: repeat 33 x 1800 Hz, then 20 x 1200 Hz. */
            for (unsigned int cycle = 0u; cycle < preamble_cycles; ++cycle) {
                for (unsigned int symbol = 0u; symbol < 33u; ++symbol)
                    MDC1200_SEND_SYMBOL(0u);
                for (unsigned int symbol = 0u; symbol < 20u; ++symbol)
                    MDC1200_SEND_SYMBOL(1u);
            }
        }

        for (byte_index = 0u; byte_index < packet_size; ++byte_index) {
            for (int bit = 7; bit >= 0; --bit)
                MDC1200_SEND_SYMBOL((packet[byte_index] >> bit) & 1u);
        }

#undef MDC1200_SEND_SYMBOL

        if (primask == 0u)
            __enable_irq();
    }

    BK4819_EnterTxMute();
    BK4819_WriteRegister(BK4819_REG_70, 0u);
    BK4819_WriteRegister(BK4819_REG_30, saved_reg30);
    BK4819_ExitTxMute();
}

#endif /* ENABLE_K10 */
