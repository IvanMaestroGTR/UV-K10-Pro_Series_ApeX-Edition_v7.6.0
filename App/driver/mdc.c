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

#include "driver/bk4819.h"
#include "driver/system.h"
#include "py32f0xx.h"
#include "settings.h"

#define MDC1200_FEC_K          7u
#define MDC1200_SYNC_LEN       5u
#define MDC1200_ENCODED_LEN    (MDC1200_SYNC_LEN + (MDC1200_FEC_K * 2u))
#define MDC1200_PACKET_CAP     42u
#define MDC1200_FSK_TX_GAIN    96u
#define MDC_TX_BIT_TICKS       39870u
static const uint8_t MDC1200_Sync[MDC1200_SYNC_LEN] =
    { 0x07u, 0x09u, 0x2Au, 0x44u, 0x6Fu };

/* CRC-16/XMODEM, matching TrueMDC's compute_crc(): init 0, poly 0x1021. */
static uint16_t MDC1200_ComputeCRC(const uint8_t *data, size_t length)
{
    uint16_t crc = 0u;

    while (length-- != 0u) {
        crc ^= (uint16_t)(*data++) << 8;
        for (unsigned int bit = 0u; bit < 8u; ++bit) {
            if ((crc & 0x8000u) != 0u)
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            else
                crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* Port of TrueMDC encode_data(): K=7 convolutional FEC and 16x7 interleave. */
static uint8_t *MDC1200_EncodeData(uint8_t *data)
{
    uint8_t shift_reg = 0u;

    for (unsigned int i = 0u; i < MDC1200_FEC_K; ++i) {
        const uint8_t input = data[i];
        uint8_t encoded = 0u;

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

/* Port of TrueMDC xor_modulation(), including its initial previous_bit = 0. */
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

/*
 * Port of TrueMDC Gen8.5 MDC1200_encode_single_packet().
 * Gen8.5 starts the encoded packet at the 5-byte sync word. It does NOT
 * prepend the legacy 00 FF bytes used by the old hardware-FSK transmitter.
 */
static size_t MDC1200_EncodePostID(uint8_t *packet, uint16_t unit_id)
{
    uint8_t *payload;
    uint8_t *end;
    uint16_t crc;

    memcpy(packet, MDC1200_Sync, sizeof(MDC1200_Sync));
    payload = packet + MDC1200_SYNC_LEN;

    payload[0] = 0x01u; /* POST ID opcode */
    payload[1] = 0x00u;
    payload[2] = (uint8_t)(unit_id >> 8);
    payload[3] = (uint8_t)unit_id;

    crc = MDC1200_ComputeCRC(payload, 4u);
    payload[4] = (uint8_t)crc;
    payload[5] = (uint8_t)(crc >> 8);
    payload[6] = 0u;

    end = MDC1200_EncodeData(payload);
    MDC1200_XorModulation(packet, (size_t)(end - packet));
    return (size_t)(end - packet);
}

static uint16_t MDC1200_ScaleFrequency(uint16_t frequency)
{
    return (uint16_t)((((uint32_t)frequency * 1353245u) + (1u << 16)) >> 17);
}

/*
 * TrueMDC Gen8.5 software FFSK transmitter.
 *
 * The BK4829's Tone-1 generator (REG_70/REG_71) is the modem. REG_58,
 * REG__59, the FSK FIFO, and the hardware FFSK packet engine are never used.
 * Each 1200-baud symbol is timed from SysTick while the tone generator
 * switches between 1200 Hz (mark/1) and 1800 Hz (space/0).
 */
void MDC1200_SendPostID(void)
{
    uint16_t saved_reg30;
    uint8_t packet[MDC1200_PACKET_CAP];
    const uint8_t preamble_duration = gEeprom.MDC1200_PREAMBLE_DURATION;
    const unsigned int preamble_cycles =
        (preamble_duration != 0u) ? preamble_duration : 1u;
    const unsigned int mdc_size =
        (unsigned int)MDC1200_EncodePostID(packet, gEeprom.MDC1200_ID);

    saved_reg30 = BK4819_ReadRegister(BK4819_REG_30);
    BK4819_EnterTxMute();

    BK4819_WriteRegister(BK4819_REG_70,
                         BK4819_REG_70_ENABLE_TONE1 |
                         ((MDC1200_FSK_TX_GAIN & 0x7Fu) <<
                          BK4819_REG_70_SHIFT_TONE1_TUNING_GAIN));

    /* Start at 1800 Hz: bit 0 / space. */
    BK4819_WriteRegister(BK4819_REG_71, MDC1200_ScaleFrequency(1800u));

    BK4819_EnableTXLink();
    BK4819_ExitTxMute();

    /*
     * Match Gen8.5 timing exactly: SysTick is clocked at 48 MHz and the
     * calibrated symbol period is 39,870 ticks. IRQs are masked for this
     * short signalling burst to avoid scheduler/ISR timing jitter.
     */
    {
        const uint32_t bit_ticks_q8 = MDC_TX_BIT_TICKS << 8;
        const uint32_t reload       = SysTick->LOAD + 1u;
        const uint16_t reg71_1200   = MDC1200_ScaleFrequency(1200u);
        const uint16_t reg71_1800   = MDC1200_ScaleFrequency(1800u);
        const uint32_t primask      = __get_PRIMASK();
        uint32_t acc_q8 = 0u;
        uint32_t last;
        uint8_t cur_bit = 0u;
        unsigned int byte_index;

        __disable_irq();
        last = SysTick->VAL;

#define MDC_TX_SEND_SYMBOL(symbol_value) do { \
            const uint8_t bit = (uint8_t)(symbol_value); \
            if (bit != cur_bit) { \
                BK4819_WriteRegister(BK4819_REG_71, bit ? reg71_1200 : reg71_1800); \
                cur_bit = bit; \
            } \
            for (;;) { \
                const uint32_t now = SysTick->VAL; \
                const uint32_t delta = (last >= now) ? (last - now) : (last + reload - now); \
                last = now; \
                acc_q8 += delta << 8; \
                if (acc_q8 >= bit_ticks_q8) { \
                    acc_q8 -= bit_ticks_q8; \
                    break; \
                } \
            } \
        } while (0)

        /*
         * Gen8.5 preamble: 33 space symbols (1800 Hz), then 20 mark
         * symbols (1200 Hz), repeated preamble_cycles times. With MDCPre
         * OFF the normal one-cycle preamble is still sent; +1..+7 use the
         * stored 2..8 extended cycles exactly as the current menu maps them.
         */
        for (unsigned int cycle = 0u; cycle < preamble_cycles; ++cycle) {
            for (unsigned int symbol = 0u; symbol < 33u; ++symbol)
                MDC_TX_SEND_SYMBOL(0u);
            for (unsigned int symbol = 0u; symbol < 20u; ++symbol)
                MDC_TX_SEND_SYMBOL(1u);
        }

        /* Encoded sync and payload, MSB-first, exactly as Gen8.5. */
        for (byte_index = 0u; byte_index < mdc_size; ++byte_index) {
            for (int bit_index = 7; bit_index >= 0; --bit_index)
                MDC_TX_SEND_SYMBOL((packet[byte_index] >> bit_index) & 1u);
        }

#undef MDC_TX_SEND_SYMBOL

        if (primask == 0u)
            __enable_irq();
    }

    /* Stop Tone-1 and restore the transmit path exactly as Gen8.5 does. */
    BK4819_EnterTxMute();
    BK4819_WriteRegister(BK4819_REG_70, 0u);
    BK4819_WriteRegister(BK4819_REG_30, saved_reg30);
    BK4819_ExitTxMute();
}

#endif /* ENABLE_K10 */
