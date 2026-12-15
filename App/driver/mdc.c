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
#include "settings.h"

#define MDC1200_FEC_K          7u
#define MDC1200_SYNC_LEN       5u
#define MDC1200_ENCODED_LEN    (MDC1200_SYNC_LEN + (MDC1200_FEC_K * 2u))
#define MDC1200_PACKET_CAP     42u
#define MDC1200_COMBINED_CAP   256u
#define MDC1200_FSK_TX_GAIN    96u

static const uint8_t MDC1200_PreambleBytes[2] = { 0x00u, 0xFFu };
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
 * Faithful port of TrueMDC MDC1200_encode_single_packet().
 * The initial 00 FF bytes are part of the encoded packet. The hardware
 * transmitter deliberately skips these two bytes when filling its FIFO,
 * exactly as the original BK4819_send_MDC1200() does.
 */
static size_t MDC1200_EncodePostID(uint8_t *packet, uint16_t unit_id)
{
    uint8_t *payload;
    uint8_t *end;
    uint16_t crc;

    memcpy(packet, MDC1200_PreambleBytes, sizeof(MDC1200_PreambleBytes));
    payload = packet + sizeof(MDC1200_PreambleBytes);
    memcpy(payload, MDC1200_Sync, sizeof(MDC1200_Sync));
    payload += MDC1200_SYNC_LEN;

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
 * Faithful BK4819 FFSK FIFO transmitter from TrueMDC's
 * BK4819_send_MDC1200(). This is intentionally NOT software tone toggling:
 * REG_58 selects hardware FFSK 1200/1800, REG_72/70 configure Tone-2,
 * and the encoded stream is clocked from the chip's FSK FIFO.
 *
 * The configured MDCPre value is passed as the original preamble-cycle
 * count. The UI's existing mapping (OFF=0, +1=2 ... +7=8) is preserved.
 */
void MDC1200_SendPostID(void)
{
    uint8_t packet[MDC1200_PACKET_CAP];
    uint8_t combined_packet[MDC1200_COMBINED_CAP];
    size_t combined_size = 0u;
    const size_t mdc_size = MDC1200_EncodePostID(packet, gEeprom.MDC1200_ID);
    const uint8_t preamble_duration = gEeprom.MDC1200_PREAMBLE_DURATION;
    const uint16_t fsk_reg59 =
        (0u << 15) | /* TX FIFO clear */
        (0u << 14) | /* RX FIFO clear */
        (0u << 13) | /* scrambling off */
        (0u << 12) | /* RX disabled */
        (0u << 11) | /* TX disabled until FIFO is loaded */
        (0u << 10) |
        (0u << 9) |
        (0u << 8) |
        (0u << 4) |  /* minimum hardware preamble */
        (1u << 3) |  /* 4-byte sync selection */
        (0u << 0);

    /* Same byte-exact alternating preamble construction as TrueMDC. */
    for (unsigned int cycle = 0u; cycle < preamble_duration; ++cycle) {
        const unsigned int space_size = (cycle == 0u) ? 1u : 4u;

        memset(combined_packet + combined_size, 0x00, space_size);
        combined_size += space_size;

        memset(combined_packet + combined_size, 0xFF, 3u);
        combined_size += 3u;
    }

    if ((combined_size + mdc_size) > sizeof(combined_packet))
        return;

    memcpy(combined_packet + combined_size, packet, mdc_size);
    combined_size += mdc_size;

    /* Hardware FFSK TX: 1200 Hz mark (Tone-2), 1800 Hz space. */
    BK4819_WriteRegister(0x58,
        (1u << 13) | /* FFSK 1200/1800 TX */
        (7u << 10) | /* FFSK 1200/1800 RX mode */
        (0u << 8) |
        (0u << 6) |
        (0u << 4) |
        (1u << 1) |
        (1u << 0));

    BK4819_WriteRegister(0x72, MDC1200_ScaleFrequency(1200u));
    BK4819_WriteRegister(0x70,
        (1u << 7) | (MDC1200_FSK_TX_GAIN & 0x7Fu));

    BK4819_WriteRegister(0x5A, 0x0000u);
    BK4819_WriteRegister(0x5B, 0x0000u);
    BK4819_WriteRegister(0x5C, 0x5625u);
    BK4819_WriteRegister(0x5D, (uint16_t)((combined_size - 1u) << 8));

    /* Clear both FIFOs, then release them before loading TX data. */
    BK4819_WriteRegister(0x59, (1u << 15) | (1u << 14) | fsk_reg59);
    BK4819_WriteRegister(0x59, fsk_reg59);

    /*
     * TrueMDC starts at combined_packet + 2: the leading 00 FF in the
     * encoded packet are intentionally not sent through the FIFO.
     * FIFO words are little-endian (first stream byte in the low byte).
     */
    {
        const size_t load_size = combined_size - 2u;
        size_t offset = 2u;

        while (offset + 1u < combined_size) {
            const uint16_t word = (uint16_t)combined_packet[offset] |
                                  ((uint16_t)combined_packet[offset + 1u] << 8);
            BK4819_WriteRegister(0x5F, word);
            offset += 2u;
        }

        if (load_size & 1u)
            BK4819_WriteRegister(0x5F, combined_packet[offset]);
    }

    BK4819_WriteRegister(0x3F, BK4819_REG_3F_FSK_TX_FINISHED);
    BK4819_WriteRegister(0x59, (1u << 11) | fsk_reg59);

    /* Same completion interrupt polling and 500 ms guard as TrueMDC. */
    {
        unsigned int timeout = 500u / 4u;

        while (timeout-- > 0u) {
            SYSTEM_DelayMs(4u);
            if (BK4819_ReadRegister(0x0C) & 1u) {
                BK4819_WriteRegister(0x02, 0u);
                if (BK4819_ReadRegister(0x02) & BK4819_REG_02_FSK_TX_FINISHED)
                    break;
            }
        }
    }

    /* Stop FFSK TX and leave the modem disabled, as in the reference port. */
    BK4819_WriteRegister(0x59, fsk_reg59);
    BK4819_WriteRegister(0x3F, 0u);
    BK4819_WriteRegister(0x70, 0u);
    BK4819_WriteRegister(0x58, 0u);
}

#endif /* ENABLE_K10 */
