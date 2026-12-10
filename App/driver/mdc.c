/*
 * TrueMDC MDC1200 receive decoder.
 *
 * The FEC, de-interleaving and differential decoding are ported from the
 * TrueMDC UV-K5 V1 implementation.  This module intentionally contains no
 * FleetSync, contact-list, ID-Tap or live-DTMF functionality.
 */
#include "driver/mdc.h"

#ifdef ENABLE_MDC1200

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "app/app.h"
#include "driver/bk4819-regs.h"
#include "driver/bk4819.h"
#include "driver/crc.h"

#define MDC1200_CODED_BYTES   (MDC1200_FEC_K * 2u)
#define MDC1200_SYNC_BYTES   5u
#define MDC1200_RX_BYTES     (MDC1200_SYNC_BYTES + MDC1200_CODED_BYTES)

static const uint8_t mdc1200_sync_success_xor[MDC1200_SYNC_BYTES] = {
    0xFB, 0x72, 0x40, 0x99, 0xA7
};

uint16_t mdc1200_unit_id;
uint8_t mdc1200_rx_ready_tick_500ms;

static uint8_t mdc1200_rx_buffer[MDC1200_RX_BYTES];
static uint8_t mdc1200_rx_buffer_index;
static bool mdc1200_rx_collecting;
static bool mdc1200_rx_inverted;

typedef struct {
    uint64_t shift_reg;
    uint8_t xor_bit;
    uint8_t bit_count;
    uint8_t stage;
    uint8_t data_index;
    uint8_t data[MDC1200_CODED_BYTES];
} MDC1200_RxState_t;

static MDC1200_RxState_t mdc1200_rx;

static void MDC1200_ResetParser(void)
{
    memset(&mdc1200_rx, 0, sizeof(mdc1200_rx));
}

static void MDC1200_ErrorCorrection(uint8_t *data)
{
    uint8_t shift_reg = 0;
    uint8_t syndrome = 0;

    for (unsigned int i = 0; i < MDC1200_FEC_K; i++) {
        const uint8_t input = data[i];

        for (unsigned int bit_num = 0; bit_num < 8; bit_num++) {
            const uint8_t feedback = (uint8_t)(
                ((shift_reg >> 6) ^ (shift_reg >> 5) ^
                 (shift_reg >> 2) ^ shift_reg) & 1u);
            unsigned int ones = 0;

            shift_reg = (uint8_t)((shift_reg << 1) | ((input >> bit_num) & 1u));
            syndrome = (uint8_t)((syndrome << 1) |
                ((feedback ^ (data[i + MDC1200_FEC_K] >> bit_num)) & 1u));

            if (syndrome & 0x80u) ones++;
            if (syndrome & 0x20u) ones++;
            if (syndrome & 0x04u) ones++;
            if (syndrome & 0x02u) ones++;

            if (ones >= 3u) {
                int byte_index = (int)i;
                int bit_index = (int)bit_num - 7;

                if (bit_index < 0) {
                    bit_index += 8;
                    byte_index--;
                }
                if (byte_index >= 0)
                    data[byte_index] ^= (uint8_t)(1u << bit_index);
                syndrome ^= 0xA6u;
            }
        }
    }
}

static bool MDC1200_DecodeData(uint8_t *data)
{
    uint8_t encoded[MDC1200_CODED_BYTES];
    uint8_t deinterleaved[MDC1200_CODED_BYTES * 8u];
    uint16_t crc_received;
    uint16_t crc_calculated;
    unsigned int out = 0;

    for (unsigned int column = 0; column < 16u; column++) {
        for (unsigned int row = 0; row < MDC1200_FEC_K; row++) {
            const unsigned int bit = row * 16u + column;
            deinterleaved[out++] =
                (uint8_t)((data[bit >> 3] >> ((7u - bit) & 7u)) & 1u);
        }
    }

    out = 0;
    for (unsigned int byte = 0; byte < MDC1200_CODED_BYTES; byte++) {
        uint8_t value = 0;
        for (unsigned int bit = 0; bit < 8u; bit++) {
            if (deinterleaved[out++])
                value |= (uint8_t)(1u << bit);
        }
        data[byte] = value;
    }

    memcpy(encoded, data, sizeof(encoded));
    MDC1200_ErrorCorrection(data);

    crc_calculated = CRC_Calculate(data, 4u);
    crc_received = (uint16_t)(((uint16_t)data[5] << 8) | data[4]);
    if (crc_calculated == crc_received)
        return true;

    /* Retry each coded bit once to recover residual single-bit FEC errors. */
    for (unsigned int bit = 0; bit < sizeof(encoded) * 8u; bit++) {
        memcpy(data, encoded, sizeof(encoded));
        data[bit >> 3] ^= (uint8_t)(1u << (bit & 7u));
        MDC1200_ErrorCorrection(data);

        crc_calculated = CRC_Calculate(data, 4u);
        crc_received = (uint16_t)(((uint16_t)data[5] << 8) | data[4]);
        if (crc_calculated == crc_received)
            return true;
    }

    memcpy(data, encoded, sizeof(encoded));
    return false;
}

static bool MDC1200_ProcessRxData(const uint8_t *buffer, unsigned int size)
{
    bool decoded = false;

    for (unsigned int i = 0; i < size; i++) {
        const uint8_t input = buffer[i];

        for (int bit_num = 7; bit_num >= 0; bit_num--) {
            const uint8_t bit = (uint8_t)((input >> bit_num) & 1u);
            mdc1200_rx.xor_bit = (uint8_t)((mdc1200_rx.xor_bit ^ bit) & 1u);
            mdc1200_rx.shift_reg = (mdc1200_rx.shift_reg << 1) | mdc1200_rx.xor_bit;
            mdc1200_rx.bit_count++;

            if (mdc1200_rx.stage == 0u) {
                if (mdc1200_rx.bit_count < 40u)
                    continue;

                uint64_t normal_diff = mdc1200_rx.shift_reg ^ 0x07092A446FULL;
                uint64_t inverted_diff = mdc1200_rx.shift_reg ^ 0xF8F6D5BB90ULL;
                unsigned int normal_matches = 0;
                unsigned int inverted_matches = 0;

                for (unsigned int n = 0; n < 40u; n++) {
                    normal_matches += (unsigned int)(normal_diff & 1u);
                    inverted_matches += (unsigned int)(inverted_diff & 1u);
                    normal_diff >>= 1;
                    inverted_diff >>= 1;
                }

                if ((40u - normal_matches) >= 32u ||
                    (40u - inverted_matches) >= 32u) {
                    mdc1200_rx.stage = 1u;
                    mdc1200_rx.data_index = 0u;
                    mdc1200_rx.bit_count = 0u;
                }
                continue;
            }

            if (mdc1200_rx.bit_count < 8u)
                continue;

            mdc1200_rx.bit_count = 0u;
            mdc1200_rx.data[mdc1200_rx.data_index++] =
                (uint8_t)mdc1200_rx.shift_reg;

            if (mdc1200_rx.data_index < MDC1200_CODED_BYTES)
                continue;

            if (MDC1200_DecodeData(mdc1200_rx.data)) {
                mdc1200_unit_id = (uint16_t)(
                    ((uint16_t)mdc1200_rx.data[2] << 8) |
                    mdc1200_rx.data[3]);
                mdc1200_rx_ready_tick_500ms = 10u;
                gUpdateDisplay = true;
                decoded = true;
            }

            MDC1200_ResetParser();
            if (decoded)
                return true;
        }
    }

    return decoded;
}

void MDC1200_Init(void)
{
    MDC1200_ResetParser();
    mdc1200_rx_buffer_index = 0u;
    mdc1200_rx_collecting = false;
    mdc1200_rx_inverted = false;
    mdc1200_unit_id = 0u;
    mdc1200_rx_ready_tick_500ms = 0u;
}

static void MDC1200_ReadFifo(void)
{
    const unsigned int words = BK4819_ReadRegister(BK4819_REG_5E) & 7u;

    for (unsigned int i = 0; i < words; i++) {
        uint16_t word = BK4819_ReadRegister(BK4819_REG_5F);

        if (!mdc1200_rx_collecting)
            continue;

        if (mdc1200_rx_inverted)
            word ^= 0xFFFFu;

        if (mdc1200_rx_buffer_index < MDC1200_RX_BYTES)
            mdc1200_rx_buffer[mdc1200_rx_buffer_index++] = (uint8_t)word;

        if (mdc1200_rx_buffer_index < MDC1200_RX_BYTES)
            mdc1200_rx_buffer[mdc1200_rx_buffer_index++] = (uint8_t)(word >> 8);
    }

    if (mdc1200_rx_collecting &&
        mdc1200_rx_buffer_index >= MDC1200_RX_BYTES) {
        (void)MDC1200_ProcessRxData(mdc1200_rx_buffer, MDC1200_RX_BYTES);
        mdc1200_rx_buffer_index = 0u;
        mdc1200_rx_collecting = false;
    }
}

void MDC1200_HandleInterrupt(uint16_t interrupt_bits)
{
    const bool rx_sync = (interrupt_bits & BK4819_REG_02_FSK_RX_SYNC) != 0u;
    const bool fifo_full = (interrupt_bits & BK4819_REG_02_FSK_FIFO_ALMOST_FULL) != 0u;
    const bool rx_finished = (interrupt_bits & BK4819_REG_02_FSK_RX_FINISHED) != 0u;

    if (rx_sync) {
        mdc1200_rx_inverted =
            (BK4819_ReadRegister(BK4819_REG_0B) & 0x8000u) != 0u;
        mdc1200_rx_buffer_index = MDC1200_SYNC_BYTES;
        mdc1200_rx_collecting = true;

        for (unsigned int i = 0; i < MDC1200_SYNC_BYTES; i++) {
            mdc1200_rx_buffer[i] = mdc1200_sync_success_xor[i] ^
                (mdc1200_rx_inverted ? 0xFFu : 0u);
        }
    }

    if (fifo_full || rx_finished)
        MDC1200_ReadFifo();

    if (rx_finished) {
        mdc1200_rx_buffer_index = 0u;
        mdc1200_rx_collecting = false;

        /* Re-arm the FSK receiver FIFO without disturbing the normal RX path. */
        {
            const uint16_t mask = (uint16_t)~(
                (1u << 15) | (1u << 14) | (1u << 12) | (1u << 11));
            const uint16_t base = BK4819_ReadRegister(BK4819_REG_59) & mask;
            BK4819_WriteRegister(BK4819_REG_59, (1u << 15) | (1u << 14) | base);
            BK4819_WriteRegister(BK4819_REG_59, (1u << 12) | base);
        }
    }
}

#endif
