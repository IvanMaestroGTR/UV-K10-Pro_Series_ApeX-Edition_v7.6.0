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
#include "driver/systick.h"
#include "misc.h"
#include "py32f0xx.h"
#include "settings.h"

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
            unsigned int ones = 0;

            shift_reg = (uint8_t)((shift_reg << 1) | ((input >> bit_num) & 1u));
            const uint8_t feedback = (uint8_t)(
                ((shift_reg >> 6) ^ (shift_reg >> 5) ^
                 (shift_reg >> 2) ^ shift_reg) & 1u);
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
        MDC1200_ResetParser();
        mdc1200_rx_inverted =
            (BK4819_ReadRegister(BK4819_REG_0B) & 0x0080u) != 0u;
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
        MDC1200_ResetParser();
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

static uint16_t MDC1200_ScaleFrequency(uint32_t frequency)
{
    return (uint16_t)((frequency * 1353245u + (1u << 16)) >> 17);
}

static unsigned int MDC1200_EncodePacket(uint8_t *packet, uint8_t op,
                                         uint8_t arg, uint16_t id)
{
    uint8_t *payload = packet + MDC1200_SYNC_BYTES;
    uint8_t shift_reg = 0;
    uint16_t crc;

    static const uint8_t sync[MDC1200_SYNC_BYTES] = {
        0x07, 0x09, 0x2A, 0x44, 0x6F
    };
    memcpy(packet, sync, sizeof(sync));

    payload[0] = op;
    payload[1] = arg;
    payload[2] = (uint8_t)(id >> 8);
    payload[3] = (uint8_t)id;
    crc = CRC_Calculate(payload, 4u);
    payload[4] = (uint8_t)crc;
    payload[5] = (uint8_t)(crc >> 8);
    payload[6] = 0u;

    for (unsigned int i = 0; i < MDC1200_FEC_K; i++) {
        const uint8_t input = payload[i];
        uint8_t encoded = 0u;
        for (unsigned int bit = 0; bit < 8u; bit++) {
            shift_reg = (uint8_t)((shift_reg << 1) | ((input >> bit) & 1u));
            encoded |= (uint8_t)(
                (((shift_reg >> 6) ^ (shift_reg >> 5) ^
                  (shift_reg >> 2) ^ shift_reg) & 1u) << bit);
        }
        payload[MDC1200_FEC_K + i] = encoded;
    }

    {
        uint8_t interleaved[MDC1200_CODED_BYTES * 8u];
        unsigned int position = 0u;

        for (unsigned int i = 0; i < MDC1200_CODED_BYTES; i++) {
            const uint8_t value = payload[i];
            for (unsigned int bit = 0; bit < 8u; bit++) {
                interleaved[position] = (uint8_t)((value >> bit) & 1u);
                position += 16u;
                if (position >= sizeof(interleaved))
                    position -= (unsigned int)sizeof(interleaved) - 1u;
            }
        }

        position = 0u;
        for (unsigned int i = 0; i < MDC1200_CODED_BYTES; i++) {
            uint8_t value = 0u;
            for (int bit = 7; bit >= 0; bit--)
                if (interleaved[position++])
                    value |= (uint8_t)(1u << bit);
            payload[i] = value;
        }
    }

    {
        uint8_t previous_bit = 0u;
        const unsigned int packet_size = MDC1200_SYNC_BYTES + MDC1200_CODED_BYTES;

        for (unsigned int i = 0; i < packet_size; i++) {
            const uint8_t input = packet[i];
            uint8_t output = 0u;
            for (int bit = 7; bit >= 0; bit--) {
                const uint8_t current_bit = (uint8_t)((input >> bit) & 1u);
                if (current_bit != previous_bit)
                    output |= (uint8_t)(1u << bit);
                previous_bit = current_bit;
            }
            packet[i] = (uint8_t)(output ^ 0xFFu);
        }
    }

    return MDC1200_SYNC_BYTES + MDC1200_CODED_BYTES;
}

void MDC1200_SendPostID(void)
{
    uint8_t packet[MDC1200_RX_BYTES];
    const unsigned int packet_size =
        MDC1200_EncodePacket(packet, 0x01u, 0x00u, gEeprom.MDC1200_ID);
    uint8_t preamble_cycles = (uint8_t)(gEeprom.MDC1200_PREAMBLE_DURATION + 1u);
    uint8_t current_bit = 0u;
    const uint16_t saved_reg30 = BK4819_ReadRegister(BK4819_REG_30);
    const uint16_t reg71_1200 = MDC1200_ScaleFrequency(1200u);
    const uint16_t reg71_1800 = MDC1200_ScaleFrequency(1800u);
    const uint32_t bit_ticks_q8 = 39870u << 8;
    const uint32_t reload = SysTick->LOAD + 1u;
    const uint32_t primask = __get_PRIMASK();
    uint32_t accumulator_q8 = 0u;
    uint32_t last;

    /* Stored value 0..7 means standard preamble plus 0..7 repeats. */
    if (preamble_cycles > 8u)
        preamble_cycles = 8u;

    BK4819_EnterTxMute();
    BK4819_SetAF(BK4819_AF_MUTE);
    BK4819_WriteRegister(BK4819_REG_70,
        BK4819_REG_70_ENABLE_TONE1 | (96u << BK4819_REG_70_SHIFT_TONE1_TUNING_GAIN));
    BK4819_WriteRegister(BK4819_REG_71, reg71_1800);
    BK4819_EnableTXLink();
    BK4819_ExitTxMute();

    __disable_irq();
    last = SysTick->VAL;

#define MDC1200_SEND_SYMBOL(symbol_value) do { \
        const uint8_t bit = (uint8_t)(symbol_value); \
        if (bit != current_bit) { \
            BK4819_WriteRegister(BK4819_REG_71, bit ? reg71_1200 : reg71_1800); \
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

    if (gEeprom.MDC1200_PREAMBLE_DURATION == 0u) {
        /* Normal MDC preamble: 20 symbols at 1800 Hz, then 33 at 1200 Hz. */
        for (unsigned int symbol = 0; symbol < 20u; symbol++)
            MDC1200_SEND_SYMBOL(0u);
        for (unsigned int symbol = 0; symbol < 33u; symbol++)
            MDC1200_SEND_SYMBOL(1u);
    } else {
        /* Extended preamble: selected count of 33/20 symbol cycles. */
        for (unsigned int cycle = 0; cycle < preamble_cycles; cycle++) {
            for (unsigned int symbol = 0; symbol < 33u; symbol++)
                MDC1200_SEND_SYMBOL(0u);
            for (unsigned int symbol = 0; symbol < 20u; symbol++)
                MDC1200_SEND_SYMBOL(1u);
        }
    }

    for (unsigned int byte_index = 0; byte_index < packet_size; byte_index++) {
        for (int bit_index = 7; bit_index >= 0; bit_index--)
            MDC1200_SEND_SYMBOL((packet[byte_index] >> bit_index) & 1u);
    }
#undef MDC1200_SEND_SYMBOL

    if (!primask)
        __enable_irq();

    BK4819_EnterTxMute();
    BK4819_WriteRegister(BK4819_REG_70, 0u);
    BK4819_WriteRegister(BK4819_REG_30, saved_reg30);
    BK4819_ExitTxMute();
}

#endif
