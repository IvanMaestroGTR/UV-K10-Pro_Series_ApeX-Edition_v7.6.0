#include <stdbool.h>
#include <stdint.h>

#include "app/signalling_codec.h"
#include "audio.h"
#include "driver/bk4819.h"
#include "driver/systick.h"
#include "py32f0xx.h"
#include "driver/system.h"
#include "settings.h"
#include "misc.h"

#define MDC_FSK_TX_GAIN 96u
/* The K10 core clock is 48 MHz; this is the calibrated 1200-baud period
 * used by the TrueMDC transmitter. */
#define MDC_TX_BIT_TICKS 39870u

static inline uint16_t signalling_scale_freq(uint16_t freq)
{
    return (uint16_t)((((uint32_t)freq * 1353245u) + (1u << 16)) >> 17);
}

static void signalling_send_bits(const uint8_t *packet, unsigned int bytes,
                                  uint8_t initial_bit, unsigned int preamble_bits,
                                  bool mdc_preamble, unsigned int preamble_cycles)
{
    const uint32_t bit_ticks_q8 = MDC_TX_BIT_TICKS << 8;
    const uint32_t reload = SysTick->LOAD + 1u;
    const uint16_t reg1200 = signalling_scale_freq(1200u);
    const uint16_t reg1800 = signalling_scale_freq(1800u);
    const uint32_t primask = __get_PRIMASK();
    uint32_t acc_q8 = 0;
    uint32_t last;
    uint8_t cur_bit = initial_bit;

    __disable_irq();
    last = SysTick->VAL;

#define SEND_SYMBOL(v) do { \
        const uint8_t bit = (uint8_t)(v); \
        if (bit != cur_bit) { \
            BK4819_WriteRegister(BK4819_REG_71, bit ? reg1200 : reg1800); \
            cur_bit = bit; \
        } \
        for (;;) { \
            const uint32_t now = SysTick->VAL; \
            const uint32_t d = (last >= now) ? (last - now) : (last + reload - now); \
            last = now; \
            acc_q8 += d << 8; \
            if (acc_q8 >= bit_ticks_q8) { acc_q8 -= bit_ticks_q8; break; } \
        } \
    } while (0)

    if (mdc_preamble) {
        for (unsigned int cycle = 0; cycle < preamble_cycles; cycle++) {
            for (unsigned int n = 0; n < 33u; n++) SEND_SYMBOL(0u);
            for (unsigned int n = 0; n < 20u; n++) SEND_SYMBOL(1u);
        }
    } else {
        for (unsigned int n = 0; n < preamble_bits; n++)
            SEND_SYMBOL((n & 1u) == 0u ? 1u : 0u);
    }

    for (unsigned int i = 0; i < bytes; i++)
        for (int bit = 7; bit >= 0; bit--)
            SEND_SYMBOL((packet[i] >> bit) & 1u);

#undef SEND_SYMBOL
    if (!primask) __enable_irq();
}

static void signalling_begin_tx(bool local_monitor, uint16_t initial_frequency,
                                uint16_t *saved_reg30, bool *speaker_was_enabled,
                                uint16_t *saved_reg47)
{
    *saved_reg30 = BK4819_ReadRegister(BK4819_REG_30);
    *speaker_was_enabled = gEnableSpeaker;
    BK4819_EnterTxMute();
    if (local_monitor) {
        *saved_reg47 = BK4819_ReadRegister(BK4819_REG_47);
        AUDIO_AudioPathOn();
        gEnableSpeaker = true;
        BK4819_SetAF(BK4819_AF_BEEP);
    }
    BK4819_WriteRegister(BK4819_REG_70,
        BK4819_REG_70_ENABLE_TONE1 |
        ((MDC_FSK_TX_GAIN & 0x7Fu) << BK4819_REG_70_SHIFT_TONE1_TUNING_GAIN));
    BK4819_WriteRegister(BK4819_REG_71, signalling_scale_freq(initial_frequency));
    BK4819_EnableTXLink();
    BK4819_ExitTxMute();
}

static void signalling_end_tx(uint16_t saved_reg30, bool local_monitor,
                              bool speaker_was_enabled, uint16_t saved_reg47)
{
    BK4819_EnterTxMute();
    BK4819_WriteRegister(BK4819_REG_70, 0);
    BK4819_WriteRegister(BK4819_REG_30, saved_reg30);
    if (local_monitor) {
        BK4819_WriteRegister(BK4819_REG_47, saved_reg47);
        if (!speaker_was_enabled) AUDIO_AudioPathOff();
        gEnableSpeaker = speaker_was_enabled;
    }
    BK4819_ExitTxMute();
}

void BK4819_send_MDC1200(uint8_t op, uint8_t arg, uint16_t id,
                         uint8_t preamble_duration)
{
    uint8_t packet[42];
    const unsigned int packet_size = MDC1200_encode_single_packet(packet, op, arg, id);
    const bool local_monitor = gEeprom.ID_TAP;
    bool speaker_was_enabled;
    uint16_t saved_reg30, saved_reg47 = 0;
    const unsigned int cycles = preamble_duration ? preamble_duration : 1u;

    signalling_begin_tx(local_monitor, 1800u, &saved_reg30, &speaker_was_enabled, &saved_reg47);
    /* The MDC1200 payload is already differentially encoded by the native codec.
     * Bit 1 is 1200 Hz (mark), bit 0 is 1800 Hz (space). */
    signalling_send_bits(packet, packet_size, 0u, 0u, true, cycles);
    signalling_end_tx(saved_reg30, local_monitor, speaker_was_enabled, saved_reg47);
}

static void signalling_play_tone_sequence(const uint16_t *frequencies,
                                          const uint16_t *durations,
                                          unsigned int count, uint8_t gain)
{
    BK4819_EnterTxMute();
    AUDIO_AudioPathOn();
    BK4819_SetAF(BK4819_AF_BEEP);
    BK4819_Enable_AfDac_DiscMode_TxDsp();

    for (unsigned int i = 0; i < count; i++) {
        if (frequencies[i] != 0u) {
            BK4819_WriteRegister(BK4819_REG_70,
                BK4819_REG_70_ENABLE_TONE1 |
                ((gain & 0x7Fu) << BK4819_REG_70_SHIFT_TONE1_TUNING_GAIN));
            BK4819_WriteRegister(BK4819_REG_71, signalling_scale_freq(frequencies[i]));
            BK4819_ExitTxMute();
        } else {
            BK4819_WriteRegister(BK4819_REG_70, 0);
        }
        SYSTEM_DelayMs(durations[i]);
        BK4819_EnterTxMute();
    }

    AUDIO_AudioPathOff();
    BK4819_SetAF(BK4819_AF_MUTE);
    BK4819_WriteRegister(BK4819_REG_70, 0);
    BK4819_TurnsOffTones_TurnsOnRX();
}

void BK4819_PlayTalkPermitTone(uint8_t mode)
{
    static const uint16_t frequency[] = {1570, 1050, 1570, 1317};
    static const uint16_t duration[] = {100, 40, 40, 40};

    if (mode != TALK_PERMIT_TONE_ON) return;
    signalling_play_tone_sequence(frequency, duration, 4u, 55u);
    BK4819_PrepareMDC1200Receive();
}

void BK4819_PlayTalkPermitToneTx(uint8_t mode, bool delay_speaker_open)
{
    static const uint16_t frequency[] = {1570, 1050, 1570, 1317};
    static const uint16_t duration[] = {100, 40, 40, 40};

    if (mode != TALK_PERMIT_TONE_ON) return;

    BK4819_EnterTxMute();
    if (delay_speaker_open) AUDIO_AudioPathOff();
    else AUDIO_AudioPathOn();
    BK4819_SetAF(BK4819_AF_BEEP);
    BK4819_EnableTXLink();

    for (unsigned int i = 0; i < 4u; i++) {
        BK4819_WriteRegister(BK4819_REG_70,
            BK4819_REG_70_ENABLE_TONE1 |
            (55u << BK4819_REG_70_SHIFT_TONE1_TUNING_GAIN));
        BK4819_WriteRegister(BK4819_REG_71, signalling_scale_freq(frequency[i]));
        if (delay_speaker_open && i == 0u && duration[i] > 60u) {
            SYSTEM_DelayMs(60u);
            AUDIO_AudioPathOn();
            SYSTEM_DelayMs(duration[i] - 60u);
        } else {
            SYSTEM_DelayMs(duration[i]);
        }
        BK4819_WriteRegister(BK4819_REG_70, 0);
    }

    BK4819_EnterTxMute();
    BK4819_SetAF(BK4819_AF_MUTE);
    BK4819_WriteRegister(BK4819_REG_70, 0);
}

void MDC1200_SendPreID(void)
{
    const bool pre = gEeprom.ROGER == ROGER_MODE_MDC_PRE ||
                     gEeprom.ROGER == ROGER_MODE_MDC_BOTH;
    if (!pre) return;

    const uint16_t saved = BK4819_ReadRegister(BK4819_REG_30);
    BK4819_WriteRegister(BK4819_REG_30, saved & ~(1u << 2));
    SYSTEM_DelayMs((uint32_t)gEeprom.REPEATER_TAIL_TONE_ELIMINATION * 100u);

    uint8_t preamble = (gEeprom.MDC1200_PREAMBLE_WHEN == 1u) ? 0u :
                       gEeprom.MDC1200_PREAMBLE_DURATION;
    if (preamble == 1u) preamble = 0u;
    BK4819_send_MDC1200(1u, 0x80u, gEeprom.MDC1200_ID, preamble);
    BK4819_WriteRegister(BK4819_REG_30, saved | (1u << 2));
}

void MDC1200_SendPostID(void)
{
    const bool post = gEeprom.ROGER == ROGER_MODE_MDC_POST ||
                      gEeprom.ROGER == ROGER_MODE_MDC_BOTH;
    if (!post) return;

    uint8_t preamble = (gEeprom.MDC1200_PREAMBLE_WHEN == 0u) ? 0u :
                       gEeprom.MDC1200_PREAMBLE_DURATION;
    if (preamble == 1u) preamble = 0u;
    BK4819_send_MDC1200(1u, 0x00u, gEeprom.MDC1200_ID, preamble);
}
