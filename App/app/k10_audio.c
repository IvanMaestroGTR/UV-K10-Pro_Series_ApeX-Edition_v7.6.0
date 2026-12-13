/* Receive audio: the APRS decoder on the standby screen and the phone through
 * the stock BLE module, see k10_audio.h.
 *
 * Capture as the companion K10 BLE firmware (app/k10_aprs_af.c there):
 * PB1 = ADC channel 9, TIM3 TRGO starts each conversion at 13.2 kHz, DMA
 * channel 1 fills 2 x 64 samples, the half / full interrupts feed the APRS
 * demodulator (k10_aprs_rx.c, tuned for 13.2 kHz) and, when the phone wants
 * audio, the branch's 13.2 -> 8 kHz resampler (polyphase 20 / 33, flat within
 * 0.3 dB from 300 to 3000 Hz) and the ADPCM frames. Sampling only runs while
 * squelch is open; the battery shares the regular group and is read by pausing
 * TIM3 (K10_AUDIO_ReadBattery). */

#include <string.h>
#include "app/k10_audio.h"
#include "app/k10_aprs_rx.h"
#include "ui/ui.h"
#include "driver/k10_ble.h"
#include "board.h"
#include "functions.h"
#include "py32f071_ll_adc.h"
#include "py32f071_ll_bus.h"
#include "py32f071_ll_dma.h"
#include "py32f071_ll_system.h"
#include "py32f071_ll_tim.h"

#define AU_N      64u
#define AU_TIM    TIM3
#define AU_DMA_CH LL_DMA_CHANNEL_1          /* 2 UART/GPS, 3 voice, 4/5 flash, 6 BLE, 7 backlight */
#define AU_ARR    3636u                     /* 48 MHz / 3636 = 13.2013 kHz */
#define AU_SLOTS  3u                        /* frames waiting: 120 ms (a phone command costs ~1.5 frames) */
#define AU_WRAP   255u                      /* head/tail run 0..254: a multiple of AU_SLOTS */
#define AU_NEXT(x) ((uint8_t)((x) + 1u >= AU_WRAP ? 0u : (x) + 1u))
#define L_UP      20u                       /* 13.2 kHz x 20 / 33 = 8.0008 kHz */
#define M_DOWN    33u
#define TAPS      12u

/* 240 tap low pass at 264 kHz (Kaiser 3.8, 4.2 kHz), first half, 14 bit: flat
 * within 0.3 dB from 300 to 3000 Hz, images -57 dB (K10 BLE branch k10_stream.c) */
static const int16_t kFir[L_UP * TAPS / 2u] = {
    -54, -65, -77, -89, -102, -114, -126, -138, -148, -158, -167, -174,
    -180, -183, -184, -183, -179, -173, -163, -150, -135, -115, -93, -67,
    -39, -7, 28, 65, 104, 146, 189, 233, 277, 322, 367, 410,
    452, 491, 527, 560, 589, 612, 630, 642, 647, 645, 635, 617,
    590, 555, 511, 458, 396, 326, 246, 159, 64, -38, -146, -260,
    -378, -500, -625, -750, -875, -999, -1119, -1234, -1344, -1445, -1537, -1617,
    -1685, -1739, -1776, -1797, -1798, -1779, -1739, -1677, -1592, -1482, -1349, -1190,
    -1006, -796, -562, -303, -20, 286, 615, 964, 1333, 1721, 2124, 2542,
    2972, 3412, 3859, 4312, 4767, 5221, 5673, 6118, 6556, 6982, 7394, 7789,
    8165, 8520, 8850, 9154, 9430, 9675, 9889, 10069, 10215, 10325, 10399, 10437
};

/* IMA ADPCM */
static const int16_t kStep[89] = {
    7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45,
    50, 55, 60, 66, 73, 80, 88, 97, 107, 118, 130, 143, 157, 173, 190, 209, 230,
    253, 279, 307, 337, 371, 408, 449, 494, 544, 598, 658, 724, 796, 876, 963,
    1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024, 3327,
    3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630, 9493, 10442, 11487,
    12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767
};
static const int8_t kIndex[8] = { -1, -1, -1, -1, 2, 4, 6, 8 };

static uint16_t          au_buf[2 * AU_N];
static volatile bool     au_on;             /* sampling */
static bool              sOn;               /* the phone wants audio */
static uint16_t          au_last_left;
static uint8_t           au_stuck;

static uint8_t           sFrame[AU_SLOTS][K10_AUDIO_PAYLOAD];
static volatile uint8_t  sHead, sTail;      /* free running, 0..AU_WRAP-1 */
static inline uint8_t AU_WAITING(void)       /* one read each: the DMA interrupt moves sHead */
{
    const uint8_t h = sHead, t = sTail;
    return (uint8_t)(h >= t ? h - t : h + AU_WRAP - t);
}
static uint16_t          sFill;             /* samples in the frame being built */
static uint8_t           sPhase;            /* position of the next output, 0..19 of 20 */
static uint8_t           sSkip;             /* inputs to take before the next output */
static bool              sFull;             /* this frame is left out: the link is behind */
static uint8_t           sSeq, sFlags;
static uint16_t          sDropped, sSent;
static int32_t           sDc;               /* Q8 */
static int16_t           sPred;
static uint8_t           sIdx;

static uint8_t adpcm(int16_t s)
{
    const int16_t step = kStep[sIdx];
    int32_t diff = (int32_t)s - sPred;
    uint8_t code = 0;
    if (diff < 0) { code = 8; diff = -diff; }
    int32_t d = step >> 3;
    if (diff >= step)        { code |= 4; diff -= step;        d += step; }
    if (diff >= step >> 1)   { code |= 2; diff -= step >> 1;   d += step >> 1; }
    if (diff >= step >> 2)   { code |= 1;                      d += step >> 2; }
    int32_t p = sPred + ((code & 8) ? -d : d);
    sPred = (int16_t)(p > 32767 ? 32767 : p < -32768 ? -32768 : p);
    int8_t i = (int8_t)(sIdx + kIndex[code & 7]);
    sIdx = (uint8_t)(i < 0 ? 0 : i > 88 ? 88 : i);
    return code;
}

static void output(int16_t s)
{
    uint8_t *f = sFrame[sHead % AU_SLOTS];
    if (sFill == 0)
        sFull = AU_WAITING() >= AU_SLOTS;   /* never write over a waiting frame */
    if (sFill == 0 && !sFull) {
        f[0] = (uint8_t)K10_AUDIO_ID; f[1] = (uint8_t)(K10_AUDIO_ID >> 8);
        f[2] = (uint8_t)(K10_AUDIO_PAYLOAD - 4u); f[3] = 0;
        f[4] = sSeq;
        f[5] = sFlags;
        f[6] = (uint8_t)sPred; f[7] = (uint8_t)((uint16_t)sPred >> 8);
        f[8] = sIdx;
    }
    const uint8_t c = adpcm(s);             /* also when left out: the state stays continuous */
    if (!sFull) {
        uint8_t *b = f + 9 + (sFill >> 1);
        if (sFill & 1u) *b |= (uint8_t)(c << 4); else *b = c;
    }
    if (++sFill < K10_AUDIO_SAMPLES)
        return;
    sFill = 0;
    sSeq++;
    sFlags = 0;
    if (sFull)
        sDropped++;
    else
        sHead = AU_NEXT(sHead);
}

/* 64 new samples at ring[pos..pos+63] of the 128 sample ring -> 8 kHz */
static void resample(uint8_t pos)
{
    uint8_t i = 0;
    for (;;) {
        if (sSkip > 64u - i) {
            sSkip = (uint8_t)(sSkip - (64u - i));
            return;
        }
        i = (uint8_t)(i + sSkip);           /* newest input for this output is pos + i - 1 */
        int32_t acc = 1 << 13;
        uint8_t k = sPhase;
        for (uint8_t t = 0; t < TAPS; t++, k = (uint8_t)(k + L_UP))
            acc += (int32_t)kFir[k < L_UP * TAPS / 2u ? k : L_UP * TAPS - 1u - k] * au_buf[(uint8_t)(pos + i - 1u - t) & 127u];
        acc >>= 14;                          /* 12 bit, unsigned */
        const int32_t y = (acc - 2048) * 16;
        sDc += (y * 256 - sDc) >> 10;        /* DC follows within ~0.1 s */
        const int32_t v = y - (sDc >> 8);
        output((int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v));
        sPhase = (uint8_t)(sPhase + M_DOWN);
        sSkip = (uint8_t)(sPhase / L_UP);
        sPhase = (uint8_t)(sPhase % L_UP);
    }
}

static void block(uint8_t pos)
{
    ARX_Block(au_buf + pos, AU_N);           /* the APRS demodulator, always */
    if (sOn)
        resample(pos);
}

void DMA1_Channel1_IRQHandler(void)
{
    if (LL_DMA_IsActiveFlag_HT1(DMA1)) {
        LL_DMA_ClearFlag_HT1(DMA1);
        block(0);
    }
    if (LL_DMA_IsActiveFlag_TC1(DMA1)) {
        LL_DMA_ClearFlag_TC1(DMA1);
        block(AU_N);
    }
}

static void capture_start(void)
{
    if (au_on)
        return;
    LL_ADC_SetChannelSamplingTime(ADC1, LL_ADC_CHANNEL_9, LL_ADC_SAMPLINGTIME_41CYCLES_5);
    LL_ADC_REG_SetSequencerRanks(ADC1, LL_ADC_REG_RANK_1, LL_ADC_CHANNEL_9);
    LL_ADC_REG_SetTriggerSource(ADC1, LL_ADC_REG_TRIG_EXT_TIM3_TRGO);
    LL_ADC_REG_SetDMATransfer(ADC1, LL_ADC_REG_DMA_TRANSFER_UNLIMITED);

    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_DMA1);
    LL_DMA_DisableChannel(DMA1, AU_DMA_CH);
    LL_SYSCFG_SetDMARemap(DMA1, AU_DMA_CH, LL_SYSCFG_DMA_MAP_ADC1);
    LL_DMA_InitTypeDef d;
    LL_DMA_StructInit(&d);
    d.Direction              = LL_DMA_DIRECTION_PERIPH_TO_MEMORY;
    d.Mode                   = LL_DMA_MODE_CIRCULAR;
    d.PeriphOrM2MSrcAddress  = (uint32_t)&ADC1->DR;
    d.PeriphOrM2MSrcIncMode  = LL_DMA_PERIPH_NOINCREMENT;
    d.PeriphOrM2MSrcDataSize = LL_DMA_PDATAALIGN_HALFWORD;
    d.MemoryOrM2MDstAddress  = (uint32_t)au_buf;
    d.MemoryOrM2MDstIncMode  = LL_DMA_MEMORY_INCREMENT;
    d.MemoryOrM2MDstDataSize = LL_DMA_MDATAALIGN_HALFWORD;
    d.NbData                 = 2u * AU_N;
    d.Priority               = LL_DMA_PRIORITY_MEDIUM;
    LL_DMA_Init(DMA1, AU_DMA_CH, &d);
    LL_DMA_ClearFlag_GI1(DMA1);
    LL_DMA_EnableIT_HT(DMA1, AU_DMA_CH);
    LL_DMA_EnableIT_TC(DMA1, AU_DMA_CH);
    NVIC_SetPriority(DMA1_Channel1_IRQn, 2);
    NVIC_EnableIRQ(DMA1_Channel1_IRQn);
    LL_DMA_EnableChannel(DMA1, AU_DMA_CH);

    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM3);
    LL_TIM_DisableCounter(AU_TIM);
    LL_TIM_SetPrescaler(AU_TIM, 0);
    LL_TIM_SetAutoReload(AU_TIM, AU_ARR - 1u);
    LL_TIM_SetTriggerOutput(AU_TIM, LL_TIM_TRGO_UPDATE);
    LL_TIM_GenerateEvent_UPDATE(AU_TIM);
    for (uint8_t i = 0; i < 2u * AU_N; i++)
        au_buf[i] = 2048;
    sFill = 0;
    sPhase = sSkip = 0;
    sFlags = 1;
    ARX_Reset();                             /* the phone: a gap before this frame */
    LL_ADC_REG_StartConversionExtTrig(ADC1, LL_ADC_REG_TRIG_EXT_RISING);
    LL_TIM_EnableCounter(AU_TIM);
    au_last_left = 0xFFFFu;
    au_stuck = 0;
    au_on = true;
}

static void capture_stop(void)
{
    if (!au_on)
        return;
    au_on = false;
    LL_TIM_DisableCounter(AU_TIM);
    NVIC_DisableIRQ(DMA1_Channel1_IRQn);
    LL_DMA_DisableChannel(DMA1, AU_DMA_CH);
    /* give the regular group back to the battery (as BOARD_ADC_Init) */
    LL_ADC_REG_SetDMATransfer(ADC1, LL_ADC_REG_DMA_TRANSFER_NONE);
    LL_ADC_REG_SetTriggerSource(ADC1, LL_ADC_REG_TRIG_SOFTWARE);
    LL_ADC_REG_SetSequencerRanks(ADC1, LL_ADC_REG_RANK_1, LL_ADC_CHANNEL_8);
    sFill = 0;                              /* the part of a frame is dropped */
}

/* An overlay app is about to own the ADC (af_capture, battery): stop the
 * squelch capture; K10_AUDIO_Service10ms starts it again after the app. */
void K10_AUDIO_Pause(void) { capture_stop(); }

uint8_t K10_AUDIO_Set(bool on)
{
    if (on && !K10_BLE_Linked())
        return 2;
    if (on && !sOn) {
        sHead = sTail = 0;
        sDropped = sSent = 0;
        sFill = 0;
        sPhase = sSkip = 0;
        sFlags = 1;
    }
    sOn = on;
    return 0;
}

bool K10_AUDIO_IsOn(void)     { return sOn; }

/* the frame buffers while audio is off (the BLE driver stages the module hook there) */
uint8_t *K10_AUDIO_Scratch(void) { return sOn ? NULL : sFrame[0]; }
_Static_assert(sizeof(sFrame) >= 256u, "the hook staging needs 256 B");
bool K10_AUDIO_Capturing(void) { return au_on; }

void K10_AUDIO_Status(uint8_t out[8])
{
    out[0] = sOn;
    out[1] = au_on;
    out[2] = sSeq;
    out[3] = AU_WAITING();
    out[4] = (uint8_t)sDropped; out[5] = (uint8_t)(sDropped >> 8);
    out[6] = (uint8_t)sSent;    out[7] = (uint8_t)(sSent >> 8);
}

void K10_AUDIO_Service10ms(void)
{
    if (sOn && !K10_BLE_Linked())           /* the phone is gone: stop until asked again */
        K10_AUDIO_Set(false);
    /* squelch open, and the phone wants audio or the standby screen decodes APRS */
    const bool rx = (gCurrentFunction == FUNCTION_INCOMING || gCurrentFunction == FUNCTION_MONITOR) &&
                    (sOn || gScreenToDisplay == DISPLAY_MAIN);
    const bool adc_free = au_on || (LL_ADC_REG_GetTriggerSource(ADC1) == LL_ADC_REG_TRIG_SOFTWARE &&
                                    LL_ADC_REG_GetDMATransfer(ADC1) == LL_ADC_REG_DMA_TRANSFER_NONE);
    if (rx && adc_free) capture_start(); else if (!rx) capture_stop();

    if (au_on) {                            /* a stalled DMA (ADC hung): reset the ADC */
        const uint16_t left = (uint16_t)LL_DMA_GetDataLength(DMA1, AU_DMA_CH);
        if (left != au_last_left) {
            au_last_left = left;
            au_stuck = 0;
        } else if (++au_stuck >= 3) {
            capture_stop();
            LL_APB1_GRP2_ForceReset(LL_APB1_GRP2_PERIPH_ADC1);
            LL_APB1_GRP2_ReleaseReset(LL_APB1_GRP2_PERIPH_ADC1);
            BOARD_ADC_Init();
            capture_start();
        }
    }

    if (sOn && sHead != sTail && K10_BLE_SendAudio(sFrame[sTail % AU_SLOTS], K10_AUDIO_PAYLOAD)) {
        sTail = AU_NEXT(sTail);
        sSent++;
    }
}

/* Battery while sampling: pause TIM3, one software conversion of channel 8,
 * then back to channel 9 / TIM3 / DMA. Seldom: every reading stops the sample
 * clock for some 20 us (a pause the APRS decoder rides through). */
uint16_t K10_AUDIO_ReadBattery(void)
{
    static uint16_t v;
    static uint8_t  skip;
    if (v && skip) {
        skip--;
        return v;
    }
    skip = 40;
    __disable_irq();
    LL_TIM_DisableCounter(AU_TIM);
    __enable_irq();
    for (volatile uint16_t n = 0; n < 150u; n++)
        ;
    LL_ADC_REG_SetDMATransfer(ADC1, LL_ADC_REG_DMA_TRANSFER_NONE);
    LL_ADC_REG_SetTriggerSource(ADC1, LL_ADC_REG_TRIG_SOFTWARE);
    LL_ADC_REG_SetSequencerRanks(ADC1, LL_ADC_REG_RANK_1, LL_ADC_CHANNEL_8);
    LL_ADC_ClearFlag_EOS(ADC1);
    LL_ADC_REG_StartConversionSWStart(ADC1);
    for (uint16_t n = 0; !LL_ADC_IsActiveFlag_EOS(ADC1) && n < 2000u; n++)
        ;
    v = LL_ADC_REG_ReadConversionData12(ADC1);
    LL_ADC_REG_SetSequencerRanks(ADC1, LL_ADC_REG_RANK_1, LL_ADC_CHANNEL_9);
    LL_ADC_REG_SetTriggerSource(ADC1, LL_ADC_REG_TRIG_EXT_TIM3_TRGO);
    LL_ADC_REG_SetDMATransfer(ADC1, LL_ADC_REG_DMA_TRANSFER_UNLIMITED);
    LL_ADC_REG_StartConversionExtTrig(ADC1, LL_ADC_REG_TRIG_EXT_RISING);
    LL_TIM_EnableCounter(AU_TIM);
    return v;
}
