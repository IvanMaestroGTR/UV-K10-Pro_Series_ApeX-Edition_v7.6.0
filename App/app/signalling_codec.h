#ifndef APP_SIGNALLING_CODEC_H
#define APP_SIGNALLING_CODEC_H

#include <stdbool.h>
#include <stdint.h>
#include "driver/mdc.h"


void BK4819_send_MDC1200(uint8_t op, uint8_t arg, uint16_t id, uint8_t preamble_duration);
void MDC1200_SendPreID(void);
void MDC1200_SendPostID(void);
void BK4819_PlayTalkPermitTone(uint8_t mode);
void BK4819_PlayTalkPermitToneTx(uint8_t mode, bool delay_speaker_open);

#endif
