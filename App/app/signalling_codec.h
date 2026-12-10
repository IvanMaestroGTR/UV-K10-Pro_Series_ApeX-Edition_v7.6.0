#ifndef APP_SIGNALLING_CODEC_H
#define APP_SIGNALLING_CODEC_H

#include <stdint.h>
#include "driver/mdc.h"

void BK4819_send_MDC1200(uint8_t op, uint8_t arg, uint16_t id, uint8_t preamble_duration);
void MDC1200_SendPostID(void);

#endif
