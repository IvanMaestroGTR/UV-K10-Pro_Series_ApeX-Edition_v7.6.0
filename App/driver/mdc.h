/* TrueMDC MDC1200 support for the UV-K10 BK4829 radio path. */
#ifndef DRIVER_MDC_H
#define DRIVER_MDC_H

#include <stdint.h>

#ifdef ENABLE_MDC1200
#define MDC1200_FEC_K 7u

extern uint16_t mdc1200_unit_id;
extern uint8_t mdc1200_rx_ready_tick_500ms;

void MDC1200_Init(void);
void MDC1200_SendPostID(void);
void MDC1200_HandleInterrupt(uint16_t interrupt_bits);
#endif

#endif
