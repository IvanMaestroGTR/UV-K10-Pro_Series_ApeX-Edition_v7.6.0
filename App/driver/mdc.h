#ifndef DRIVER_MDC_H
#define DRIVER_MDC_H

#include <stdbool.h>
#include <stdint.h>

/* TrueMDC MDC-1200 codec (ported from TrueMDC-9M2RTX-UVK5-Firmware V1). */
#define MDC1200_FEC_K 7u
#define MDC1200_OP_CODE_PTT_ID  0x01u
#define MDC1200_OP_CODE_POST_ID 0x01u

extern const uint8_t mdc1200_sync[5];
extern const uint8_t mdc1200_sync_suc_xor[5];

extern uint8_t mdc1200_op;
extern uint8_t mdc1200_arg;
extern uint16_t mdc1200_unit_id;
extern uint8_t mdc1200_rx_ready_tick_500ms;
extern uint8_t mdc1200_rx_buffer[5 + (MDC1200_FEC_K * 2u)];
extern unsigned int mdc1200_rx_buffer_index;

void error_correction(void *data);
bool decode_data(void *data);
void xor_modulation(void *data, unsigned int size);
uint8_t *encode_data(void *data);
unsigned int MDC1200_encode_single_packet(void *data, uint8_t op, uint8_t arg, uint16_t unit_id);
void MDC1200_reset_rx(void);
bool MDC1200_process_rx_data(const void *buffer, unsigned int size, uint8_t *op, uint8_t *arg, uint16_t *unit_id);
void solve_sign(uint16_t interrupt_bits);
void MDC1200_init(void);

#endif /* DRIVER_MDC_H */
