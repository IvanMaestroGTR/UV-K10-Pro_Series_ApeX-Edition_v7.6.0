#ifndef DRIVER_K10_BLE_H
#define DRIVER_K10_BLE_H

#include <stdbool.h>
#include <stdint.h>

/* UV-K10 Pro BLE module (transparent UART on USART3 PB10/PB11, 115200; power =
 * BK4829 GPIO5). The phone side is the module's FF12 service (FFF2 write,
 * FFF3 notify); never touch its 5833FF01 OTA service. */
extern uint8_t BLE_DMA_Buffer[256];

void     K10_BLE_SetEnabled(bool on);
bool     K10_BLE_IsEnabled(void);
void     K10_BLE_Send(const void *p, uint32_t n);
void     K10_BLE_SendFrame(const void *payload, uint16_t n);   /* AB CD .. crc DC BA */
bool     K10_BLE_Linked(void);
uint16_t K10_BLE_Crc8408(const uint8_t *p, uint16_t n);   /* stock frame CRC */
uint16_t K10_BLE_RxPos(void);            /* DMA write index into BLE_DMA_Buffer */
void     K10_BLE_Service10ms(void);
#ifdef ENABLE_K10_BLE_DEBUG
void     K10_BLE_Diag(uint8_t o[32]);   /* 0x07E8 link diagnostics */
#endif


/* receive audio frame (app/k10_audio.c): false = the link is busy, try later */
bool     K10_BLE_SendAudio(const uint8_t *payload, uint16_t n);
/* hook loaded into the module RAM (driver/k10_inject.c), command 0x07E4 */
bool     K10_BLE_Hooked(void);
uint8_t  K10_BLE_InjectCmd(const uint8_t *d, uint16_t n, uint8_t *out, bool *run);
void     K10_BLE_InjectRun(void);        /* blocking, about 3 s */

#endif
