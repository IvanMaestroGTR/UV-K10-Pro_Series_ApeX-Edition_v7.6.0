#ifndef HOST_H
#define HOST_H
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#define __disable_irq()
#define __enable_irq()
#define ADC1 (&ADC1R)
#define DMA1 0
#define TIM3 0
enum { LL_ADC_CHANNEL_8, LL_ADC_CHANNEL_9, LL_ADC_SAMPLINGTIME_41CYCLES_5, LL_ADC_REG_RANK_1, LL_ADC_REG_TRIG_EXT_TIM3_TRGO,
       LL_ADC_REG_TRIG_SOFTWARE, LL_ADC_REG_DMA_TRANSFER_UNLIMITED, LL_ADC_REG_DMA_TRANSFER_NONE, LL_ADC_REG_TRIG_EXT_RISING,
       LL_AHB1_GRP1_PERIPH_DMA1, LL_DMA_CHANNEL_1, LL_SYSCFG_DMA_MAP_ADC1, LL_DMA_DIRECTION_PERIPH_TO_MEMORY, LL_DMA_MODE_CIRCULAR,
       LL_DMA_PERIPH_NOINCREMENT, LL_DMA_PDATAALIGN_HALFWORD, LL_DMA_MEMORY_INCREMENT, LL_DMA_MDATAALIGN_HALFWORD, LL_DMA_PRIORITY_MEDIUM,
       DMA1_Channel1_IRQn, LL_APB1_GRP1_PERIPH_TIM3, LL_TIM_TRGO_UPDATE, LL_APB1_GRP2_PERIPH_ADC1,
       FUNCTION_FOREGROUND, FUNCTION_TRANSMIT, FUNCTION_MONITOR, FUNCTION_INCOMING, FUNCTION_RECEIVE };
typedef struct { uint32_t Direction, Mode, PeriphOrM2MSrcAddress, PeriphOrM2MSrcIncMode, PeriphOrM2MSrcDataSize, MemoryOrM2MDstAddress,
                 MemoryOrM2MDstIncMode, MemoryOrM2MDstDataSize, NbData, Priority; } LL_DMA_InitTypeDef;
typedef struct { uint32_t DR; } adc_t; extern adc_t ADC1R;
#define ADC1_DUMMY
#define X(...) ((void)0)
#define LL_ADC_SetChannelSamplingTime X
#define LL_ADC_REG_SetSequencerRanks X
#define LL_ADC_REG_SetTriggerSource X
#define LL_ADC_REG_SetDMATransfer X
#define LL_SYSCFG_SetDMARemap X
#define LL_DMA_StructInit(p) memset(p, 0, sizeof(*(p)))
#define LL_DMA_Init X
#define LL_DMA_ClearFlag_GI1 X
#define LL_DMA_EnableIT_HT X
#define LL_DMA_EnableIT_TC X
#define NVIC_SetPriority X
#define NVIC_EnableIRQ X
#define NVIC_DisableIRQ X
#define LL_DMA_EnableChannel X
#define LL_DMA_DisableChannel X
#define LL_AHB1_GRP1_EnableClock X
#define LL_APB1_GRP1_EnableClock X
#define LL_TIM_DisableCounter X
#define LL_TIM_EnableCounter X
#define LL_TIM_SetPrescaler X
#define LL_TIM_SetAutoReload X
#define LL_TIM_SetTriggerOutput X
#define LL_TIM_GenerateEvent_UPDATE X
#define LL_ADC_REG_StartConversionExtTrig X
#define LL_ADC_REG_StartConversionSWStart X
#define LL_ADC_ClearFlag_EOS X
#define LL_ADC_IsActiveFlag_EOS(a) 1
#define LL_ADC_REG_ReadConversionData12(a) 1234
#define LL_APB1_GRP2_ForceReset X
#define LL_APB1_GRP2_ReleaseReset X
#define LL_DMA_IsActiveFlag_HT1(a) 0
#define LL_DMA_IsActiveFlag_TC1(a) 0
#define LL_DMA_ClearFlag_HT1 X
#define LL_DMA_ClearFlag_TC1 X
uint32_t LL_DMA_GetDataLength(int d, int ch);
int LL_ADC_REG_GetTriggerSource(void *a); int LL_ADC_REG_GetDMATransfer(void *a);
void BOARD_ADC_Init(void);
extern int gCurrentFunction;
bool K10_BLE_Linked(void); bool K10_BLE_SendAudio(const uint8_t *p, uint16_t n);
/* k10_aprs.c */
enum { DISPLAY_MAIN = 1, DISPLAY_MENU = 2 }; extern int gScreenToDisplay;
typedef enum { KEY_INVALID = 19, KEY_EXIT = 13, KEY_PTT = 16, KEY_UP = 11, KEY_DOWN = 12, KEY_MENU = 10 } KEY_Code_t;
KEY_Code_t KEYBOARD_Poll(void);
void PY25Q16_ReadBuffer(uint32_t a, void *p, uint32_t n); void PY25Q16_WriteBuffer(uint32_t a, const void *p, uint32_t n, bool app);
void PY25Q16_SectorErase(uint32_t a);
void ST7565_BlitFullScreen(void); void SYSTEM_DelayMs(uint32_t ms); void UI_DisplayClear(void);
void UI_PrintStringSmallNormal(const char *s, uint8_t a, uint8_t b, uint8_t l); void UI_PrintStringSmallBold(const char *s, uint8_t a, uint8_t b, uint8_t l);
#define FONT_SMALL_PITCH 6
typedef struct { uint16_t year; uint8_t month, day, hour, min, sec; } k10_tm_t;
uint32_t K10_Clock_ToLocal(uint32_t utc); void K10_Clock_Split(uint32_t t, k10_tm_t *tm);
void UI_PrintString(const char *s, uint8_t a, uint8_t b, uint8_t l, uint8_t w);
void GUI_DisplaySmallest(const char *s, uint8_t x, uint8_t y, bool sb, bool fill);
extern uint8_t gFrameBuffer[7][128];
#define LCD_WIDTH 128
extern bool gUpdateDisplay, gUpdateStatus; extern uint8_t gSetting_k10_aprs_pos;
uint32_t K10_Clock_Utc(void); bool K10_Clock_Valid(void);
bool K10_GPS_Pos(int32_t *la, int32_t *lo); bool K10_GPS_PhonePos(int32_t *la, int32_t *lo);
void UART_K10_ForwardAprs(const uint8_t *f, uint16_t n);
#endif
