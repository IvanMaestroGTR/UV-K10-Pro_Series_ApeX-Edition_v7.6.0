/* host: the real app_api.h asserts 32-bit pointer offsets; only what k10_aprs.c uses */
#include <stdint.h>
typedef struct { int32_t lat_cas, lon_cas; } app_gps_position_t;
enum { APP_K10_APRS_POSITION = 0, APP_K10_APRS_LOG_TX = 1, APP_K10_APRS_ONESHOT = 2 };
