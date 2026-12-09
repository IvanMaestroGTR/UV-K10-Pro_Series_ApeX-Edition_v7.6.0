#ifndef APP_K10_GPS_H
#define APP_K10_GPS_H

#include <stdbool.h>
#include <stdint.h>

/* UV-K10 Pro built-in GNSS. The "GPS" setting (menu / side-key action) keeps
 * the module on in the background; K10_GPS_Page() is the status page. */
void K10_GPS_Page(void);
void K10_GPS_SetEnabled(bool on);
void K10_GPS_Service10ms(void);
bool K10_GPS_HasFix(void);
bool K10_GPS_Active(void);     /* GPS on and NMEA coming */
uint8_t K10_GPS_FixType(void); /* 0 unknown, 1 none, 2 2D, 3 3D (GSA) */
bool K10_GPS_Speed(uint16_t *dkmh);   /* 0.1 km/h */
bool K10_GPS_Course(uint16_t *deg);   /* 0..359, not reported when standing still */
/* APRS "CCC/SSS" course/speed extension of the GNSS fix: 7 characters, or 0
 * when there is no fix, no course or the radio is standing still. */
uint8_t K10_GPS_AprsMotion(char out[7]);
bool K10_GPS_AprsPos(char lat[9], char lon[10]);
bool K10_GPS_Pos(int32_t *lat_ude, int32_t *lon_ude);
bool K10_GPS_ParseAprs(const char *la, const char *lo, int32_t *lat_ude, int32_t *lon_ude);
bool K10_GPS_Epoch(uint32_t *t);
bool K10_GPS_Utc(uint8_t hms[3]);
/* position from the phone (BLE handshake 0x02BC): lat/lon ddmm.mmmm x 10000 */
void K10_GPS_SetPhonePos(uint32_t lat, char ns, uint32_t lon, char ew);
bool K10_GPS_PhonePos(int32_t *lat_ude, int32_t *lon_ude);
/* for overlay apps (API gps_position): the GNSS fix, else the phone's
 * position; centi-arcseconds (360000 per degree) */
bool K10_GPS_AppPos(int32_t *lat_cas, int32_t *lon_cas);

#endif
