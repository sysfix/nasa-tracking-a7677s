#ifndef APP_GPS_H
#define APP_GPS_H

#include <stdint.h>

/* Source of lat / lon in GpsSnapshot_t */
#define GPS_SRC_NONE  0  /* never had a position: lat / lon = 0,0 */
#define GPS_SRC_GNSS  1  /* current GNSS fix (valid = 1) */
#define GPS_SRC_HOLD  2  /* last valid GNSS position (may be reloaded from file after boot) */
#define GPS_SRC_LBS   3  /* cell-tower (LBS) position, accuracy accM meters */

typedef struct {
    double   lat;          /* Latitude (decimal degrees, 0.0 = invalid) */
    double   lon;          /* Longitude (decimal degrees) */
    double   speedKph;     /* Speed km/h */
    double   headingDeg;   /* Heading (degrees) */
    int      satellites;   /* Satellite count */
    double   totalKm;      /* Distance traveled today (km) */
    uint32_t fixTick;      /* Tick of the last GNSS sample with a position */
    int      valid;        /* 1 = valid GNSS fix that is still fresh */
    int      source;       /* GPS_SRC_* */
    int      accM;         /* Accuracy (m) when source = GPS_SRC_LBS, 0 if unknown */
} GpsSnapshot_t;

void GPS_Init(void);
void GPS_Snapshot(GpsSnapshot_t *out);
void GPS_SetAccOn(int on);
void GPS_ResetOdometer(void);
int GPS_GetSatellitesCount(void);
double GPS_GetTotalKm(void);
int GPS_IsMoving(void);
int GPS_IsParked(void);
int GPS_FormatLocalDateTime(char *dateTime, uint32_t dateTimeSize);
void GPS_OnUrcString(const char *gpsUrc);

/** Call every loop while a Server session is active: download AGPS if there has been no fix for a long time */
void GPS_AgpsPoll(void);

/** Call every loop while a Server session is active (GNSS powered): query LBS position
 *  when GPS is lost, using the LBS_* conditions in app_config.h */
void GPS_LbsPoll(void);

#endif /* APP_GPS_H */
