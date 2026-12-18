
#ifndef GPS_H
#define GPS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    GPS_STATUS_NO_UART_BYTES = 0,
    GPS_STATUS_NMEA_INVALID,
    GPS_STATUS_WAITING_FOR_FIX,
    GPS_STATUS_FIX_VALID,
    GPS_STATUS_FIX_STALE,
    GPS_STATUS_COMMUNICATION_LOST,
    GPS_STATUS_COMMUNICATION_RESTORED
} gps_status_t;

typedef struct
{
    double latitude;
    double longitude;

    int year;
    int month;
    int day;

    int utc_hour;
    int utc_minute;
    int utc_second;

    int satellites;
    int fix_quality;
    int receiver_satellites;
    int receiver_fix_quality;
    bool receiver_diagnostics_fresh;
    float hdop;
    bool hdop_valid;
    bool hdop_fresh;

    uint32_t startup_elapsed_seconds;

    bool fix_valid;
    bool data_fresh;
    bool communication_active;
    bool nmea_active;

    gps_status_t status;

    uint32_t valid_rmc_count;
    uint32_t valid_gga_count;
    uint32_t parsed_rmc_count;
    uint32_t parsed_gga_count;
    uint32_t measurement_pair_rejection_count;
    uint32_t nmea_sentence_count;
    uint32_t checksum_error_count;
    uint32_t malformed_sentence_count;
    uint32_t uart_error_count;
    uint32_t uart_recovery_count;

} gps_data_t;

bool gps_init(void);
void gps_task(void *pvParameters);
void gps_get_data(gps_data_t *data);

#ifdef __cplusplus
}
#endif

#endif
