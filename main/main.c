
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "gps.h"
#include "solar_calc.h"
#include "azimuth_tracker.h"
#include "tracker_console.h"

#define LOCATION_RECALC_DISTANCE_M 100.0
#define DEG_TO_RAD 0.01745329251994329577

static double distance_meters(double lat1, double lon1,
                              double lat2, double lon2)
{
    const double earth_radius_m = 6371000.0;
    const double lat1_rad = lat1 * DEG_TO_RAD;
    const double lat2_rad = lat2 * DEG_TO_RAD;
    const double delta_lat = (lat2 - lat1) * DEG_TO_RAD;
    const double delta_lon = (lon2 - lon1) * DEG_TO_RAD;
    double a = sin(delta_lat / 2.0) * sin(delta_lat / 2.0) +
        cos(lat1_rad) * cos(lat2_rad) *
        sin(delta_lon / 2.0) * sin(delta_lon / 2.0);
    if (a > 1.0)
    {
        a = 1.0;
    }
    return earth_radius_m * 2.0 * atan2(sqrt(a), sqrt(1.0 - a));
}

static void print_gps_solar(const gps_data_t *gps,
                            const solar_data_t *solar)
{
    printf("\n=====================================================\n");
    printf("               GPS + SOLAR CALCULATIONS\n");
    printf("=====================================================\n");

    printf("GPS Status            : VALID\n");

    printf("Latitude              : %.6f\n", gps->latitude);
    printf("Longitude             : %.6f\n", gps->longitude);

    printf("Date (DD/MM/YYYY)     : %02d/%02d/%04d\n",
           gps->day, gps->month, gps->year);

    printf("UTC Time              : %02d:%02d:%02d\n",
           gps->utc_hour,
           gps->utc_minute,
           gps->utc_second);

    /* Convert UTC to IST for display */
    int ist_hour = gps->utc_hour + 5;
    int ist_minute = gps->utc_minute + 30;
    int ist_second = gps->utc_second;

    if (ist_minute >= 60) {
        ist_minute -= 60;
        ist_hour++;
    }

    if (ist_hour >= 24) {
        ist_hour -= 24;
    }

    printf("IST Time              : %02d:%02d:%02d\n",
           ist_hour, ist_minute, ist_second);

    printf("Satellites            : %d\n", gps->satellites);

    printf("-----------------------------------------------------\n");

    printf("Day Number            : %d\n", solar->day_number);
    printf("Equation of Time      : %.4f min\n",
           solar->equation_of_time);
    printf("Time Correction       : %.4f min\n",
           solar->time_correction);
    printf("Local Solar Time      : %.4f hours\n",
           solar->local_solar_time);
    printf("Hour Angle            : %.4f deg\n",
           solar->hour_angle);
    printf("Declination           : %.4f deg\n",
           solar->declination);
    printf("Zenith                : %.4f deg\n",
           solar->zenith_angle);
    printf("Elevation             : %.4f deg\n",
           solar->elevation_angle);
    printf("Azimuth               : %.4f deg\n",
           solar->azimuth_angle);

    printf("=====================================================\n");
}

static const char *gps_status_text(gps_status_t status)
{
    switch (status)
    {
        case GPS_STATUS_NO_UART_BYTES: return "No UART bytes received yet";
        case GPS_STATUS_NMEA_INVALID: return "UART bytes arriving, no valid NMEA";
        case GPS_STATUS_WAITING_FOR_FIX: return "Valid NMEA; awaiting GNSS fix (check antenna/sky if prolonged)";
        case GPS_STATUS_FIX_VALID: return "GPS fix valid";
        case GPS_STATUS_FIX_STALE: return "GPS fix stale or explicitly lost";
        case GPS_STATUS_COMMUNICATION_LOST: return "GPS communication lost";
        case GPS_STATUS_COMMUNICATION_RESTORED: return "GPS communication restored";
        default: return "Unknown GPS status";
    }
}

static void print_gps_diagnostics(const gps_data_t *gps)
{
    if (!gps->fix_valid)
    {
        printf("\n[GPS WAIT] uptime %lu s | %s | UART %s | NMEA %s\n",
               (unsigned long)gps->startup_elapsed_seconds,
               gps_status_text(gps->status),
               gps->communication_active ? "active" : "silent",
               gps->nmea_active ? "recent" : "invalid/stale");
        printf("GGA %s: satellites %d, quality %d | parsed RMC/GGA %lu/%lu | checksum %lu, malformed %lu, UART errors %lu, recoveries %lu\n",
               gps->receiver_diagnostics_fresh ? "recent" : "last",
               gps->receiver_satellites, gps->receiver_fix_quality,
               (unsigned long)gps->parsed_rmc_count,
               (unsigned long)gps->parsed_gga_count,
               (unsigned long)gps->checksum_error_count,
               (unsigned long)gps->malformed_sentence_count,
               (unsigned long)gps->uart_error_count,
               (unsigned long)gps->uart_recovery_count);
        return;
    }

    printf("\n[GPS DIAGNOSTICS] uptime %lu s | %s\n",
           (unsigned long)gps->startup_elapsed_seconds,
           gps_status_text(gps->status));
    printf("UART: %s | NMEA: %s | Fix: %s\n",
           gps->communication_active ? "active" : "unavailable",
           gps->nmea_active ? "active" : "not recent",
           gps->fix_valid ? "valid" : "invalid");
    printf("%s GGA satellites: %d | fix quality: %d\n",
           gps->receiver_diagnostics_fresh ? "Recent" : "Last",
           gps->receiver_satellites, gps->receiver_fix_quality);
    if (gps->fix_valid)
    {
        printf("Validated snapshot satellites: %d | Fix quality: %d\n",
               gps->satellites, gps->fix_quality);
    }
    if (gps->hdop_valid && gps->hdop_fresh)
    {
        printf("HDOP: %.2f | valid: yes | fresh: yes\n", (double)gps->hdop);
    }
    else
    {
        printf("HDOP: %.2f | valid: %s | fresh: no\n",
               (double)gps->hdop, gps->hdop_valid ? "yes" : "no");
    }

    if (gps->fix_valid)
    {
        printf("Fresh position: %.6f, %.6f | UTC %02d/%02d/%04d %02d:%02d:%02d\n",
               gps->latitude, gps->longitude,
               gps->day, gps->month, gps->year,
               gps->utc_hour, gps->utc_minute, gps->utc_second);
    }
    else
    {
        printf("Fresh position/date/time: unavailable (stale coordinates are suppressed)\n");
    }

    printf("Parsed RMC/GGA: %lu/%lu | Accepted RMC/GGA: %lu/%lu | Pair rejects: %lu | NMEA: %lu | Checksum errors: %lu | Malformed: %lu | UART errors: %lu | UART recovery attempts: %lu\n",
           (unsigned long)gps->parsed_rmc_count,
           (unsigned long)gps->parsed_gga_count,
           (unsigned long)gps->valid_rmc_count,
           (unsigned long)gps->valid_gga_count,
           (unsigned long)gps->measurement_pair_rejection_count,
           (unsigned long)gps->nmea_sentence_count,
           (unsigned long)gps->checksum_error_count,
           (unsigned long)gps->malformed_sentence_count,
           (unsigned long)gps->uart_error_count,
           (unsigned long)gps->uart_recovery_count);
}

void app_main(void)
{
    gps_data_t gps = {0};
    solar_data_t solar = {0};
    azimuth_tracker_config_t tracker_config;

    while (!gps_init())
    {
        printf("GPS initialization failed; retrying in 5 seconds.\n");
        vTaskDelay(pdMS_TO_TICKS(5000));
    }

    azimuth_tracker_get_default_config(&tracker_config);
    if (!azimuth_tracker_init(&tracker_config)) {
        printf("Physical azimuth motor initialization failed; inspect the motor error. Tracking remains disabled.\n");
    }
    if (!tracker_console_init()) {
        printf("Tracker serial console initialization failed; no bench commands are available.\n");
    }

    /* Finish shared-state and UART-console setup before GPS can log from its task. */
    while (xTaskCreate(
               gps_task,
               "gps_task",
               6144,
               NULL,
               5,
               NULL) != pdPASS)
    {
        printf("GPS task creation failed; retrying in 5 seconds.\n");
        vTaskDelay(pdMS_TO_TICKS(5000));
    }

    printf("\nWaiting for GPS fix...\n");

    TickType_t last_diagnostic_ticks = xTaskGetTickCount();
    TickType_t last_solar_ticks = 0;
    bool have_current_solar_output = false;
    bool previous_fix_valid = false;
    double last_solar_latitude = 0.0;
    double last_solar_longitude = 0.0;

    while (1) {
        gps_get_data(&gps);
        tracker_console_process(&gps);
        azimuth_tracker_process(&gps);

        TickType_t now = xTaskGetTickCount();
        if ((now - last_diagnostic_ticks) >= pdMS_TO_TICKS(10000))
        {
            print_gps_diagnostics(&gps);
            last_diagnostic_ticks = now;
        }

        if (gps.fix_valid) {
            if (!previous_fix_valid)
            {
                /* Use the newly acquired location immediately after a fix returns. */
                have_current_solar_output = false;
            }

            const bool location_changed = have_current_solar_output &&
                distance_meters(last_solar_latitude, last_solar_longitude,
                                gps.latitude, gps.longitude) >=
                    LOCATION_RECALC_DISTANCE_M;

            if (!have_current_solar_output || location_changed ||
                (now - last_solar_ticks) >= pdMS_TO_TICKS(60000))
            {
                memset(&solar, 0, sizeof(solar));

                /* Always calculate from the latest valid GPS snapshot. */
                solar.latitude = gps.latitude;
                solar.longitude = gps.longitude;
                solar.day = gps.day;
                solar.month = gps.month;
                solar.year = gps.year;
                solar.utc_hour = gps.utc_hour;
                solar.utc_minute = gps.utc_minute;
                solar.utc_second = gps.utc_second;

                if (solar_calculate(&solar))
                {
                    print_gps_solar(&gps, &solar);
                    last_solar_ticks = now;
                    last_solar_latitude = gps.latitude;
                    last_solar_longitude = gps.longitude;
                    have_current_solar_output = true;
                }
                else
                {
                    printf("Solar calculation rejected invalid GPS date, time, or location.\n");
                    have_current_solar_output = false;
                }
            }
        } else {
            if (previous_fix_valid)
            {
                printf("\nGPS fix is stale or invalid; suppressing solar calculations until a fresh fix returns.\n");
            }
            else if (gps.startup_elapsed_seconds < 10)
            {
                printf("\rWaiting for valid GPS fix...");
                fflush(stdout);
            }
            have_current_solar_output = false;
        }

        previous_fix_valid = gps.fix_valid;
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
