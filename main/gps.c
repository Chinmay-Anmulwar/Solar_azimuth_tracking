#include "gps.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"

#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_log.h"

#include "minmea.h"

#define GPS_UART_PORT              UART_NUM_2
#define GPS_ESP_TX_PIN             GPIO_NUM_26
#define GPS_ESP_RX_PIN             GPIO_NUM_25
#define GPS_BAUD_RATE              9600

/* Physical wiring: GPS TX -> ESP32 GPIO25; GPS RX -> ESP32 GPIO26. */

#define GPS_RX_BUFFER_SIZE         1024
#define GPS_UART_EVENT_QUEUE_SIZE  20
#define GPS_LINE_SIZE              128
#define GPS_VALID_NMEA_TIMEOUT_MS  5000
#define GPS_UART_SILENCE_TIMEOUT_MS 5000
#define GPS_FIX_STALE_TIMEOUT_MS   5000
#define GPS_STATUS_LOG_INTERVAL_MS 30000
#define GPS_MIN_SATELLITES         4
#define GPS_MAX_SATELLITES         99
#define GPS_MAX_HDOP               5.0f
#define GPS_PAIR_MAX_AGE_MS        1500
#define GPS_PAIR_MAX_EPOCH_US      250000LL
#define GPS_MAX_POSITION_DELTA_M   100.0
#define GPS_RECOVERY_TIMEOUT_MS    10000
#define GPS_RECOVERY_RETRY_MS      10000
#define GPS_RECOVERY_BACKOFF_MS    60000
#define GPS_MAX_RECOVERY_ATTEMPTS  3

static const char *TAG = "GPS";

static gps_data_t gps_data = {0};
static SemaphoreHandle_t gps_mutex = NULL;
static bool gps_initialized = false;
static bool have_received_uart_data = false;
static bool have_acquired_fix = false;
static gps_status_t last_reported_status = GPS_STATUS_NO_UART_BYTES;
static int64_t last_status_log_us = 0;
static int64_t last_uart_error_log_us = 0;

static int64_t gps_start_time_us = 0;
static int64_t last_rx_time_us = 0;
static int64_t last_nmea_time_us = 0;
static int64_t last_valid_measurement_us = 0;
static int64_t last_gga_diagnostics_us = 0;
static bool have_valid_measurement = false;
static int64_t last_published_epoch_us = 0;
static bool have_published_epoch = false;

typedef struct
{
    double latitude;
    double longitude;
    int year;
    int month;
    int day;
    int hour;
    int minute;
    int second;
    int microseconds;
    int64_t receive_time_us;
    bool valid;
} rmc_sample_t;

typedef struct
{
    double latitude;
    double longitude;
    int hour;
    int minute;
    int second;
    int microseconds;
    int fix_quality;
    int satellites;
    float hdop;
    int64_t receive_time_us;
    bool valid;
} gga_sample_t;

static rmc_sample_t pending_rmc;
static gga_sample_t pending_gga;
static bool have_pending_rmc = false;
static bool have_pending_gga = false;
static bool uart_driver_installed = false;
static QueueHandle_t gps_uart_event_queue = NULL;
static uint32_t recovery_attempts_since_rx = 0;

static const char *status_name(gps_status_t status)
{
    switch (status)
    {
        case GPS_STATUS_NO_UART_BYTES: return "no UART bytes received yet";
        case GPS_STATUS_NMEA_INVALID: return "UART bytes arriving, no valid NMEA";
        case GPS_STATUS_WAITING_FOR_FIX: return "valid NMEA; awaiting GNSS fix, inspect antenna/sky if prolonged";
        case GPS_STATUS_FIX_VALID: return "GPS fix valid";
        case GPS_STATUS_FIX_STALE: return "GPS fix stale or explicitly lost";
        case GPS_STATUS_COMMUNICATION_LOST: return "GPS communication lost";
        case GPS_STATUS_COMMUNICATION_RESTORED: return "GPS communication restored";
        default: return "Unknown GPS status";
    }
}

static void log_uart_error_rate_limited(const char *message)
{
    const int64_t now = esp_timer_get_time();
    if (last_uart_error_log_us == 0 ||
        now - last_uart_error_log_us >= GPS_STATUS_LOG_INTERVAL_MS * 1000LL)
    {
        ESP_LOGW(TAG, "%s", message);
        last_uart_error_log_us = now;
    }
}

static bool valid_time(const struct minmea_time *time)
{
    return time->hours >= 0 && time->hours <= 23 &&
           time->minutes >= 0 && time->minutes <= 59 &&
           time->seconds >= 0 && time->seconds <= 59;
}

static int64_t civil_day_number(int year, int month, int day)
{
    /* Days since 2000-01-01; supported NMEA pivot years are 1980..2079. */
    const int adjusted_year = year - (month <= 2 ? 1 : 0);
    const int era = adjusted_year >= 0 ? adjusted_year / 400
                                       : (adjusted_year - 399) / 400;
    const unsigned year_of_era = (unsigned)(adjusted_year - era * 400);
    const unsigned month_prime = (unsigned)(month + (month > 2 ? -3 : 9));
    const unsigned day_of_year = (153 * month_prime + 2) / 5 + (unsigned)day - 1;
    const unsigned day_of_era = year_of_era * 365 + year_of_era / 4 -
                                year_of_era / 100 + day_of_year;
    return (int64_t)era * 146097 + day_of_era - 730425;
}

static int64_t measurement_epoch_us(int year, int month, int day,
                                    int hour, int minute, int second,
                                    int microseconds)
{
    return civil_day_number(year, month, day) * 86400000000LL +
           (int64_t)hour * 3600000000LL +
           (int64_t)minute * 60000000LL +
           (int64_t)second * 1000000LL + microseconds;
}

static double coordinate_distance_m(double lat1, double lon1,
                                    double lat2, double lon2)
{
    const double radians = 0.01745329251994329577;
    const double lat1_rad = lat1 * radians;
    const double lat2_rad = lat2 * radians;
    const double dlat = (lat2 - lat1) * radians;
    const double dlon = (lon2 - lon1) * radians;
    double a = sin(dlat / 2.0) * sin(dlat / 2.0) +
        cos(lat1_rad) * cos(lat2_rad) * sin(dlon / 2.0) * sin(dlon / 2.0);
    if (a > 1.0) a = 1.0;
    return 6371000.0 * 2.0 * atan2(sqrt(a), sqrt(1.0 - a));
}

static bool valid_calendar_date(int year, int month, int day)
{
    static const int month_lengths[] =
        {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};

    if (month < 1 || month > 12 || day < 1)
    {
        return false;
    }

    int days = month_lengths[month - 1];
    bool leap = ((year % 4) == 0 && (year % 100) != 0) || ((year % 400) == 0);
    if (month == 2 && leap)
    {
        days++;
    }

    return day <= days;
}

static int full_year_from_nmea(int two_digit_year)
{
    /* Standard NMEA 2-digit year pivot: 80-99 => 1980-1999. */
    return two_digit_year >= 80 ? 1900 + two_digit_year : 2000 + two_digit_year;
}

static bool valid_coordinate(double latitude, double longitude)
{
    return isfinite(latitude) && isfinite(longitude) &&
           latitude >= -90.0 && latitude <= 90.0 &&
           longitude >= -180.0 && longitude <= 180.0;
}

static void update_receiver_diagnostics(int fix_quality, int satellites)
{
    last_gga_diagnostics_us = esp_timer_get_time();
    if (!xSemaphoreTake(gps_mutex, portMAX_DELAY))
    {
        return;
    }

    if (fix_quality >= 0 && fix_quality <= 8)
    {
        gps_data.receiver_fix_quality = fix_quality;
    }
    if (satellites >= 0 && satellites <= GPS_MAX_SATELLITES)
    {
        gps_data.receiver_satellites = satellites;
    }
    xSemaphoreGive(gps_mutex);
}

static void count_pair_rejection(void)
{
    if (xSemaphoreTake(gps_mutex, portMAX_DELAY))
    {
        gps_data.measurement_pair_rejection_count++;
        xSemaphoreGive(gps_mutex);
    }
}

static bool valid_nmea_coordinate(const struct minmea_float *value, int max_degrees)
{
    if (value->scale <= 0)
    {
        return false;
    }
    const int64_t magnitude = llabs((int64_t)value->value);
    const int64_t degree_unit = (int64_t)value->scale * 100;
    const int64_t degrees = magnitude / degree_unit;
    const int64_t minute_units = magnitude % degree_unit;
    /* NMEA coordinates are ddmm.mmmm. After removing the degree field, the
     * remainder is minutes scaled by value->scale and must be below 60. */
    return degrees <= max_degrees && minute_units < (int64_t)value->scale * 60 &&
           (degrees < max_degrees || minute_units == 0);
}

static esp_err_t configure_uart(void)
{
    /* A prior partial initialization may have left the driver installed.
     * Delete it before installing again so retries never create two UART2
     * owners or fail permanently with ESP_ERR_INVALID_STATE. */
    if (uart_driver_installed)
    {
        const esp_err_t delete_err = uart_driver_delete(GPS_UART_PORT);
        if (delete_err != ESP_OK)
        {
            return delete_err;
        }
        uart_driver_installed = false;
        gps_uart_event_queue = NULL;
    }

    uart_config_t uart_config = {
        .baud_rate = GPS_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };

    esp_err_t err = uart_driver_install(
        GPS_UART_PORT, GPS_RX_BUFFER_SIZE * 2, 0,
        GPS_UART_EVENT_QUEUE_SIZE, &gps_uart_event_queue, 0);
    if (err != ESP_OK)
    {
        return err;
    }
    uart_driver_installed = true;

    err = uart_param_config(GPS_UART_PORT, &uart_config);
    if (err == ESP_OK)
    {
        err = uart_set_pin(
            GPS_UART_PORT,
            GPS_ESP_TX_PIN,
            GPS_ESP_RX_PIN,
            UART_PIN_NO_CHANGE,
            UART_PIN_NO_CHANGE);
    }
    if (err != ESP_OK)
    {
        const esp_err_t cleanup_err = uart_driver_delete(GPS_UART_PORT);
        if (cleanup_err == ESP_OK)
        {
            uart_driver_installed = false;
            gps_uart_event_queue = NULL;
        }
        else
        {
            ESP_LOGE(TAG, "UART2 configuration failed (%s) and driver cleanup failed (%s)",
                     esp_err_to_name(err), esp_err_to_name(cleanup_err));
        }
        return err;
    }

    uart_flush_input(GPS_UART_PORT);
    return ESP_OK;
}

static void update_fix_state(void)
{
    const int64_t now = esp_timer_get_time();
    const bool communication_active = have_received_uart_data &&
        (now - last_rx_time_us < GPS_UART_SILENCE_TIMEOUT_MS * 1000LL);
    const bool nmea_active = last_nmea_time_us != 0 &&
        (now - last_nmea_time_us < GPS_VALID_NMEA_TIMEOUT_MS * 1000LL);
    const bool measurement_fresh = have_valid_measurement &&
        (now - last_valid_measurement_us < GPS_FIX_STALE_TIMEOUT_MS * 1000LL);
    const bool receiver_diagnostics_fresh = last_gga_diagnostics_us != 0 &&
        (now - last_gga_diagnostics_us < GPS_VALID_NMEA_TIMEOUT_MS * 1000LL);
    const bool fix_valid = communication_active && nmea_active && measurement_fresh;

    gps_status_t previous_status = last_reported_status;
    gps_status_t new_status;

    if (!communication_active)
    {
        new_status = have_received_uart_data
            ? GPS_STATUS_COMMUNICATION_LOST
            : GPS_STATUS_NO_UART_BYTES;
    }
    else if (!nmea_active)
    {
        new_status = GPS_STATUS_NMEA_INVALID;
    }
    else if (fix_valid)
    {
        new_status = GPS_STATUS_FIX_VALID;
    }
    else if (have_acquired_fix)
    {
        new_status = GPS_STATUS_FIX_STALE;
    }
    else
    {
        new_status = GPS_STATUS_WAITING_FOR_FIX;
    }

    if (new_status != previous_status)
    {
        const bool noteworthy_transition =
            new_status == GPS_STATUS_COMMUNICATION_LOST ||
            new_status == GPS_STATUS_FIX_STALE ||
            (previous_status == GPS_STATUS_COMMUNICATION_LOST && communication_active);
        if (noteworthy_transition &&
            (last_status_log_us == 0 ||
             now - last_status_log_us >= GPS_STATUS_LOG_INTERVAL_MS * 1000LL))
        {
            if (previous_status == GPS_STATUS_COMMUNICATION_LOST && communication_active)
            {
                ESP_LOGI(TAG, "%s", status_name(GPS_STATUS_COMMUNICATION_RESTORED));
            }
            else
            {
                ESP_LOGW(TAG, "%s", status_name(new_status));
            }
            last_status_log_us = now;
        }
    }

    if (fix_valid)
    {
        have_acquired_fix = true;
    }
    last_reported_status = new_status;

    if (xSemaphoreTake(gps_mutex, portMAX_DELAY))
    {
        gps_data.communication_active = communication_active;
        gps_data.nmea_active = nmea_active;
        gps_data.data_fresh = fix_valid;
        gps_data.fix_valid = fix_valid;
        gps_data.hdop_fresh = gps_data.hdop_valid && measurement_fresh;
        gps_data.receiver_diagnostics_fresh = receiver_diagnostics_fresh;
        gps_data.startup_elapsed_seconds =
            (uint32_t)((now - gps_start_time_us) / 1000000LL);
        gps_data.status = new_status;
        xSemaphoreGive(gps_mutex);
    }
}

static void invalidate_current_measurement(void)
{
    if (xSemaphoreTake(gps_mutex, portMAX_DELAY))
    {
        have_valid_measurement = false;
        last_valid_measurement_us = 0;
        gps_data.fix_valid = false;
        gps_data.data_fresh = false;
        gps_data.hdop_valid = false;
        gps_data.hdop_fresh = false;
        xSemaphoreGive(gps_mutex);
    }
    have_pending_rmc = false;
    have_pending_gga = false;
}

/* GGA has no date. Assign it to the RMC date or its adjacent day, choosing
 * the calendar day that gives the nearest UTC time-of-day. Pairing also
 * requires the two sentences to arrive within 1.5 s and their full epochs to
 * differ by at most 250 ms. This handles the 23:59:59/00:00:00 boundary without
 * pairing unrelated same-time sentences from a previous day. */
static bool try_publish_pair(void)
{
    if (!have_pending_rmc || !have_pending_gga)
    {
        return false;
    }

    const int64_t receive_delta = pending_rmc.receive_time_us - pending_gga.receive_time_us;
    if (llabs(receive_delta) > GPS_PAIR_MAX_AGE_MS * 1000LL)
    {
        count_pair_rejection();
        if (receive_delta < 0) have_pending_rmc = false;
        else have_pending_gga = false;
        return false;
    }

    int64_t rmc_epoch = measurement_epoch_us(
        pending_rmc.year, pending_rmc.month, pending_rmc.day,
        pending_rmc.hour, pending_rmc.minute, pending_rmc.second,
        pending_rmc.microseconds);
    int64_t gga_day = civil_day_number(
        pending_rmc.year, pending_rmc.month, pending_rmc.day);
    const int rmc_tod = pending_rmc.hour * 3600 + pending_rmc.minute * 60 + pending_rmc.second;
    const int gga_tod = pending_gga.hour * 3600 + pending_gga.minute * 60 + pending_gga.second;
    if (gga_tod - rmc_tod > 43200) gga_day--;
    else if (rmc_tod - gga_tod > 43200) gga_day++;
    const int64_t gga_epoch = gga_day * 86400000000LL +
        (int64_t)pending_gga.hour * 3600000000LL +
        (int64_t)pending_gga.minute * 60000000LL +
        (int64_t)pending_gga.second * 1000000LL + pending_gga.microseconds;

    if (llabs(rmc_epoch - gga_epoch) > GPS_PAIR_MAX_EPOCH_US)
    {
        /* Keep the newer candidate so it can pair with the matching sentence
         * on the next receiver epoch. Discarding both unnecessarily loses
         * that candidate after a single epoch mismatch. */
        count_pair_rejection();
        if (rmc_epoch < gga_epoch)
        {
            have_pending_rmc = false;
        }
        else
        {
            have_pending_gga = false;
        }
        return false;
    }

    have_pending_rmc = false;
    have_pending_gga = false;
    if (!pending_rmc.valid || !pending_gga.valid ||
        coordinate_distance_m(pending_rmc.latitude, pending_rmc.longitude,
                              pending_gga.latitude, pending_gga.longitude) >
            GPS_MAX_POSITION_DELTA_M)
    {
        /* Bad or contradictory candidates do not erase a still-fresh snapshot. */
        count_pair_rejection();
        return false;
    }

    if (have_published_epoch && rmc_epoch <= last_published_epoch_us)
    {
        /* A replayed or non-advancing receiver timestamp must not refresh data. */
        count_pair_rejection();
        return false;
    }

    /* RMC supplies dated UTC and location; GGA independently confirms
     * position and supplies fix quality, satellites, and HDOP. */
    const int64_t accepted_at_us = esp_timer_get_time();
    if (xSemaphoreTake(gps_mutex, portMAX_DELAY))
    {
        last_published_epoch_us = rmc_epoch;
        have_published_epoch = true;
        last_valid_measurement_us = accepted_at_us;
        have_valid_measurement = true;
        gps_data.latitude = pending_rmc.latitude;
        gps_data.longitude = pending_rmc.longitude;
        gps_data.year = pending_rmc.year;
        gps_data.month = pending_rmc.month;
        gps_data.day = pending_rmc.day;
        gps_data.utc_hour = pending_rmc.hour;
        gps_data.utc_minute = pending_rmc.minute;
        gps_data.utc_second = pending_rmc.second;
        gps_data.fix_quality = pending_gga.fix_quality;
        gps_data.satellites = pending_gga.satellites;
        gps_data.hdop = pending_gga.hdop;
        gps_data.hdop_valid = true;
        gps_data.hdop_fresh = true;
        xSemaphoreGive(gps_mutex);
    }

    update_fix_state();
    return true;
}

static void parse_sentence(const char *sentence)
{
    const enum minmea_sentence_id id = minmea_sentence_id(sentence, true);
    const int64_t now = esp_timer_get_time();

    if (id == MINMEA_SENTENCE_RMC)
    {
        struct minmea_sentence_rmc rmc;
        if (!minmea_parse_rmc(&rmc, sentence))
        {
            have_pending_rmc = false;
            if (xSemaphoreTake(gps_mutex, portMAX_DELAY))
            {
                gps_data.malformed_sentence_count++;
                xSemaphoreGive(gps_mutex);
            }
            return;
        }

        if (xSemaphoreTake(gps_mutex, portMAX_DELAY))
        {
            gps_data.parsed_rmc_count++;
            xSemaphoreGive(gps_mutex);
        }

        /* A checksum-valid RMC status V explicitly reports no valid fix. */
        if (!rmc.valid)
        {
            invalidate_current_measurement();
            update_fix_state();
            return;
        }

        const int year = full_year_from_nmea(rmc.date.year);
        const double latitude = minmea_tocoord(&rmc.latitude);
        const double longitude = minmea_tocoord(&rmc.longitude);
        pending_rmc = (rmc_sample_t){
            .latitude = latitude,
            .longitude = longitude,
            .year = year,
            .month = rmc.date.month,
            .day = rmc.date.day,
            .hour = rmc.time.hours,
            .minute = rmc.time.minutes,
            .second = rmc.time.seconds,
            .microseconds = rmc.time.microseconds,
            .receive_time_us = now,
            .valid = rmc.valid && rmc.date.year >= 0 && rmc.date.year <= 99 &&
                valid_time(&rmc.time) && rmc.time.microseconds >= 0 &&
                rmc.time.microseconds < 1000000 &&
                valid_calendar_date(year, rmc.date.month, rmc.date.day) &&
                valid_nmea_coordinate(&rmc.latitude, 90) &&
                valid_nmea_coordinate(&rmc.longitude, 180) &&
                valid_coordinate(latitude, longitude)
        };
        have_pending_rmc = true;
        if (pending_rmc.valid && xSemaphoreTake(gps_mutex, portMAX_DELAY))
        {
            gps_data.valid_rmc_count++;
            xSemaphoreGive(gps_mutex);
        }
    }
    else if (id == MINMEA_SENTENCE_GGA)
    {
        struct minmea_sentence_gga gga;
        if (!minmea_parse_gga(&gga, sentence))
        {
            have_pending_gga = false;
            if (xSemaphoreTake(gps_mutex, portMAX_DELAY))
            {
                gps_data.malformed_sentence_count++;
                xSemaphoreGive(gps_mutex);
            }
            return;
        }

        if (xSemaphoreTake(gps_mutex, portMAX_DELAY))
        {
            gps_data.parsed_gga_count++;
            xSemaphoreGive(gps_mutex);
        }

        const float hdop = minmea_tofloat(&gga.hdop);

        /* A checksum-valid GGA quality 0 explicitly reports no satellite fix. */
        if (gga.fix_quality == 0)
        {
            invalidate_current_measurement();
            update_receiver_diagnostics(gga.fix_quality, gga.satellites_tracked);
            update_fix_state();
            return;
        }

        update_receiver_diagnostics(gga.fix_quality, gga.satellites_tracked);

        const double latitude = minmea_tocoord(&gga.latitude);
        const double longitude = minmea_tocoord(&gga.longitude);
        const bool supported_fix_quality = gga.fix_quality == 1 ||
            gga.fix_quality == 2 || gga.fix_quality == 4 || gga.fix_quality == 5;
        pending_gga = (gga_sample_t){
            .latitude = latitude,
            .longitude = longitude,
            .hour = gga.time.hours,
            .minute = gga.time.minutes,
            .second = gga.time.seconds,
            .microseconds = gga.time.microseconds,
            .fix_quality = gga.fix_quality,
            .satellites = gga.satellites_tracked,
            .hdop = hdop,
            .receive_time_us = now,
            .valid = valid_time(&gga.time) && gga.time.microseconds >= 0 &&
                gga.time.microseconds < 1000000 &&
                valid_nmea_coordinate(&gga.latitude, 90) &&
                valid_nmea_coordinate(&gga.longitude, 180) &&
                valid_coordinate(latitude, longitude) && supported_fix_quality &&
                gga.satellites_tracked >= GPS_MIN_SATELLITES &&
                gga.satellites_tracked <= GPS_MAX_SATELLITES &&
                isfinite(hdop) && hdop >= 0.0f && hdop <= GPS_MAX_HDOP
        };
        have_pending_gga = true;
        if (pending_gga.valid && xSemaphoreTake(gps_mutex, portMAX_DELAY))
        {
            gps_data.valid_gga_count++;
            xSemaphoreGive(gps_mutex);
        }
    }

    (void)try_publish_pair();
    update_fix_state();
}

bool gps_init(void)
{
    if (gps_initialized)
    {
        return true;
    }

    if (gps_mutex == NULL)
    {
        gps_mutex = xSemaphoreCreateMutex();
        if (gps_mutex == NULL)
        {
            ESP_LOGE(TAG, "Failed to create GPS data mutex");
            return false;
        }
    }

    gps_start_time_us = esp_timer_get_time();
    gps_data.status = GPS_STATUS_NO_UART_BYTES;

    const esp_err_t err = configure_uart();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "UART2 initialization failed: %s", esp_err_to_name(err));
        return false;
    }

    gps_initialized = true;
    ESP_LOGI(TAG, "UART2 initialized: ESP TX GPIO26, ESP RX GPIO25, 9600 baud");
    ESP_LOGI(TAG, "Wiring: GPS TX -> GPIO25; GPS RX -> GPIO26");
    return true;
}

static void handle_uart_events(int *line_index)
{
    if (gps_uart_event_queue == NULL || line_index == NULL)
    {
        return;
    }

    uart_event_t event;
    while (xQueueReceive(gps_uart_event_queue, &event, 0) == pdTRUE)
    {
        switch (event.type)
        {
            case UART_FIFO_OVF:
            case UART_BUFFER_FULL:
                /* Data was lost: flush only this corrupted RX stream and resync. */
                (void)uart_flush_input(GPS_UART_PORT);
                (void)xQueueReset(gps_uart_event_queue);
                *line_index = 0;
                have_pending_rmc = false;
                have_pending_gga = false;
                if (xSemaphoreTake(gps_mutex, portMAX_DELAY))
                {
                    gps_data.uart_error_count++;
                    xSemaphoreGive(gps_mutex);
                }
                log_uart_error_rate_limited(
                    "UART2 RX overflow; input stream flushed and parser resynchronized");
                break;

            case UART_PARITY_ERR:
            case UART_FRAME_ERR:
            case UART_BREAK:
                /* Preserve UART operation; discard a possibly corrupted sentence. */
                *line_index = 0;
                have_pending_rmc = false;
                have_pending_gga = false;
                if (xSemaphoreTake(gps_mutex, portMAX_DELAY))
                {
                    gps_data.uart_error_count++;
                    xSemaphoreGive(gps_mutex);
                }
                log_uart_error_rate_limited(
                    "UART2 framing/parity/break error; parser state discarded without driver reset");
                break;

            default:
                /* UART_DATA and other informational events need no action here. */
                break;
        }
    }
}

static void recover_uart(void)
{
    esp_err_t err = ESP_OK;
    if (uart_driver_installed)
    {
        err = uart_driver_delete(GPS_UART_PORT);
        if (err == ESP_OK)
        {
            uart_driver_installed = false;
            gps_uart_event_queue = NULL;
        }
    }

    if (err == ESP_OK)
    {
        err = configure_uart();
    }

    if (xSemaphoreTake(gps_mutex, portMAX_DELAY))
    {
        gps_data.uart_recovery_count++;
        xSemaphoreGive(gps_mutex);
    }

    if (err == ESP_OK)
    {
        ESP_LOGW(TAG, "UART recovery attempt completed; waiting for receiver data");
    }
    else
    {
        ESP_LOGE(TAG, "UART recovery attempt failed: %s", esp_err_to_name(err));
    }
}

void gps_task(void *pvParameters)
{
    (void)pvParameters;
    if (!gps_initialized || gps_mutex == NULL)
    {
        ESP_LOGE(TAG, "GPS task stopped: GPS initialization is incomplete");
        vTaskDelete(NULL);
        return;
    }

    uint8_t rx_buffer[128];
    char line[GPS_LINE_SIZE];
    int line_index = 0;
    int64_t last_recovery_attempt_us = 0;

    ESP_LOGI(TAG, "GPS reader task started");

    while (1)
    {
        int len = uart_read_bytes(
            GPS_UART_PORT,
            rx_buffer,
            sizeof(rx_buffer),
            pdMS_TO_TICKS(1000));

        int64_t now = esp_timer_get_time();
        if (len < 0)
        {
            if (xSemaphoreTake(gps_mutex, portMAX_DELAY))
            {
                gps_data.uart_error_count++;
                xSemaphoreGive(gps_mutex);
            }
            log_uart_error_rate_limited(
                "uart_read_bytes reported a UART2 read error; monitoring for byte-level recovery");
        }
        if (len > 0)
        {
            const bool communication_was_lost = have_received_uart_data &&
                (now - last_rx_time_us >= GPS_UART_SILENCE_TIMEOUT_MS * 1000LL);
            have_received_uart_data = true;
            last_rx_time_us = now;

            if (communication_was_lost)
            {
                recovery_attempts_since_rx = 0;
            }
            else if (recovery_attempts_since_rx > 0)
            {
                recovery_attempts_since_rx = 0;
            }

            for (int i = 0; i < len; i++)
            {
                const char c = (char)rx_buffer[i];
                if (c == '\n')
                {
                    line[line_index] = '\0';
                    if (line_index > 0)
                    {
                        /* Strict mode rejects missing or incorrect checksums. */
                        if (minmea_check(line, true))
                        {
                            last_nmea_time_us = esp_timer_get_time();
                            if (xSemaphoreTake(gps_mutex, portMAX_DELAY))
                            {
                                gps_data.nmea_sentence_count++;
                                xSemaphoreGive(gps_mutex);
                            }
                            parse_sentence(line);
                        }
                        else if (xSemaphoreTake(gps_mutex, portMAX_DELAY))
                        {
                            gps_data.checksum_error_count++;
                            xSemaphoreGive(gps_mutex);
                        }
                    }
                    line_index = 0;
                }
                else if (c != '\r')
                {
                    if (c == '$')
                    {
                        /* Resynchronize at a new NMEA start after any dropped
                         * or corrupt byte; checksums still gate acceptance. */
                        if (line_index != 0 && xSemaphoreTake(gps_mutex, portMAX_DELAY))
                        {
                            gps_data.malformed_sentence_count++;
                            xSemaphoreGive(gps_mutex);
                        }
                        line_index = 0;
                        line[line_index++] = c;
                    }
                    else if (line_index < GPS_LINE_SIZE - 1)
                    {
                        line[line_index++] = c;
                    }
                    else
                    {
                        line_index = 0;
                        if (xSemaphoreTake(gps_mutex, portMAX_DELAY))
                        {
                            gps_data.malformed_sentence_count++;
                            xSemaphoreGive(gps_mutex);
                        }
                    }
                }
            }
        }

        handle_uart_events(&line_index);

        update_fix_state();
        now = esp_timer_get_time();

        const int64_t uart_silence_us = have_received_uart_data
            ? now - last_rx_time_us
            : now - gps_start_time_us;
        /*
         * Reinstall UART2 only after actual byte-level silence. A lack of
         * checksum-valid NMEA while bytes are arriving is a framing/parser or
         * signal-quality diagnostic, not evidence that the UART driver died.
         */
        const bool communication_stalled =
            uart_silence_us >= GPS_RECOVERY_TIMEOUT_MS * 1000LL;
        if (communication_stalled)
        {
            const int64_t retry_period =
                recovery_attempts_since_rx < GPS_MAX_RECOVERY_ATTEMPTS
                    ? GPS_RECOVERY_RETRY_MS * 1000LL
                    : GPS_RECOVERY_BACKOFF_MS * 1000LL;

            if (last_recovery_attempt_us == 0 ||
                now - last_recovery_attempt_us >= retry_period)
            {
                if (recovery_attempts_since_rx < GPS_MAX_RECOVERY_ATTEMPTS)
                {
                    recovery_attempts_since_rx++;
                }
                else
                {
                    recovery_attempts_since_rx = GPS_MAX_RECOVERY_ATTEMPTS;
                }

                last_recovery_attempt_us = now;
                recover_uart();
                /* Do not join a pre-reset partial line or pair old candidates. */
                line_index = 0;
                have_pending_rmc = false;
                have_pending_gga = false;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void gps_get_data(gps_data_t *data)
{
    if (data == NULL || gps_mutex == NULL)
    {
        return;
    }

    if (xSemaphoreTake(gps_mutex, portMAX_DELAY))
    {
        *data = gps_data;
        xSemaphoreGive(gps_mutex);
    }
}
