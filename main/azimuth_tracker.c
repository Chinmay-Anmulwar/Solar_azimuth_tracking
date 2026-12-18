#include "azimuth_tracker.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "solar_calc.h"

#define UTC_TO_IST_MINUTES 330
#define PULSE_DEGREE_SCALE 360.0

typedef struct {
    azimuth_tracker_config_t config;
    azimuth_tracker_mode_t mode;
    bool initialized;
    bool tracking_enabled;
    bool reference_valid;
    bool initial_alignment_pending;
    bool have_last_update;
    bool was_in_daytime_window;
    bool gps_pause_reported;
    bool target_valid;
    bool plan_active;
    bool segment_active;
    bool bench_ready;
    bool manual_jog_active;
    bool direction_test_jog_completed;
    double position_deg;
    double target_deg;
    int32_t plan_total_signed_pulses;
    int32_t plan_remaining_signed_pulses;
    int32_t segment_requested_signed_pulses;
    uint32_t segment_observed_pulses;
    int segment_direction_sign;
    uint64_t last_rmt_completed_pulses;
    int64_t last_update_us;
    azimuth_tracker_bench_config_t bench;
} az_tracker_state_t;

static az_tracker_state_t s_tracker;
static void account_completed_motor_pulses(void);
static bool gps_is_usable(const gps_data_t *gps);
static const char *enable_mode_text(const motor_control_status_t *motor);
static bool make_plan(double target_deg, int32_t *signed_pulses,
                      double *exact_signed_pulses, double *destination_deg,
                      bool initial_alignment);
static bool issue_next_segment(void);

static bool config_is_valid(const azimuth_tracker_config_t *c)
{
    return c != NULL && c->update_interval_seconds > 0U &&
        c->daytime_start_ist_minute < 1440U &&
        c->daytime_end_ist_minute > 0U &&
        c->daytime_end_ist_minute <= 1440U &&
        c->daytime_start_ist_minute < c->daytime_end_ist_minute &&
        isfinite(c->physical_min_azimuth_deg) &&
        isfinite(c->physical_max_azimuth_deg) &&
        isfinite(c->maximum_correction_deg) &&
        c->physical_min_azimuth_deg >= 0.0 &&
        c->physical_max_azimuth_deg <= 360.0 &&
        c->physical_min_azimuth_deg < c->physical_max_azimuth_deg &&
        c->maximum_correction_deg > 0.0 &&
        c->maximum_correction_deg <= 180.0 &&
        c->maximum_correction_deg <= c->physical_max_azimuth_deg - c->physical_min_azimuth_deg &&
        c->pulses_per_output_revolution == AZ_TRACKER_PULSES_PER_OUTPUT_REVOLUTION;
}

void azimuth_tracker_get_default_config(azimuth_tracker_config_t *config)
{
    if (config == NULL) return;
    *config = (azimuth_tracker_config_t) {
        .update_interval_seconds = 420U,
        .daytime_start_ist_minute = 360U,
        .daytime_end_ist_minute = 1080U,
        .physical_min_azimuth_deg = 0.0,
        .physical_max_azimuth_deg = 360.0,
        .maximum_correction_deg = 10.0,
        .pulses_per_output_revolution = AZ_TRACKER_PULSES_PER_OUTPUT_REVOLUTION,
    };
    motor_control_get_default_config(&config->motor_config);
    config->motor_config.max_pulse_frequency_hz = 80.0f;
    config->motor_config.acceleration_pulses_per_s2 = 80.0f;
    /* Selected installation: BC337 STEP/DIR, DM542 ENA terminals unconnected. */
    config->motor_config.enable_mode = MOTOR_ENABLE_MODE_ENA_UNCONNECTED;
    config->motor_config.driver_enable_gpio = GPIO_NUM_NC;
    config->motor_config.enable_mode_verified = true;
}

/* Version + STEP/DIR pins + firmware default polarity + observed polarity.
 * Only calibration persists. Never restore a reference, arm or tracking request. */
static uint32_t direction_record(int default_level, int observed_level)
{
    return 0x01000000U | ((uint32_t)MOTOR_STEP_GPIO << 16) |
        ((uint32_t)MOTOR_DIR_GPIO << 8) | ((uint32_t)default_level << 1) |
        (uint32_t)observed_level;
}

static esp_err_t save_direction(bool clear)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open("az_tracker", NVS_READWRITE, &handle);
    if (err != ESP_OK) return err;
    if (clear) {
        err = nvs_erase_key(handle, "direction");
        if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
    } else {
        err = nvs_set_u32(handle, "direction", direction_record(
            s_tracker.config.motor_config.direction_positive_level,
            s_tracker.bench.motor_config.direction_positive_level));
    }
    if (err == ESP_OK) err = nvs_commit(handle);
    nvs_close(handle);
    return err;
}

static bool restore_direction(motor_control_config_t *motor)
{
    /* Never erase a shared NVS partition on an initialization error. */
    esp_err_t err = nvs_flash_init();
    nvs_handle_t handle;
    uint32_t record = 0;
    if (err == ESP_OK) err = nvs_open("az_tracker", NVS_READONLY, &handle);
    if (err == ESP_OK) {
        err = nvs_get_u32(handle, "direction", &record);
        nvs_close(handle);
    }
    const int level = (int)(record & 1U);
    if (err != ESP_OK || record != direction_record(motor->direction_positive_level, level)) {
        printf("[AZ TRACKER] Direction calibration unavailable (%s). Reference arms for jog only.\n",
               err == ESP_OK ? "configuration mismatch" : esp_err_to_name(err));
        return false;
    }
    motor->direction_positive_level = level;
    return true;
}

bool azimuth_tracker_init(const azimuth_tracker_config_t *config)
{
    if (s_tracker.initialized || !config_is_valid(config)) return false;
    motor_control_config_t motor = config->motor_config;
    const bool calibrated = restore_direction(&motor);
    const esp_err_t err = motor_control_init(&motor);
    if (err != ESP_OK) {
        printf("[AZ TRACKER] Physical RMT initialization failed: %s.\n", esp_err_to_name(err));
        return false;
    }
    memset(&s_tracker, 0, sizeof(s_tracker));
    s_tracker.config = *config;
    s_tracker.mode = AZ_TRACKER_MODE_BENCH;
    s_tracker.initialized = true;
    s_tracker.bench_ready = true;
    s_tracker.reference_valid = false;
    s_tracker.initial_alignment_pending = true;
    s_tracker.position_deg = NAN;
    s_tracker.bench = (azimuth_tracker_bench_config_t) {
        .manual_reference_deg = NAN,
        .physical_min_azimuth_deg = config->physical_min_azimuth_deg,
        .physical_max_azimuth_deg = config->physical_max_azimuth_deg,
        .maximum_correction_deg = config->maximum_correction_deg,
        .motor_config = motor,
        .direction_mapping_verified = calibrated,
    };
    if (calibrated) printf("[AZ TRACKER] Direction restored: positive DIR=%d. Confirming a reference will start tracking.\n",
                           motor.direction_positive_level);
    printf("[AZ TRACKER] Mode: PHYSICAL (BENCH) | RMT initialized on STEP GPIO18 / DIR GPIO19.\n");
    printf("[AZ TRACKER] Motor: DISARMED | tracking: DISABLED | reference: REQUIRED.\n");
    printf("[AZ TRACKER] Interval: %lu s | window: %02u:%02u-%02u:%02u IST | no assumed starting angle.\n",
           (unsigned long)config->update_interval_seconds,
           (unsigned)(config->daytime_start_ist_minute / 60U),
           (unsigned)(config->daytime_start_ist_minute % 60U),
           (unsigned)(config->daytime_end_ist_minute / 60U),
           (unsigned)(config->daytime_end_ist_minute % 60U));
    return true;
}

static bool bench_config_is_valid(const azimuth_tracker_bench_config_t *a)
{
    return a != NULL &&
        isfinite(a->manual_reference_deg) &&
        isfinite(a->physical_min_azimuth_deg) &&
        isfinite(a->physical_max_azimuth_deg) &&
        isfinite(a->maximum_correction_deg) &&
        a->physical_min_azimuth_deg >= 0.0 &&
        a->physical_max_azimuth_deg <= 360.0 &&
        a->physical_min_azimuth_deg < a->physical_max_azimuth_deg &&
        a->manual_reference_deg >= a->physical_min_azimuth_deg &&
        a->manual_reference_deg <= a->physical_max_azimuth_deg &&
        a->maximum_correction_deg > 0.0 &&
        a->maximum_correction_deg <= 180.0 &&
        a->maximum_correction_deg <=
            a->physical_max_azimuth_deg - a->physical_min_azimuth_deg &&
        a->motor_config.enable_mode_verified &&
        (a->motor_config.enable_mode == MOTOR_ENABLE_MODE_ENA_UNCONNECTED ||
         a->motor_config.enable_mode == MOTOR_ENABLE_MODE_GPIO);
}

bool azimuth_tracker_enter_bench(const azimuth_tracker_bench_config_t *authorization)
{
    if (!s_tracker.initialized || s_tracker.tracking_enabled ||
        s_tracker.plan_active || s_tracker.segment_active ||
        !bench_config_is_valid(authorization)) {
        printf("[AZ TRACKER] Configuration denied: stop motion first; check reference, travel range and motion limits.\n");
        return false;
    }

    const esp_err_t err = motor_control_reconfigure(&authorization->motor_config);
    if (err != ESP_OK) {
        printf("[AZ TRACKER] Configuration denied: motor must be idle/disarmed with compatible wiring (%s).\n", esp_err_to_name(err));
        return false;
    }

    motor_control_status_t motor_status;
    if (motor_control_get_status(&motor_status) != ESP_OK ||
        motor_status.state != MOTOR_STATE_DISARMED ||
        !motor_status.enable_mode_verified) {
        printf("[AZ TRACKER] BENCH entry denied: motor is not safely initialized DISARMED with a verified enable mode.\n");
        return false;
    }

    s_tracker.bench = *authorization;
    s_tracker.bench.direction_mapping_verified = false;
    s_tracker.mode = AZ_TRACKER_MODE_BENCH;
    s_tracker.position_deg = authorization->manual_reference_deg;
    s_tracker.reference_valid = true;
    s_tracker.initial_alignment_pending = true;
    s_tracker.bench_ready = true;
    s_tracker.last_rmt_completed_pulses = motor_status.commanded_pulses;
    s_tracker.have_last_update = false;
    s_tracker.target_valid = false;
    s_tracker.plan_active = false;
    s_tracker.manual_jog_active = false;
    s_tracker.direction_test_jog_completed = false;
    printf("[AZ TRACKER] BENCH prepared DISARMED. Manual reference %.4f deg accepted for this boot only.\n",
           s_tracker.position_deg);
    printf("[AZ TRACKER] Actual physical position remains unverified; open-loop estimate only. Arm and tracking require separate explicit calls.\n");
    return true;
}

/* Tracker state belongs to the app task. Motor state is a mutex-protected copy;
 * all printing happens after motor_control_get_status() has released its lock.
 * This reports readiness only: motor_control_arm() still owns the final check. */
static void print_arm_readiness(const motor_control_status_t *motor, esp_err_t status_err)
{
    const struct {
        bool ready;
        const char *condition;
        const char *action;
    } tracker_checks[] = {
        {s_tracker.initialized, "initialized == true", "inspect the startup initialization error"},
        {s_tracker.mode == AZ_TRACKER_MODE_BENCH, "mode == PHYSICAL (BENCH)", "physical tracker initialization must succeed"},
        {s_tracker.bench_ready, "bench_ready == true", "physical motor configuration must succeed"},
        {s_tracker.reference_valid, "reference_valid == true", "enter tracker-reference <actual_output_deg> CONFIRM_PHYSICAL_REFERENCE"},
        {!s_tracker.tracking_enabled, "tracking_enabled == false", "use tracker-stop before arming"},
    };
    printf("[AZ ARM] Tracker gates (each FAIL independently prevents arming):\n");
    for (size_t i = 0; i < sizeof(tracker_checks) / sizeof(tracker_checks[0]); ++i) {
        printf("[AZ ARM] %s: %s%s%s\n", tracker_checks[i].ready ? "PASS" : "FAIL",
               tracker_checks[i].condition, tracker_checks[i].ready ? "" : " -> ",
               tracker_checks[i].ready ? "" : tracker_checks[i].action);
    }
    if (status_err != ESP_OK) {
        printf("[AZ ARM] FAIL: motor status unavailable (%s); RMT, worker, ENA and fault state UNKNOWN.\n",
               esp_err_to_name(status_err));
    } else {
        printf("[AZ ARM] %s: RMT channel + encoder initialized\n", motor->rmt_initialized ? "PASS" : "FAIL");
        printf("[AZ ARM] %s: RMT channel enabled\n", motor->rmt_enabled ? "PASS" : "FAIL");
        printf("[AZ ARM] %s: motor worker created\n", motor->worker_initialized ? "PASS" : "FAIL");
        printf("[AZ ARM] %s: motor command queue created\n", motor->command_queue_initialized ? "PASS" : "FAIL");
        printf("[AZ ARM] %s: motor state must be DISARMED (actual=%s)\n",
               motor->state == MOTOR_STATE_DISARMED ? "PASS" : "FAIL",
               motor->state == MOTOR_STATE_DISARMED ? "DISARMED" :
               motor->state == MOTOR_STATE_ARMED ? "ARMED" :
               motor->state == MOTOR_STATE_MOVING ? "MOVING" :
               motor->state == MOTOR_STATE_FAULT ? "FAULT" : "UNINITIALIZED");
        printf("[AZ ARM] %s: worker_busy == false\n", motor->worker_busy ? "FAIL" : "PASS");
        printf("[AZ ARM] %s: enable mode configured/accepted | ENA: %s | ENA GPIO: %s\n",
               motor->enable_mode_verified ? "PASS" : "FAIL", enable_mode_text(motor),
               motor->driver_enable_configured ? "configured" : "none (expected for ENA_UNCONNECTED)");
        printf("[AZ ARM] %s: no latched motor fault | last_error=%s\n",
               motor->state == MOTOR_STATE_FAULT ? "FAIL" : "PASS", esp_err_to_name(motor->last_error));
    }
    printf("[AZ ARM] Direction mapping: %s | completed direction-test jog: %s.\n",
           s_tracker.bench.direction_mapping_verified ? "VERIFIED" : "NOT VERIFIED",
           s_tracker.direction_test_jog_completed ? "yes" : "no");
    printf("[AZ ARM] Direction verification gates automatic tracking, not arming for the bounded test jog.\n");
    printf("[AZ ARM] GPS freshness, daytime window and target travel limits are checked for solar motion, not arming.\n");
}

bool azimuth_tracker_arm_bench(void)
{
    motor_control_status_t motor = {0};
    esp_err_t status_err = motor_control_get_status(&motor);
    print_arm_readiness(&motor, status_err);
    if (!s_tracker.initialized || s_tracker.mode != AZ_TRACKER_MODE_BENCH ||
        !s_tracker.bench_ready || !s_tracker.reference_valid ||
        s_tracker.tracking_enabled) {
        printf("[AZ TRACKER] Arm denied: see failed tracker gate(s) above. No arm request sent to motor.\n");
        return false;
    }
    const esp_err_t err = motor_control_arm();
    if (err != ESP_OK) {
        printf("[AZ TRACKER] Arm denied by motor controller: %s.\n", esp_err_to_name(err));
        /* The worker can change state since the first snapshot; report it again. */
        status_err = motor_control_get_status(&motor);
        print_arm_readiness(&motor, status_err);
        return false;
    }
    printf("[AZ TRACKER] Motor ARMED.\n");
    return true;
}

bool azimuth_tracker_confirm_direction_mapping(bool operator_confirmed)
{
    if (!operator_confirmed || s_tracker.mode != AZ_TRACKER_MODE_BENCH ||
        !s_tracker.bench_ready || s_tracker.tracking_enabled ||
        s_tracker.plan_active || s_tracker.segment_active ||
        !s_tracker.direction_test_jog_completed) {
        printf("[AZ TRACKER] Direction confirmation denied: first complete and observe the bounded unloaded jog.\n");
        return false;
    }
    motor_control_status_t status;
    if (motor_control_get_status(&status) != ESP_OK ||
        (status.state != MOTOR_STATE_ARMED && status.state != MOTOR_STATE_DISARMED) ||
        status.worker_busy) {
        printf("[AZ TRACKER] Direction confirmation denied: motor must be idle and not faulted.\n");
        return false;
    }
    const esp_err_t err = save_direction(false);
    if (err != ESP_OK) {
        printf("[AZ TRACKER] Direction save failed: %s. Check NVS before retrying.\n", esp_err_to_name(err));
        return false;
    }
    s_tracker.bench.direction_mapping_verified = true;
    printf("[AZ TRACKER] Direction saved in NVS. Use tracker-track-start for this session. Future references start tracking.\n");
    return true;
}

bool azimuth_tracker_clear_direction(void)
{
    motor_control_status_t status;
    if (!s_tracker.initialized || s_tracker.tracking_enabled || s_tracker.plan_active ||
        s_tracker.segment_active || motor_control_get_status(&status) != ESP_OK ||
        status.state != MOTOR_STATE_DISARMED || status.worker_busy) {
        printf("[AZ TRACKER] Stop and wait for idle DISARMED before clearing direction.\n");
        return false;
    }
    s_tracker.bench.direction_mapping_verified = false;
    s_tracker.direction_test_jog_completed = false;
    s_tracker.reference_valid = false;
    const esp_err_t err = save_direction(true);
    if (err != ESP_OK) {
        printf("[AZ TRACKER] NVS clear failed: %s. Prior direction may return after reboot.\n", esp_err_to_name(err));
        return false;
    }
    printf("[AZ TRACKER] Direction cleared. Re-reference and verify with an unloaded jog.\n");
    return true;
}

bool azimuth_tracker_confirm_manual_reference(double angle_deg, bool operator_confirmed)
{
    if (!operator_confirmed || !isfinite(angle_deg) ||
        !s_tracker.initialized || s_tracker.plan_active || s_tracker.segment_active ||
        s_tracker.mode != AZ_TRACKER_MODE_BENCH || !s_tracker.bench_ready ||
        s_tracker.tracking_enabled) {
        printf("[AZ TRACKER] Reference confirmation denied: require operator confirmation, initialized idle tracker, no pending motion, and tracking disabled.\n");
        return false;
    }
    motor_control_status_t status;
    if (motor_control_get_status(&status) != ESP_OK ||
        status.state != MOTOR_STATE_DISARMED || status.worker_busy) {
        printf("[AZ TRACKER] Reference confirmation denied: motor must be idle and DISARMED.\n");
        return false;
    }
    if (angle_deg < s_tracker.bench.physical_min_azimuth_deg ||
        angle_deg > s_tracker.bench.physical_max_azimuth_deg) {
        printf("[AZ TRACKER] Reference confirmation denied: angle is outside configured travel limits.\n");
        return false;
    }
    s_tracker.position_deg = angle_deg;
    s_tracker.bench.manual_reference_deg = angle_deg;
    s_tracker.reference_valid = true;
    s_tracker.initial_alignment_pending = true;
    s_tracker.target_valid = false;
    s_tracker.have_last_update = false;
    printf("[AZ TRACKER] Manual reference %.4f deg confirmed for this boot; actual angle remains open-loop.\n",
           angle_deg);
    /* Only the scheduler may submit solar moves, after its GPS and limit checks. */
    printf("[AZ TRACKER] Reference accepted; requesting automatic arm through existing readiness checks.\n");
    if (!azimuth_tracker_arm_bench()) {
        printf("[AZ TRACKER] Reference saved, but automatic arm FAILED. No movement requested; inspect tracker-status.\n");
        return false;
    }
    if (!s_tracker.bench.direction_mapping_verified) {
        printf("[AZ TRACKER] Jog only. Observe tracker-jog 1 CONFIRM_UNLOADED_JOG before direction confirmation.\n");
        return true;
    }
    if (!azimuth_tracker_set_enabled(true)) {
        (void)azimuth_tracker_set_enabled(false);
        return false;
    }
    return true;
}

bool azimuth_tracker_clear_motor_fault(void)
{
    if (s_tracker.mode != AZ_TRACKER_MODE_BENCH || s_tracker.tracking_enabled) return false;
    const esp_err_t err = motor_control_clear_fault();
    if (err != ESP_OK) {
        printf("[AZ TRACKER] Motor fault clear refused: %s.\n", esp_err_to_name(err));
        return false;
    }
    s_tracker.reference_valid = false;
    s_tracker.target_valid = false;
    s_tracker.plan_active = false;
    printf("[AZ TRACKER] Motor fault cleared DISARMED; manually confirm position again before arming.\n");
    return true;
}

bool azimuth_tracker_manual_jog(double delta_deg, bool operator_confirmed_unloaded)
{
    if (!operator_confirmed_unloaded || !isfinite(delta_deg) || delta_deg == 0.0 ||
        fabs(delta_deg) > (double)MOTOR_BENCH_MAX_RELATIVE_DEG ||
        !s_tracker.initialized || s_tracker.mode != AZ_TRACKER_MODE_BENCH ||
        !s_tracker.bench_ready || !s_tracker.reference_valid ||
        s_tracker.tracking_enabled || s_tracker.plan_active || s_tracker.segment_active) {
        printf("[AZ TRACKER] Jog denied: require BENCH, valid manual reference, unloaded confirmation, idle/disarmed scheduler state, and |delta| <= %.3f deg.\n",
               (double)MOTOR_BENCH_MAX_RELATIVE_DEG);
        return false;
    }

    motor_control_status_t motor;
    if (motor_control_get_status(&motor) != ESP_OK || motor.state != MOTOR_STATE_ARMED ||
        !motor.enable_mode_verified || motor.worker_busy) {
        printf("[AZ TRACKER] Jog denied: explicitly armed motor with a verified enable mode and idle RMT worker is required.\n");
        return false;
    }

    const double target = s_tracker.position_deg + delta_deg;
    int32_t pulses = 0;
    double exact_pulses = 0.0;
    double destination = s_tracker.position_deg;
    if (!make_plan(target, &pulses, &exact_pulses, &destination, false) || pulses == 0) {
        printf("[AZ TRACKER] Jog denied: target exceeds travel/correction limits or is below pulse resolution.\n");
        return false;
    }
    s_tracker.target_deg = target;
    s_tracker.target_valid = false; /* Manual jog is not an SPA target. */
    s_tracker.plan_total_signed_pulses = pulses;
    s_tracker.plan_remaining_signed_pulses = pulses;
    s_tracker.plan_active = true;
    s_tracker.manual_jog_active = true;
    s_tracker.have_last_update = false;
    printf("[AZ TRACKER] Authorized manual jog request: delta %+.4f deg, estimated pulses %ld; no absolute-position claim.\n",
           delta_deg, (long)pulses);
    if (!issue_next_segment()) {
        s_tracker.plan_active = false;
        s_tracker.manual_jog_active = false;
        s_tracker.reference_valid = false;
        printf("[AZ TRACKER] Jog segment rejected; reference invalidated conservatively.\n");
        return false;
    }
    return true;
}

void azimuth_tracker_print_status(const gps_data_t *gps)
{
    motor_control_status_t motor = {.state = MOTOR_STATE_UNINITIALIZED};
    const esp_err_t motor_err = motor_control_get_status(&motor);
    const bool gps_ok = gps_is_usable(gps);
    printf("\n========== OPERATOR STATUS ==========\n");
    printf("Mode / tracking        : %s / %s\n",
           s_tracker.mode == AZ_TRACKER_MODE_BENCH ? "PHYSICAL (BENCH)" : "UNINITIALIZED",
           s_tracker.tracking_enabled ? "ENABLED" : "DISABLED");
    printf("GPS communication/fix : %s / %s\n",
           gps != NULL && gps->communication_active ? "ACTIVE" : "UNAVAILABLE",
           gps_ok ? "VALID+FRESH" : "INVALID/STALE");
    if (gps_ok) {
        printf("GPS position / UTC    : %.6f, %.6f | %02d/%02d/%04d %02d:%02d:%02d\n",
               gps->latitude, gps->longitude, gps->day, gps->month, gps->year,
               gps->utc_hour, gps->utc_minute, gps->utc_second);
    } else {
        printf("GPS position / UTC    : suppressed (no current validated snapshot)\n");
    }
    if (s_tracker.reference_valid) {
        printf("Tracker reference     : manual/open-loop | estimate %.4f deg\n", s_tracker.position_deg);
    } else {
        printf("Tracker reference     : UNKNOWN; enter the physical gearbox-output angle\n");
    }
    printf("BENCH movement phase  : %s\n",
           !s_tracker.initialized ? "uninitialized" :
           (s_tracker.initial_alignment_pending ? "initial reference-to-Sun alignment" :
                                                  "periodic correction"));
    printf("Target / pending plan : %s / %s\n",
           s_tracker.target_valid ? "valid" : "not calculated",
           s_tracker.plan_active ? "active" : "none");
    printf("Motor state / ENA     : %s / %s\n",
           motor_err == ESP_OK ? (motor.state == MOTOR_STATE_UNINITIALIZED ? "UNINITIALIZED" :
               motor.state == MOTOR_STATE_DISARMED ? "DISARMED" :
               motor.state == MOTOR_STATE_ARMED ? "ARMED" :
            motor.state == MOTOR_STATE_MOVING ? "MOVING" : "FAULT") : "status unavailable",
            enable_mode_text(&motor));
    printf("Motor busy / pulses   : %s / %llu RMT-completed\n",
           motor.worker_busy ? "yes" : "no", (unsigned long long)motor.commanded_pulses);
    printf("RMT Pulses Completed  : %llu\n", (unsigned long long)motor.commanded_pulses);
    printf("Direction + GPIO level: %d | observed mapping: %s\n",
           s_tracker.bench.motor_config.direction_positive_level,
           s_tracker.bench.direction_mapping_verified ? "confirmed" : "requires jog confirmation");
    printf("Travel / correction   : %.3f..%.3f deg / %.3f deg max per scheduled correction\n",
           s_tracker.bench.physical_min_azimuth_deg, s_tracker.bench.physical_max_azimuth_deg,
           s_tracker.bench.maximum_correction_deg);
    printf("Reference persistence : this boot only; restart requires manual reference again\n");
    printf("Stop function         : software cancellation/disarm\n");
    print_arm_readiness(&motor, motor_err);
    printf("=====================================\n");
}

void azimuth_tracker_print_preview(const gps_data_t *gps)
{
    if (!gps_is_usable(gps)) {
        printf("[AZ PREVIEW] Unavailable: GPS fix/time snapshot is invalid or stale. No movement planned.\n");
        return;
    }
    solar_data_t solar = {0};
    solar.latitude = gps->latitude;
    solar.longitude = gps->longitude;
    solar.year = gps->year; solar.month = gps->month; solar.day = gps->day;
    solar.utc_hour = gps->utc_hour; solar.utc_minute = gps->utc_minute; solar.utc_second = gps->utc_second;
    if (!solar_calculate(&solar) || !isfinite(solar.azimuth_angle) ||
        !isfinite(solar.elevation_angle) || solar.azimuth_angle < 0.0 ||
        solar.azimuth_angle >= 360.0) {
        printf("[AZ PREVIEW] SPA rejected the current GPS snapshot. No movement planned.\n");
        return;
    }
    printf("\n[AZ PREVIEW] GPS UTC %02d/%02d/%04d %02d:%02d:%02d | %.6f, %.6f\n",
           gps->day, gps->month, gps->year, gps->utc_hour, gps->utc_minute,
           gps->utc_second, gps->latitude, gps->longitude);
    printf("[AZ PREVIEW] SPA azimuth %.4f deg, elevation %.4f deg\n",
           solar.azimuth_angle, solar.elevation_angle);
    if (!s_tracker.reference_valid) {
        printf("[AZ PREVIEW] Physical reference is missing; enter it before calculating a movement.\n");
        return;
    }
    const double error = solar.azimuth_angle - s_tracker.position_deg;
    const double raw_pulses = error * (double)s_tracker.config.pulses_per_output_revolution / 360.0;
    if (!isfinite(raw_pulses) || fabs(raw_pulses) > (double)INT32_MAX) {
        printf("[AZ PREVIEW] Invalid/overflowing pulse estimate; no movement planned.\n");
        return;
    }
    printf("[AZ PREVIEW] Position estimate %.4f deg (%s); direct error %+.4f deg; pulse estimate %ld\n",
           s_tracker.position_deg, "open-loop",
           error, (long)llround(raw_pulses));
    printf("[AZ PREVIEW] BENCH %s | tracking %s | motor commands are not issued by preview\n",
           s_tracker.mode == AZ_TRACKER_MODE_BENCH ? "selected" : "not selected",
           s_tracker.tracking_enabled ? "enabled" : "disabled");
}

void azimuth_tracker_latch_emergency_stop(void)
{
    if (s_tracker.mode == AZ_TRACKER_MODE_BENCH && s_tracker.bench_ready) {
        (void)motor_control_latch_fault(ESP_ERR_INVALID_STATE);
        account_completed_motor_pulses();
    }
    s_tracker.tracking_enabled = false;
    s_tracker.target_valid = false;
    s_tracker.plan_active = false;
    s_tracker.reference_valid = false;
    printf("[AZ TRACKER] EMERGENCY STOP latched; tracking disabled and position reference invalidated.\n");
}

azimuth_tracker_mode_t azimuth_tracker_get_mode(void)
{
    return s_tracker.mode;
}

bool azimuth_tracker_set_enabled(bool enabled)
{
    if (!s_tracker.initialized) return false;
    if (enabled && s_tracker.mode == AZ_TRACKER_MODE_BENCH) {
        motor_control_status_t status;
        if (!s_tracker.bench_ready || !s_tracker.reference_valid ||
            !s_tracker.bench.direction_mapping_verified ||
            motor_control_get_status(&status) != ESP_OK ||
            status.state != MOTOR_STATE_ARMED || !status.enable_mode_verified) {
            printf("[AZ TRACKER] Tracking enable denied: BENCH requires explicit arm, reference, and verified direction mapping.\n");
            return false;
        }
    }
    if (!enabled && s_tracker.mode == AZ_TRACKER_MODE_BENCH && s_tracker.bench_ready) {
        const esp_err_t err = motor_control_stop();
        if (err != ESP_OK) {
            printf("[AZ TRACKER] Stop reported %s; motor status must be inspected.\n", esp_err_to_name(err));
        }
        account_completed_motor_pulses();
    }
    s_tracker.tracking_enabled = enabled;
    s_tracker.have_last_update = false;
    s_tracker.was_in_daytime_window = false;
    s_tracker.target_valid = false;
    if (!s_tracker.segment_active) s_tracker.plan_active = false;
    printf("[AZ TRACKER] PHYSICAL tracking %s.\n",
           enabled ? "ENABLED" : "DISABLED");
    return true;
}

bool azimuth_tracker_is_enabled(void)
{
    return s_tracker.initialized && s_tracker.tracking_enabled;
}

static uint16_t ist_minute_of_day(const gps_data_t *gps)
{
    int minute = gps->utc_hour * 60 + gps->utc_minute + UTC_TO_IST_MINUTES;
    minute %= 1440;
    if (minute < 0) minute += 1440;
    return (uint16_t)minute;
}

static bool gps_is_usable(const gps_data_t *gps)
{
    return gps != NULL && gps->fix_valid && gps->data_fresh &&
        gps->communication_active && gps->nmea_active &&
        gps->utc_hour >= 0 && gps->utc_hour <= 23 &&
        gps->utc_minute >= 0 && gps->utc_minute <= 59 &&
        gps->utc_second >= 0 && gps->utc_second <= 60;
}

static const char *enable_mode_text(const motor_control_status_t *motor)
{
    if (motor == NULL) return "NOT VERIFIED";
    switch (motor->enable_mode) {
    case MOTOR_ENABLE_MODE_ENA_UNCONNECTED:
        return "NOT CONNECTED / DRIVER DEFAULT ENABLED";
    case MOTOR_ENABLE_MODE_GPIO:
        return motor->enable_mode_verified ? "GPIO CONTROLLED / VERIFIED" : "GPIO MODE NOT VERIFIED";
    default:
        return "NOT CONFIGURED";
    }
}

static void account_completed_motor_pulses(void)
{
    motor_control_status_t status;
    if (motor_control_get_status(&status) != ESP_OK) return;
    if (status.commanded_pulses < s_tracker.last_rmt_completed_pulses) {
        s_tracker.target_valid = false;
        s_tracker.plan_active = false;
        s_tracker.tracking_enabled = false;
        s_tracker.reference_valid = false;
        s_tracker.manual_jog_active = false;
        printf("[AZ TRACKER] Motor pulse counter regressed; tracking faulted and disabled.\n");
        return;
    }

    const uint64_t delta = status.commanded_pulses - s_tracker.last_rmt_completed_pulses;
    s_tracker.last_rmt_completed_pulses = status.commanded_pulses;
    const uint32_t segment_expected = s_tracker.segment_active
        ? (uint32_t)abs(s_tracker.segment_requested_signed_pulses) : 0U;
    const uint32_t segment_left = segment_expected >= s_tracker.segment_observed_pulses
        ? segment_expected - s_tracker.segment_observed_pulses : 0U;
    if (delta > 0U && s_tracker.segment_active && delta <= segment_left && delta <= INT32_MAX) {
        const double signed_delta = (double)s_tracker.segment_direction_sign * (double)delta;
        s_tracker.position_deg += signed_delta * PULSE_DEGREE_SCALE /
            (double)s_tracker.config.pulses_per_output_revolution;
        s_tracker.segment_observed_pulses += (uint32_t)delta;
        s_tracker.plan_remaining_signed_pulses -= (int32_t)signed_delta;
        if (s_tracker.position_deg < s_tracker.bench.physical_min_azimuth_deg ||
            s_tracker.position_deg > s_tracker.bench.physical_max_azimuth_deg) {
            (void)motor_control_latch_fault(ESP_ERR_INVALID_STATE);
            s_tracker.tracking_enabled = false;
            s_tracker.target_valid = false;
            s_tracker.plan_active = false;
            s_tracker.reference_valid = false;
            printf("[AZ TRACKER] Estimated position crossed configured travel limits; motor fault latched.\n");
            return;
        }
    } else if (delta > 0U) {
        (void)motor_control_latch_fault(ESP_ERR_INVALID_STATE);
        s_tracker.tracking_enabled = false;
        s_tracker.target_valid = false;
        s_tracker.plan_active = false;
        s_tracker.reference_valid = false;
        printf("[AZ TRACKER] Unattributed RMT pulses; motor fault latched.\n");
        return;
    }

    if (!s_tracker.segment_active || status.worker_busy) return;
    s_tracker.segment_active = false;
    if (status.state == MOTOR_STATE_FAULT) {
        s_tracker.plan_active = false;
        s_tracker.tracking_enabled = false;
        s_tracker.target_valid = false;
        s_tracker.reference_valid = false;
        s_tracker.manual_jog_active = false;
        printf("[AZ TRACKER] Motor FAULT; tracking disabled; manual inspection/reset required.\n");
        return;
    }
    if (status.state == MOTOR_STATE_ARMED) {
        if (s_tracker.segment_observed_pulses !=
            (uint32_t)abs(s_tracker.segment_requested_signed_pulses)) {
            (void)motor_control_latch_fault(ESP_ERR_INVALID_STATE);
            s_tracker.plan_active = false;
            s_tracker.tracking_enabled = false;
            s_tracker.reference_valid = false;
            s_tracker.manual_jog_active = false;
            printf("[AZ TRACKER] Segment pulse count incomplete; motor fault latched.\n");
            return;
        }
        if (s_tracker.plan_remaining_signed_pulses == 0) {
            s_tracker.plan_active = false;
            if (s_tracker.manual_jog_active) {
                s_tracker.manual_jog_active = false;
                s_tracker.direction_test_jog_completed = true;
                printf("[AZ TRACKER] Bounded jog completed. Observe actual output direction before confirming the mapping.\n");
            } else {
                s_tracker.initial_alignment_pending = false;
            }
            s_tracker.last_update_us = esp_timer_get_time();
            s_tracker.have_last_update = true;
            printf("[AZ TRACKER] Physical move completed: %ld signed pulses; RMT total %llu; estimated output %.4f deg.\n",
                   (long)s_tracker.plan_total_signed_pulses,
                   (unsigned long long)status.commanded_pulses, s_tracker.position_deg);
            printf("[AZ TRACKER] Open-loop estimate updated from completed RMT pulses; physical position is not verified.\n");
        }
    } else {
        /* A stop/disarm interrupted the plan. Keep only pulses already emitted. */
        s_tracker.plan_active = false;
        s_tracker.target_valid = false;
        s_tracker.reference_valid = false;
        s_tracker.tracking_enabled = false;
        s_tracker.manual_jog_active = false;
        printf("[AZ TRACKER] Movement interrupted/disarmed; estimate includes completed RMT pulses only. Position reference is now INVALID; re-reference manually.\n");
    }
}

static bool make_plan(double target_deg, int32_t *signed_pulses,
                      double *exact_signed_pulses, double *destination_deg,
                      bool initial_alignment)
{
    const double error = target_deg - s_tracker.position_deg; /* Deliberately no 0/360 wrap. */
    if (!isfinite(error)) return false;
    /* The actual pulse-derived position already includes previous rounding error.
     * Adding a separate remainder would count that error twice for an absolute target. */
    const double exact = error * (double)s_tracker.config.pulses_per_output_revolution /
        PULSE_DEGREE_SCALE;
    if (!isfinite(exact) || fabs(exact) > (double)INT32_MAX) return false;
    const long long rounded = llround(exact);
    if (rounded > INT32_MAX || rounded < INT32_MIN) return false;
    const double destination = s_tracker.position_deg +
        (double)rounded * PULSE_DEGREE_SCALE /
        (double)s_tracker.config.pulses_per_output_revolution;
    *signed_pulses = (int32_t)rounded;
    *exact_signed_pulses = exact;
    *destination_deg = destination;
    return (initial_alignment ||
            fabs(error) <= s_tracker.bench.maximum_correction_deg) &&
        target_deg >= s_tracker.bench.physical_min_azimuth_deg &&
        target_deg <= s_tracker.bench.physical_max_azimuth_deg &&
        destination >= s_tracker.bench.physical_min_azimuth_deg &&
        destination <= s_tracker.bench.physical_max_azimuth_deg;
}

static bool issue_next_segment(void)
{
    if (!s_tracker.plan_active || s_tracker.segment_active ||
        s_tracker.plan_remaining_signed_pulses == 0) return true;
    motor_control_status_t status;
    if (motor_control_get_status(&status) != ESP_OK) {
        s_tracker.plan_active = false;
        s_tracker.target_valid = false;
        s_tracker.tracking_enabled = false;
        printf("[AZ TRACKER] Motor status unavailable; BENCH tracking disabled.\n");
        return false;
    }
    if (status.state == MOTOR_STATE_FAULT || status.state == MOTOR_STATE_DISARMED) {
        s_tracker.plan_active = false;
        s_tracker.target_valid = false;
        s_tracker.tracking_enabled = false;
        printf("[AZ TRACKER] Motor is %s; pending plan cancelled. Explicit recovery/re-arm required.\n",
               status.state == MOTOR_STATE_FAULT ? "FAULT" : "DISARMED");
        return false;
    }
    if (status.state != MOTOR_STATE_ARMED || status.worker_busy) return false;

    const uint32_t segment_limit = (uint32_t)floor(
        (double)s_tracker.bench.motor_config.max_relative_angle_deg *
        (double)s_tracker.config.pulses_per_output_revolution / PULSE_DEGREE_SCALE);
    if (segment_limit == 0U) return false;
    const uint32_t magnitude = (uint32_t)abs(s_tracker.plan_remaining_signed_pulses);
    const uint32_t segment_pulses = magnitude < segment_limit ? magnitude : segment_limit;
    const int sign = s_tracker.plan_remaining_signed_pulses < 0 ? -1 : 1;
    float segment_deg = (float)((double)segment_pulses * PULSE_DEGREE_SCALE /
        (double)s_tracker.config.pulses_per_output_revolution);
    /* Compensate float conversion so motor_control's floor never drops a pulse. */
    segment_deg = nextafterf(segment_deg, INFINITY);
    if (sign < 0) segment_deg = -segment_deg;

    const esp_err_t err = motor_control_move_relative(
        segment_deg,
        s_tracker.bench.motor_config.max_pulse_frequency_hz,
        s_tracker.bench.motor_config.acceleration_pulses_per_s2);
    if (err != ESP_OK) {
        s_tracker.plan_active = false;
        s_tracker.target_valid = false;
        s_tracker.tracking_enabled = false;
        printf("[AZ TRACKER] Segment rejected by motor controller: %s.\n", esp_err_to_name(err));
        return false;
    }
    s_tracker.segment_active = true;
    s_tracker.segment_direction_sign = sign;
    s_tracker.segment_requested_signed_pulses = sign * (int32_t)segment_pulses;
    s_tracker.segment_observed_pulses = 0U;
    return true;
}

static void print_tracking_diagnostics(const gps_data_t *gps, uint16_t ist_minute,
                                      const solar_data_t *solar, double error,
                                      int32_t pulse_command, const char *status_text)
{
    motor_control_status_t motor = {
        .state = MOTOR_STATE_UNINITIALIZED,
        .enable_mode = MOTOR_ENABLE_MODE_ENA_UNCONNECTED,
    };
    if (s_tracker.mode == AZ_TRACKER_MODE_BENCH) (void)motor_control_get_status(&motor);
    const char *mode = "PHYSICAL (BENCH)";
    const char *motor_state = "UNINITIALIZED";
    switch (motor.state) {
        case MOTOR_STATE_DISARMED: motor_state = "DISARMED"; break;
        case MOTOR_STATE_ARMED: motor_state = "ARMED"; break;
        case MOTOR_STATE_MOVING: motor_state = "MOVING"; break;
        case MOTOR_STATE_FAULT: motor_state = "FAULT"; break;
        default: break;
    }
    printf("\n========== AZIMUTH TRACKER ==========\n");
    printf("Mode                  : %s\n", mode);
    printf("GPS Fix / Fresh       : %s / %s\n", gps->fix_valid ? "VALID" : "INVALID",
           gps->data_fresh ? "YES" : "NO");
    printf("IST Time              : %02u:%02u:%02d\n", (unsigned)(ist_minute / 60U),
           (unsigned)(ist_minute % 60U), gps->utc_second);
    printf("Solar Azimuth / Elev. : %.4f / %.4f deg\n", solar->azimuth_angle, solar->elevation_angle);
    printf("Manual Reference      : CONFIRMED %.4f deg\n", s_tracker.bench.manual_reference_deg);
    printf("Estimated Motor Angle : %.4f deg (OPEN-LOOP)\n", s_tracker.position_deg);
    printf("Angular Error         : %+.4f deg (direct; no wrap)\n", error);
    printf("Required Pulses       : %ld\n", (long)pulse_command);
    printf("STEP Pulses Issued    : %llu (completed RMT transmissions)\n",
           (unsigned long long)motor.commanded_pulses);
    printf("RMT Pulses Completed  : %llu\n", (unsigned long long)motor.commanded_pulses);
    printf("Motor State           : %s | ENA: %s\n", motor_state,
           enable_mode_text(&motor));
    printf("Tracking Status       : %s | enabled: %s\n", status_text,
           s_tracker.tracking_enabled ? "YES" : "NO");
    const int64_t elapsed_us = esp_timer_get_time() - s_tracker.last_update_us;
    const int64_t interval_us = (int64_t)s_tracker.config.update_interval_seconds * 1000000LL;
    const uint32_t next_seconds = elapsed_us >= interval_us ? 0U :
        (uint32_t)((interval_us - elapsed_us + 999999LL) / 1000000LL);
    printf("Next Update           : %lu seconds\n", (unsigned long)next_seconds);
    printf("Physical Position     : UNKNOWN without feedback\n");
    printf("=====================================\n");
}

static void pause_for_stale_gps(void)
{
    if (s_tracker.mode == AZ_TRACKER_MODE_BENCH && s_tracker.bench_ready) {
        (void)motor_control_stop();
        account_completed_motor_pulses();
        s_tracker.tracking_enabled = false;
    }
    s_tracker.target_valid = false;
    if (!s_tracker.segment_active) s_tracker.plan_active = false;
    s_tracker.have_last_update = false;
    s_tracker.was_in_daytime_window = false;
    if (!s_tracker.gps_pause_reported) {
        printf("[AZ TRACKER] PAUSED: GPS snapshot is stale/invalid; no new target. BENCH requires manual re-arm/re-enable after recovery.\n");
        s_tracker.gps_pause_reported = true;
    }
}

void azimuth_tracker_process(const gps_data_t *gps)
{
    if (!s_tracker.initialized) return;
    if (s_tracker.mode == AZ_TRACKER_MODE_BENCH && s_tracker.segment_active) {
        account_completed_motor_pulses();
    }
    /* A manual jog uses the same finite RMT segments, but does not enable solar
     * tracking. In particular, rounded 1 degree = 28 pulses needs 27 + 1. */
    if (s_tracker.manual_jog_active && s_tracker.plan_active) {
        if (!s_tracker.segment_active) (void)issue_next_segment();
        return;
    }
    if (!s_tracker.tracking_enabled) return;
    if (!gps_is_usable(gps)) {
        pause_for_stale_gps();
        return;
    }
    s_tracker.gps_pause_reported = false;

    const uint16_t ist_minute = ist_minute_of_day(gps);
    const bool in_window = ist_minute >= s_tracker.config.daytime_start_ist_minute &&
        ist_minute < s_tracker.config.daytime_end_ist_minute;
    if (!in_window) {
        printf("[AZ TRACKER] Tracking stopped: outside configured IST tracking window.\n");
        if (s_tracker.mode == AZ_TRACKER_MODE_BENCH && s_tracker.bench_ready) {
            (void)motor_control_stop();
            account_completed_motor_pulses();
            s_tracker.tracking_enabled = false;
        }
        s_tracker.target_valid = false;
        if (!s_tracker.segment_active) s_tracker.plan_active = false;
        s_tracker.was_in_daytime_window = false;
        return;
    }

    if (s_tracker.mode == AZ_TRACKER_MODE_BENCH && s_tracker.plan_active &&
        !s_tracker.segment_active) {
        (void)issue_next_segment();
        return;
    }

    const int64_t now_us = esp_timer_get_time();
    const int64_t interval_us = (int64_t)s_tracker.config.update_interval_seconds * 1000000LL;
    const bool entered_window = !s_tracker.was_in_daytime_window;
    s_tracker.was_in_daytime_window = true;

    if (s_tracker.mode == AZ_TRACKER_MODE_BENCH && s_tracker.plan_active) return;
    if (!entered_window && s_tracker.have_last_update && now_us - s_tracker.last_update_us < interval_us) return;

    solar_data_t solar = {0};
    solar.latitude = gps->latitude;
    solar.longitude = gps->longitude;
    solar.year = gps->year; solar.month = gps->month; solar.day = gps->day;
    solar.utc_hour = gps->utc_hour; solar.utc_minute = gps->utc_minute; solar.utc_second = gps->utc_second;
    if (!solar_calculate(&solar) || !isfinite(solar.azimuth_angle) ||
        !isfinite(solar.elevation_angle) || solar.azimuth_angle < 0.0 || solar.azimuth_angle >= 360.0) {
        s_tracker.target_valid = false;
        printf("[AZ TRACKER] PAUSED: solar calculation rejected GPS date/time/location.\n");
        return;
    }
    s_tracker.target_deg = solar.azimuth_angle;
    s_tracker.target_valid = true;

    const double error = solar.azimuth_angle - s_tracker.position_deg;
    int32_t signed_pulses = 0;
    double exact_signed_pulses = 0.0;
    double destination = s_tracker.position_deg;
    const bool plan_ok = make_plan(solar.azimuth_angle, &signed_pulses,
                                  &exact_signed_pulses, &destination,
                                  s_tracker.initial_alignment_pending);

    const uint16_t ist_time = ist_minute;
    motor_control_status_t motor = {0};
    const bool motor_armed = motor_control_get_status(&motor) == ESP_OK &&
        motor.state == MOTOR_STATE_ARMED && motor.enable_mode_verified;
    if (!s_tracker.bench_ready || !s_tracker.reference_valid || !motor_armed) {
        print_tracking_diagnostics(gps, ist_time, &solar, error, signed_pulses,
                                   "READY; MOVEMENT INHIBITED");
        printf("[AZ TRACKER] Movement inhibited: BENCH reference/readiness or explicit motor arm is absent.\n");
        return;
    }
    if (solar.elevation_angle <= 0.0 || !plan_ok) {
        print_tracking_diagnostics(gps, ist_time, &solar, error, signed_pulses,
                                   "PAUSED / LIMIT");
        if (s_tracker.initial_alignment_pending) {
            printf("[AZ TRACKER] Initial movement inhibited: horizon, numeric, or configured travel-limit check failed.\n");
        } else {
            printf("[AZ TRACKER] Correction inhibited: horizon, correction limit, numeric, or configured travel-limit check failed.\n");
        }
        s_tracker.last_update_us = now_us;
        s_tracker.have_last_update = true;
        return;
    }
    print_tracking_diagnostics(gps, ist_time, &solar, error, signed_pulses, "MOVEMENT PLANNED");
    if (signed_pulses == 0) {
        if (s_tracker.mode == AZ_TRACKER_MODE_BENCH) {
            s_tracker.initial_alignment_pending = false;
        }
        printf("[AZ TRACKER] Within pulse resolution; no STEP command required.\n");
        s_tracker.last_update_us = now_us;
        s_tracker.have_last_update = true;
        return;
    }
    s_tracker.plan_total_signed_pulses = signed_pulses;
    s_tracker.plan_remaining_signed_pulses = signed_pulses;
    s_tracker.plan_active = true;
    if (!issue_next_segment()) {
        s_tracker.plan_active = false;
        printf("[AZ TRACKER] First bounded segment could not be queued; no automatic retry until next fresh scheduler calculation.\n");
    }
}
