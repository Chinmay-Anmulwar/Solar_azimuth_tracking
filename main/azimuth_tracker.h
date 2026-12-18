#ifndef AZIMUTH_TRACKER_H
#define AZIMUTH_TRACKER_H

#include <stdbool.h>
#include <stdint.h>

#include "gps.h"
#include "motor_control.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AZ_TRACKER_PULSES_PER_OUTPUT_REVOLUTION MOTOR_OUTPUT_PULSES_PER_REVOLUTION

typedef struct {
    uint32_t update_interval_seconds;
    uint16_t daytime_start_ist_minute; /* Inclusive, 0..1439 */
    uint16_t daytime_end_ist_minute;   /* Exclusive, 1..1440 */
    double physical_min_azimuth_deg;
    double physical_max_azimuth_deg;
    double maximum_correction_deg;
    uint32_t pulses_per_output_revolution;
    motor_control_config_t motor_config;
} azimuth_tracker_config_t;

/* Optional per-boot reconfiguration while the physical motor is idle/disarmed. */
typedef struct {
    double manual_reference_deg;
    double physical_min_azimuth_deg;
    double physical_max_azimuth_deg;
    double maximum_correction_deg;
    bool direction_mapping_verified;
    motor_control_config_t motor_config;
} azimuth_tracker_bench_config_t;

typedef enum {
    AZ_TRACKER_MODE_UNINITIALIZED = 0,
    AZ_TRACKER_MODE_BENCH
} azimuth_tracker_mode_t;

/* Physical RMT, seven-minute cadence, 06:00-18:00 IST; no assumed reference. */
void azimuth_tracker_get_default_config(azimuth_tracker_config_t *config);

/* Initializes physical GPIO/RMT once, DISARMED, with no valid position reference. */
bool azimuth_tracker_init(const azimuth_tracker_config_t *config);

/* Optional reconfiguration; reuses the existing RMT channel/task, never arms/moves. */
bool azimuth_tracker_enter_bench(const azimuth_tracker_bench_config_t *config);
bool azimuth_tracker_arm_bench(void);
bool azimuth_tracker_confirm_direction_mapping(bool operator_confirmed);
bool azimuth_tracker_clear_direction(void);
/* Reference confirmation arms and enables solar tracking when calibrated.
 * Otherwise arms for supervised jogging only. Requires idle/disarmed state. */
bool azimuth_tracker_confirm_manual_reference(double angle_deg, bool operator_confirmed);
bool azimuth_tracker_clear_motor_fault(void);
bool azimuth_tracker_manual_jog(double delta_deg, bool operator_confirmed_unloaded);
/* Call from task context after a verified emergency-stop input reports active. */
void azimuth_tracker_latch_emergency_stop(void);

/* Tracking permission is independent of module initialization and motor arming. */
bool azimuth_tracker_set_enabled(bool enabled);
bool azimuth_tracker_is_enabled(void);
azimuth_tracker_mode_t azimuth_tracker_get_mode(void);

/* Call periodically with the latest atomic GPS snapshot. */
void azimuth_tracker_process(const gps_data_t *gps);

/* Called by the app_main-owned command dispatcher; never from the REPL task. */
void azimuth_tracker_print_status(const gps_data_t *gps);
void azimuth_tracker_print_preview(const gps_data_t *gps);

#ifdef __cplusplus
}
#endif

#endif /* AZIMUTH_TRACKER_H */
