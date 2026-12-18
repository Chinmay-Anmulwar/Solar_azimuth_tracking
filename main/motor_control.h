#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* GPIO18 and GPIO19 are reserved for azimuth STEP and DIR. */
#define MOTOR_STEP_GPIO GPIO_NUM_18
#define MOTOR_DIR_GPIO  GPIO_NUM_19

/* 1.8-degree motor, 2 microsteps/full step, and 25:1 gearbox. */
#define MOTOR_FULL_STEPS_PER_REVOLUTION 200UL
#define MOTOR_MICROSTEPS_PER_FULL_STEP  2UL
#define MOTOR_GEAR_REDUCTION_RATIO      25UL
#define MOTOR_OUTPUT_PULSES_PER_REVOLUTION \
    (MOTOR_FULL_STEPS_PER_REVOLUTION * MOTOR_MICROSTEPS_PER_FULL_STEP * \
     MOTOR_GEAR_REDUCTION_RATIO)

/* Initial commissioning limit: no more than one output degree per command. */
#define MOTOR_BENCH_MAX_RELATIVE_DEG 1.0f

typedef enum {
    MOTOR_STATE_UNINITIALIZED = 0,
    MOTOR_STATE_DISARMED,
    MOTOR_STATE_ARMED,
    MOTOR_STATE_MOVING,
    MOTOR_STATE_FAULT
} motor_control_state_t;

typedef enum {
    MOTOR_ENABLE_MODE_UNCONFIGURED = 0,
    MOTOR_ENABLE_MODE_GPIO,
    /* DM542 V3 ENA terminals remain open; the drive uses its default-enabled state. */
    MOTOR_ENABLE_MODE_ENA_UNCONNECTED
} motor_enable_mode_t;

typedef struct {
    float max_pulse_frequency_hz;
    float acceleration_pulses_per_s2;
    float max_relative_angle_deg; /* Must be > 0 and <= MOTOR_BENCH_MAX_RELATIVE_DEG. */
    uint32_t direction_setup_us;
    uint32_t direction_hold_us;
    int direction_positive_level; /* 0 or 1; physical direction must be calibrated later. */

    motor_enable_mode_t enable_mode;
    /* Used only with MOTOR_ENABLE_MODE_GPIO. */
    gpio_num_t driver_enable_gpio;
    int driver_enable_active_level; /* 0 or 1 */
    /* True only after the selected enable mode and its physical behavior are verified. */
    bool enable_mode_verified;
} motor_control_config_t;

typedef struct {
    motor_control_state_t state;
    esp_err_t last_error;
    uint64_t commanded_pulses;
    uint32_t last_move_pulses;
    float last_move_angle_deg;
    motor_enable_mode_t enable_mode;
    bool enable_mode_verified;
    /* True only when a GPIO controls ENA; false in ENA_UNCONNECTED mode. */
    bool driver_enable_configured;
    bool worker_busy;
    /* Resource snapshot, copied under the motor mutex; no GPIO action is performed. */
    bool rmt_initialized; /* Both channel and encoder exist. */
    bool rmt_enabled;
    bool worker_initialized;
    bool command_queue_initialized;
} motor_control_status_t;

/* Fill conservative commissioning defaults; this does not initialize or arm anything. */
void motor_control_get_default_config(motor_control_config_t *config);

/* Start the dedicated worker/RMT channel, always in DISARMED state. No pulse is generated. */
esp_err_t motor_control_init(const motor_control_config_t *config);

/* Update timing/speed/direction limits only while DISARMED and idle. The existing
 * GPIO/RMT channel/task and enable wiring are retained; no pulses are generated. */
esp_err_t motor_control_reconfigure(const motor_control_config_t *config);

/* Explicitly arm. Requires a verified enable mode; ENA_UNCONNECTED cannot electrically disable the driver. */
esp_err_t motor_control_arm(void);

/* Cancel active/pending motion and return to DISARMED. The active RMT chunk may finish first. */
esp_err_t motor_control_disarm(void);
esp_err_t motor_control_stop(void);

/* Latch a fault and cancel motion. Pass a non-ESP_OK reason. */
esp_err_t motor_control_latch_fault(esp_err_t reason);

/* Clear a latched fault only after the worker has stopped; leaves the module DISARMED. */
esp_err_t motor_control_clear_fault(void);

/* Queue one bounded relative move. Returns immediately; no absolute-position claim is made. */
esp_err_t motor_control_move_relative(float angle_deg,
                                      float requested_max_frequency_hz,
                                      float acceleration_pulses_per_s2);

/* Copy the current state/counters into caller-owned storage. */
esp_err_t motor_control_get_status(motor_control_status_t *status);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_CONTROL_H */
