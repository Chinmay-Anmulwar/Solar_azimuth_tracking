#include "motor_control.h"

#include <math.h>
#include <string.h>

#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define MOTOR_TAG "az_motor"

#define MOTOR_RMT_RESOLUTION_HZ         1000000UL /* one tick per microsecond */
#define MOTOR_RMT_MEMORY_SYMBOLS        64U
#define MOTOR_RMT_QUEUE_DEPTH           1U
#define MOTOR_RMT_CHUNK_BUDGET_US       20000UL
#define MOTOR_RMT_WAIT_TIMEOUT_MS       100U
#define MOTOR_STEP_HIGH_US              5U /* DM542 V3 minimum is 2.5 us; verify at driver input. */
#define MOTOR_STEP_ACTIVE_LEVEL         1U
#define MOTOR_STEP_IDLE_LEVEL           0U
#define MOTOR_ENABLE_TO_DIR_SETUP_US    200000LL
#define MOTOR_MIN_PULSE_FREQUENCY_HZ    40.0f
#define MOTOR_MAX_PULSE_FREQUENCY_HZ    500.0f
#define MOTOR_MAX_ACCEL_PULSES_PER_S2   10000.0f
#define MOTOR_MIN_DIRECTION_TIME_US     5U
#define MOTOR_MAX_DIRECTION_TIME_US     100000U
#define MOTOR_TASK_STACK_BYTES          4096U
#define MOTOR_TASK_PRIORITY             5U
#define MOTOR_COMMAND_QUEUE_LENGTH      1U

typedef struct {
    uint32_t generation;
    uint32_t pulse_count;
    int direction_level;
    float maximum_frequency_hz;
    float acceleration_pulses_per_s2;
} motor_command_t;

static SemaphoreHandle_t s_lock;
static QueueHandle_t s_command_queue;
static TaskHandle_t s_worker_task;
static rmt_channel_handle_t s_rmt_channel;
static rmt_encoder_handle_t s_rmt_encoder;
static bool s_rmt_enabled;
static motor_control_config_t s_config;
static motor_control_state_t s_state = MOTOR_STATE_UNINITIALIZED;
static esp_err_t s_last_error = ESP_OK;
static uint32_t s_generation;
static uint64_t s_commanded_pulses;
static uint32_t s_last_move_pulses;
static float s_last_move_angle_deg;
static bool s_worker_busy;
static int64_t s_enable_asserted_at_us;

static bool lock_state(void)
{
    return s_lock != NULL && xSemaphoreTake(s_lock, portMAX_DELAY) == pdTRUE;
}

static void unlock_state(void)
{
    (void)xSemaphoreGive(s_lock);
}

static bool enable_is_configured(const motor_control_config_t *config)
{
    if (config == NULL || !config->enable_mode_verified) return false;
    if (config->enable_mode == MOTOR_ENABLE_MODE_ENA_UNCONNECTED) {
        return config->driver_enable_gpio == GPIO_NUM_NC;
    }
    return config->enable_mode == MOTOR_ENABLE_MODE_GPIO &&
           config->driver_enable_gpio != GPIO_NUM_NC;
}

void motor_control_get_default_config(motor_control_config_t *config)
{
    if (config == NULL) {
        return;
    }

    *config = (motor_control_config_t) {
        .max_pulse_frequency_hz = 500.0f,
        .acceleration_pulses_per_s2 = 200.0f,
        .max_relative_angle_deg = MOTOR_BENCH_MAX_RELATIVE_DEG,
        .direction_setup_us = 10U,
        .direction_hold_us = 10U,
        .direction_positive_level = 1,
        /* Matches the installed DM542 V3 wiring; still requires operator confirmation for BENCH. */
        .enable_mode = MOTOR_ENABLE_MODE_ENA_UNCONNECTED,
        .driver_enable_gpio = GPIO_NUM_NC,
        .driver_enable_active_level = 0,
        .enable_mode_verified = false,
    };
}

static esp_err_t validate_config(const motor_control_config_t *config)
{
    if (config == NULL ||
        !isfinite(config->max_pulse_frequency_hz) ||
        !isfinite(config->acceleration_pulses_per_s2) ||
        !isfinite(config->max_relative_angle_deg) ||
        config->max_pulse_frequency_hz < MOTOR_MIN_PULSE_FREQUENCY_HZ ||
        config->max_pulse_frequency_hz > MOTOR_MAX_PULSE_FREQUENCY_HZ ||
        config->acceleration_pulses_per_s2 <= 0.0f ||
        config->acceleration_pulses_per_s2 > MOTOR_MAX_ACCEL_PULSES_PER_S2 ||
        config->max_relative_angle_deg <= 0.0f ||
        config->max_relative_angle_deg > MOTOR_BENCH_MAX_RELATIVE_DEG ||
        config->direction_setup_us < MOTOR_MIN_DIRECTION_TIME_US ||
        config->direction_setup_us > MOTOR_MAX_DIRECTION_TIME_US ||
        config->direction_hold_us < MOTOR_MIN_DIRECTION_TIME_US ||
        config->direction_hold_us > MOTOR_MAX_DIRECTION_TIME_US ||
        (config->direction_positive_level != 0 && config->direction_positive_level != 1) ||
        (config->driver_enable_active_level != 0 && config->driver_enable_active_level != 1)) {
        return ESP_ERR_INVALID_ARG;
    }

    switch (config->enable_mode) {
    case MOTOR_ENABLE_MODE_GPIO:
        if (!config->enable_mode_verified ||
            config->driver_enable_gpio == GPIO_NUM_NC ||
            config->driver_enable_gpio < GPIO_NUM_0 ||
            config->driver_enable_gpio >= GPIO_NUM_MAX ||
            config->driver_enable_gpio == MOTOR_STEP_GPIO ||
            config->driver_enable_gpio == MOTOR_DIR_GPIO ||
            config->driver_enable_gpio == GPIO_NUM_25 ||
            config->driver_enable_gpio == GPIO_NUM_26) {
            return ESP_ERR_INVALID_ARG;
        }
        break;
    case MOTOR_ENABLE_MODE_ENA_UNCONNECTED:
        if (!config->enable_mode_verified || config->driver_enable_gpio != GPIO_NUM_NC) {
            return ESP_ERR_INVALID_ARG;
        }
        break;
    case MOTOR_ENABLE_MODE_UNCONFIGURED:
    default:
        return ESP_ERR_INVALID_ARG;
    }

    if (config->enable_mode != MOTOR_ENABLE_MODE_GPIO &&
        config->driver_enable_gpio != GPIO_NUM_NC) {
        return ESP_ERR_INVALID_ARG;
    }

    return ESP_OK;
}

static esp_err_t set_driver_enabled_locked(bool enabled)
{
    if (s_config.enable_mode == MOTOR_ENABLE_MODE_GPIO) {
        const int level = enabled ? s_config.driver_enable_active_level
                                  : 1 - s_config.driver_enable_active_level;
        return gpio_set_level(s_config.driver_enable_gpio, level);
    }
    /* ENA_UNCONNECTED is driver-default enabled; software cannot toggle ENA. */
    return ESP_OK;
}

static void set_fault_from_worker(esp_err_t reason)
{
    if (!lock_state()) {
        return;
    }

    s_generation++;
    (void)xQueueReset(s_command_queue);
    s_state = MOTOR_STATE_FAULT;
    s_last_error = reason == ESP_OK ? ESP_FAIL : reason;
    const esp_err_t latched_reason = s_last_error;
    if (s_rmt_enabled && s_rmt_channel != NULL) {
        (void)rmt_disable(s_rmt_channel);
        s_rmt_enabled = false;
    }
    (void)set_driver_enabled_locked(false);
    unlock_state();
    ESP_LOGE(MOTOR_TAG, "Motion fault latched: %s", esp_err_to_name(latched_reason));
}

static bool command_is_current(uint32_t generation)
{
    if (!lock_state()) {
        return false;
    }
    const bool current = s_state == MOTOR_STATE_MOVING && s_generation == generation;
    unlock_state();
    return current;
}

static float pulse_rate_for_index(const motor_command_t *command, uint32_t index)
{
    /* Begin at the validated low-rate floor, then accelerate and decelerate. */
    const uint32_t steps_from_nearest_end =
        (index + 1U < command->pulse_count - index)
            ? index + 1U
            : command->pulse_count - index;
    const float distance = (float)(steps_from_nearest_end - 1U);
    const float start_rate = MOTOR_MIN_PULSE_FREQUENCY_HZ;
    float rate = sqrtf(start_rate * start_rate +
                       2.0f * command->acceleration_pulses_per_s2 * distance);
    if (rate > command->maximum_frequency_hz) {
        rate = command->maximum_frequency_hz;
    }
    return rate;
}

static esp_err_t transmit_chunk_if_current(const rmt_symbol_word_t *symbols,
                                           size_t symbol_count,
                                           uint32_t generation,
                                           bool *was_cancelled)
{
    if (!lock_state()) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_state != MOTOR_STATE_MOVING || s_generation != generation) {
        *was_cancelled = true;
        unlock_state();
        return ESP_OK;
    }

    /* Serialize the final cancellation check with queuing this finite chunk. */
    const rmt_transmit_config_t tx_config = {
        .loop_count = 0,
        .flags = {
            .eot_level = MOTOR_STEP_IDLE_LEVEL,
            .queue_nonblocking = 1,
        },
    };

    esp_err_t err = rmt_transmit(s_rmt_channel, s_rmt_encoder, symbols,
                                 symbol_count * sizeof(symbols[0]), &tx_config);
    unlock_state();
    if (err != ESP_OK) {
        return err;
    }
    return rmt_tx_wait_all_done(s_rmt_channel, MOTOR_RMT_WAIT_TIMEOUT_MS);
}

static void update_completed_pulses(uint32_t completed)
{
    if (!lock_state()) {
        return;
    }
    if (UINT64_MAX - s_commanded_pulses < completed) {
        s_commanded_pulses = UINT64_MAX;
    } else {
        s_commanded_pulses += completed;
    }
    unlock_state();
}

static void finish_command(const motor_command_t *command,
                           uint32_t completed_pulses,
                           bool cancelled)
{
    if (!lock_state()) {
        return;
    }

    s_worker_busy = false;
    if (!cancelled && s_state == MOTOR_STATE_MOVING &&
        s_generation == command->generation) {
        s_last_move_pulses = completed_pulses;
        s_last_move_angle_deg = (command->direction_level == s_config.direction_positive_level)
            ? (float)completed_pulses * 360.0f / (float)MOTOR_OUTPUT_PULSES_PER_REVOLUTION
            : -(float)completed_pulses * 360.0f / (float)MOTOR_OUTPUT_PULSES_PER_REVOLUTION;
        s_state = MOTOR_STATE_ARMED;
    }
    unlock_state();
}

static void motor_worker(void *arg)
{
    (void)arg;
    motor_command_t command;
    rmt_symbol_word_t symbols[MOTOR_RMT_MEMORY_SYMBOLS];

    for (;;) {
        if (xQueueReceive(s_command_queue, &command, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (!command_is_current(command.generation)) {
            finish_command(&command, 0U, true);
            continue;
        }

        /* GPIO-controlled ENA needs setup time; unconnected mode is already default-enabled. */
        bool cancelled_during_enable_setup = false;
        if (s_config.enable_mode == MOTOR_ENABLE_MODE_GPIO) {
            while ((esp_timer_get_time() - s_enable_asserted_at_us) <
                   MOTOR_ENABLE_TO_DIR_SETUP_US) {
                if (!command_is_current(command.generation)) {
                    cancelled_during_enable_setup = true;
                    break;
                }
                vTaskDelay(pdMS_TO_TICKS(1));
            }
        }
        if (cancelled_during_enable_setup) {
            finish_command(&command, 0U, true);
            continue;
        }

        esp_err_t err = gpio_set_level(MOTOR_DIR_GPIO, command.direction_level) == ESP_OK
            ? ESP_OK : ESP_FAIL;
        if (err != ESP_OK) {
            set_fault_from_worker(err);
            finish_command(&command, 0U, true);
            continue;
        }
        /* DIR settles before the first RMT edge; config validation enforces >= 5 us. */
        esp_rom_delay_us(s_config.direction_setup_us);

        uint32_t next_pulse = 0U;
        uint32_t completed_pulses = 0U;
        bool cancelled = false;
        while (next_pulse < command.pulse_count) {
            if (!command_is_current(command.generation)) {
                cancelled = true;
                break;
            }

            size_t symbols_used = 0U;
            uint32_t pulses_in_chunk = 0U;
            uint64_t chunk_duration_us = 0U;
            while (next_pulse < command.pulse_count &&
                   symbols_used < MOTOR_RMT_MEMORY_SYMBOLS) {
                const float rate = pulse_rate_for_index(&command, next_pulse);
                if (!isfinite(rate) || rate < MOTOR_MIN_PULSE_FREQUENCY_HZ ||
                    rate > command.maximum_frequency_hz) {
                    err = ESP_ERR_INVALID_STATE;
                    break;
                }
                uint32_t period_us = (uint32_t)ceilf(1000000.0f / rate);
                if (period_us <= MOTOR_STEP_HIGH_US) {
                    err = ESP_ERR_INVALID_STATE;
                    break;
                }
                if (symbols_used != 0U &&
                    chunk_duration_us + period_us > MOTOR_RMT_CHUNK_BUDGET_US) {
                    break;
                }

                const uint32_t low_us = period_us - MOTOR_STEP_HIGH_US;
                if (low_us > 32767U) {
                    err = ESP_ERR_INVALID_ARG;
                    break;
                }
                symbols[symbols_used++] = (rmt_symbol_word_t) {
                    /* BC337 on pulls PUL- low: GPIO-high is the active DM542 pulse. */
                    .level0 = MOTOR_STEP_ACTIVE_LEVEL,
                    .duration0 = MOTOR_STEP_HIGH_US,
                    .level1 = MOTOR_STEP_IDLE_LEVEL,
                    .duration1 = low_us,
                };
                pulses_in_chunk++;
                chunk_duration_us += period_us;
                next_pulse++;
            }

            if (err != ESP_OK) {
                break;
            }
            if (symbols_used == 0U || pulses_in_chunk == 0U) {
                err = ESP_ERR_INVALID_STATE;
                break;
            }

            err = transmit_chunk_if_current(symbols, symbols_used,
                                            command.generation, &cancelled);
            if (err != ESP_OK) {
                break;
            }
            if (cancelled) {
                break;
            }
            completed_pulses += pulses_in_chunk;
            update_completed_pulses(pulses_in_chunk);
        }

        if (err != ESP_OK) {
            set_fault_from_worker(err);
            cancelled = true;
        }
        if (completed_pulses > 0U) {
            esp_rom_delay_us(s_config.direction_hold_us);
        }
        finish_command(&command, completed_pulses, cancelled);
    }
}

static void cleanup_init_resources(void)
{
    if (s_rmt_enabled && s_rmt_channel != NULL) {
        (void)rmt_disable(s_rmt_channel);
        s_rmt_enabled = false;
    }
    if (s_rmt_channel != NULL) {
        (void)rmt_del_channel(s_rmt_channel);
        s_rmt_channel = NULL;
    }
    if (s_rmt_encoder != NULL) {
        (void)rmt_del_encoder(s_rmt_encoder);
        s_rmt_encoder = NULL;
    }
    if (s_command_queue != NULL) {
        vQueueDelete(s_command_queue);
        s_command_queue = NULL;
    }
    if (s_lock != NULL) {
        vSemaphoreDelete(s_lock);
        s_lock = NULL;
    }
}

esp_err_t motor_control_init(const motor_control_config_t *config)
{
    if (s_state != MOTOR_STATE_UNINITIALIZED) {
        return ESP_ERR_INVALID_STATE;
    }

    motor_control_config_t chosen_config;
    if (config == NULL) {
        motor_control_get_default_config(&chosen_config);
    } else {
        chosen_config = *config;
    }
    esp_err_t err = validate_config(&chosen_config);
    if (err != ESP_OK) {
        return err;
    }

    s_lock = xSemaphoreCreateMutex();
    s_command_queue = xQueueCreate(MOTOR_COMMAND_QUEUE_LENGTH, sizeof(motor_command_t));
    if (s_lock == NULL || s_command_queue == NULL) {
        cleanup_init_resources();
        return ESP_ERR_NO_MEM;
    }

    s_config = chosen_config;
    /* Preload inactive output latches before enabling the GPIO output drivers. */
    err = gpio_set_level(MOTOR_STEP_GPIO, MOTOR_STEP_IDLE_LEVEL);
    if (err == ESP_OK) {
        err = gpio_set_level(MOTOR_DIR_GPIO, 0);
    }
    if (err != ESP_OK) {
        cleanup_init_resources();
        return err;
    }
    gpio_config_t gpio_configure = {
        .pin_bit_mask = (1ULL << MOTOR_STEP_GPIO) | (1ULL << MOTOR_DIR_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    err = gpio_config(&gpio_configure);
    if (err != ESP_OK) {
        cleanup_init_resources();
        return err;
    }
    if (s_config.enable_mode == MOTOR_ENABLE_MODE_GPIO) {
        err = gpio_set_level(s_config.driver_enable_gpio,
                             1 - s_config.driver_enable_active_level);
        if (err != ESP_OK) {
            cleanup_init_resources();
            return err;
        }
        gpio_config_t enable_configure = {
            .pin_bit_mask = 1ULL << s_config.driver_enable_gpio,
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        err = gpio_config(&enable_configure);
        if (err != ESP_OK) {
            cleanup_init_resources();
            return err;
        }
    }

    const rmt_tx_channel_config_t rmt_configure = {
        .gpio_num = MOTOR_STEP_GPIO,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = MOTOR_RMT_RESOLUTION_HZ,
        .mem_block_symbols = MOTOR_RMT_MEMORY_SYMBOLS,
        .trans_queue_depth = MOTOR_RMT_QUEUE_DEPTH,
        .flags.invert_out = false,
        .flags.with_dma = false,
    };
    err = rmt_new_tx_channel(&rmt_configure, &s_rmt_channel);
    if (err != ESP_OK) {
        cleanup_init_resources();
        return err;
    }
    const rmt_copy_encoder_config_t encoder_configure = {};
    err = rmt_new_copy_encoder(&encoder_configure, &s_rmt_encoder);
    if (err != ESP_OK) {
        cleanup_init_resources();
        return err;
    }
    err = rmt_enable(s_rmt_channel);
    if (err != ESP_OK) {
        cleanup_init_resources();
        return err;
    }
    s_rmt_enabled = true;

    s_generation = 0U;
    s_commanded_pulses = 0U;
    s_last_move_pulses = 0U;
    s_last_move_angle_deg = 0.0f;
    s_worker_busy = false;
    s_enable_asserted_at_us = 0;

    if (xTaskCreate(motor_worker, "az_motor", MOTOR_TASK_STACK_BYTES,
                    NULL, MOTOR_TASK_PRIORITY, &s_worker_task) != pdPASS) {
        cleanup_init_resources();
        return ESP_ERR_NO_MEM;
    }
    s_state = MOTOR_STATE_DISARMED;
    s_last_error = ESP_OK;

    ESP_LOGI(MOTOR_TAG,
             "Initialized DISARMED; STEP=%d DIR=%d; %lu output pulses/rev; enable mode %d",
             MOTOR_STEP_GPIO, MOTOR_DIR_GPIO,
             (unsigned long)MOTOR_OUTPUT_PULSES_PER_REVOLUTION,
             (int)s_config.enable_mode);
    if (s_config.enable_mode == MOTOR_ENABLE_MODE_ENA_UNCONNECTED) {
        ESP_LOGW(MOTOR_TAG, "ENA is not connected; DM542 default is enabled and cannot be disabled by firmware");
    }
    return ESP_OK;
}

esp_err_t motor_control_reconfigure(const motor_control_config_t *config)
{
    const esp_err_t err = validate_config(config);
    if (err != ESP_OK) return err;
    if (!lock_state()) return ESP_ERR_INVALID_STATE;
    if (s_state != MOTOR_STATE_DISARMED || s_worker_busy ||
        config->enable_mode != s_config.enable_mode ||
        config->driver_enable_gpio != s_config.driver_enable_gpio ||
        config->driver_enable_active_level != s_config.driver_enable_active_level) {
        unlock_state();
        return ESP_ERR_INVALID_STATE;
    }
    s_generation++;
    (void)xQueueReset(s_command_queue);
    s_config = *config;
    unlock_state();
    return ESP_OK;
}

esp_err_t motor_control_arm(void)
{
    if (!lock_state()) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_state != MOTOR_STATE_DISARMED || s_worker_busy) {
        unlock_state();
        return ESP_ERR_INVALID_STATE;
    }
    if (!enable_is_configured(&s_config)) {
        s_last_error = ESP_ERR_NOT_SUPPORTED;
        unlock_state();
        ESP_LOGW(MOTOR_TAG, "Arm refused: verified driver-enable wiring is not configured");
        return ESP_ERR_NOT_SUPPORTED;
    }

    /* In ENA_UNCONNECTED mode, arming is a software command gate only. */
    esp_err_t err = set_driver_enabled_locked(true);
    if (err == ESP_OK) {
        s_state = MOTOR_STATE_ARMED;
        s_last_error = ESP_OK;
        s_enable_asserted_at_us = esp_timer_get_time();
    } else {
        s_state = MOTOR_STATE_FAULT;
        s_last_error = err;
    }
    unlock_state();
    if (err == ESP_OK && s_config.enable_mode == MOTOR_ENABLE_MODE_ENA_UNCONNECTED) {
        ESP_LOGW(MOTOR_TAG, "Software armed; ENA remains unconnected and the DM542 remains default-enabled");
    }
    return err;
}

static esp_err_t cancel_motion(motor_control_state_t new_state, esp_err_t reason)
{
    if (!lock_state()) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_state == MOTOR_STATE_UNINITIALIZED) {
        unlock_state();
        return ESP_ERR_INVALID_STATE;
    }
    s_generation++;
    (void)xQueueReset(s_command_queue);
    if (s_state == MOTOR_STATE_FAULT && new_state == MOTOR_STATE_DISARMED) {
        new_state = MOTOR_STATE_FAULT;
        reason = s_last_error;
    }
    s_state = new_state;
    s_last_error = reason;
    const esp_err_t disable_err = set_driver_enabled_locked(false);
    if (disable_err != ESP_OK) {
        s_state = MOTOR_STATE_FAULT;
        s_last_error = disable_err;
    }
    unlock_state();
    return disable_err;
}

esp_err_t motor_control_disarm(void)
{
    return cancel_motion(MOTOR_STATE_DISARMED, ESP_OK);
}

esp_err_t motor_control_stop(void)
{
    return motor_control_disarm();
}

esp_err_t motor_control_latch_fault(esp_err_t reason)
{
    if (reason == ESP_OK) {
        return ESP_ERR_INVALID_ARG;
    }
    return cancel_motion(MOTOR_STATE_FAULT, reason);
}

esp_err_t motor_control_clear_fault(void)
{
    if (!lock_state()) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_state != MOTOR_STATE_FAULT || s_worker_busy) {
        unlock_state();
        return ESP_ERR_INVALID_STATE;
    }

    if (!s_rmt_enabled) {
        const esp_err_t enable_err = rmt_enable(s_rmt_channel);
        if (enable_err != ESP_OK) {
            s_last_error = enable_err;
            unlock_state();
            return enable_err;
        }
        s_rmt_enabled = true;
    }

    const esp_err_t disable_err = set_driver_enabled_locked(false);
    if (disable_err != ESP_OK) {
        s_last_error = disable_err;
        unlock_state();
        return disable_err;
    }
    s_generation++;
    (void)xQueueReset(s_command_queue);
    s_state = MOTOR_STATE_DISARMED;
    s_last_error = ESP_OK;
    unlock_state();
    return ESP_OK;
}

esp_err_t motor_control_move_relative(float angle_deg,
                                      float requested_max_frequency_hz,
                                      float acceleration_pulses_per_s2)
{
    if (!isfinite(angle_deg) || !isfinite(requested_max_frequency_hz) ||
        !isfinite(acceleration_pulses_per_s2)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (angle_deg == 0.0f) {
        return ESP_OK;
    }

    if (!lock_state()) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_state == MOTOR_STATE_UNINITIALIZED) {
        unlock_state();
        return ESP_ERR_INVALID_STATE;
    }
    const motor_control_config_t config_snapshot = s_config;
    unlock_state();

    if (fabsf(angle_deg) > config_snapshot.max_relative_angle_deg ||
        requested_max_frequency_hz < MOTOR_MIN_PULSE_FREQUENCY_HZ ||
        requested_max_frequency_hz > config_snapshot.max_pulse_frequency_hz ||
        acceleration_pulses_per_s2 <= 0.0f ||
        acceleration_pulses_per_s2 > config_snapshot.acceleration_pulses_per_s2) {
        return ESP_ERR_INVALID_ARG;
    }

    const double exact_pulse_count = fabs((double)angle_deg) *
        (double)MOTOR_OUTPUT_PULSES_PER_REVOLUTION / 360.0;
    const uint32_t pulse_count = (uint32_t)floor(exact_pulse_count + 1e-9);
    const uint32_t maximum_bench_pulses = (uint32_t)floor(
        (double)MOTOR_BENCH_MAX_RELATIVE_DEG *
        (double)MOTOR_OUTPUT_PULSES_PER_REVOLUTION / 360.0);
    if (pulse_count == 0U || pulse_count > maximum_bench_pulses) {
        return ESP_ERR_INVALID_SIZE;
    }

    if (!lock_state()) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_state != MOTOR_STATE_ARMED || s_worker_busy) {
        unlock_state();
        return ESP_ERR_INVALID_STATE;
    }
    if (!enable_is_configured(&s_config)) {
        unlock_state();
        return ESP_ERR_NOT_SUPPORTED;
    }

    motor_command_t command = {
        .generation = s_generation,
        .pulse_count = pulse_count,
        .direction_level = angle_deg > 0.0f
            ? s_config.direction_positive_level
            : 1 - s_config.direction_positive_level,
        .maximum_frequency_hz = requested_max_frequency_hz,
        .acceleration_pulses_per_s2 = acceleration_pulses_per_s2,
    };
    s_state = MOTOR_STATE_MOVING;
    s_worker_busy = true;
    s_last_move_pulses = 0U;
    s_last_move_angle_deg = 0.0f;
    if (xQueueSend(s_command_queue, &command, 0) != pdTRUE) {
        s_state = MOTOR_STATE_ARMED;
        s_worker_busy = false;
        unlock_state();
        return ESP_ERR_TIMEOUT;
    }
    unlock_state();
    return ESP_OK;
}

esp_err_t motor_control_get_status(motor_control_status_t *status)
{
    if (status == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!lock_state()) {
        memset(status, 0, sizeof(*status));
        status->state = MOTOR_STATE_UNINITIALIZED;
        status->enable_mode = MOTOR_ENABLE_MODE_ENA_UNCONNECTED;
        return ESP_ERR_INVALID_STATE;
    }

    status->state = s_state;
    status->last_error = s_last_error;
    status->commanded_pulses = s_commanded_pulses;
    status->last_move_pulses = s_last_move_pulses;
    status->last_move_angle_deg = s_last_move_angle_deg;
    status->enable_mode = s_config.enable_mode;
    status->enable_mode_verified = enable_is_configured(&s_config);
    status->driver_enable_configured = enable_is_configured(&s_config);
    if (s_config.enable_mode == MOTOR_ENABLE_MODE_ENA_UNCONNECTED) {
        status->driver_enable_configured = false;
    }
    status->worker_busy = s_worker_busy;
    status->rmt_initialized = s_rmt_channel != NULL && s_rmt_encoder != NULL;
    status->rmt_enabled = s_rmt_enabled;
    status->worker_initialized = s_worker_task != NULL;
    status->command_queue_initialized = s_command_queue != NULL;
    unlock_state();
    return ESP_OK;
}
