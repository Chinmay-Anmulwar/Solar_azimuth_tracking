#include "tracker_console.h"

#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

#include "azimuth_tracker.h"
#include "driver/uart_vfs.h"
#include "esp_console.h"
#include "esp_log.h"
#include "motor_control.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#define TAG "tracker_console"
#define COMMAND_QUEUE_LENGTH 8

typedef enum {
    CMD_STATUS,
    CMD_PREVIEW,
    CMD_BENCH_ENTER,
    CMD_REFERENCE,
    CMD_JOG,
    CMD_ARM,
    CMD_DISARM,
    CMD_TRACK_START,
    CMD_TRACK_STOP,
    CMD_DIRECTION_CONFIRM,
    CMD_DIRECTION_CLEAR,
    CMD_FAULT_CLEAR,
} tracker_command_kind_t;

typedef struct {
    tracker_command_kind_t kind;
    motor_enable_mode_t enable_mode;
    double value[9];
} tracker_command_t;

static QueueHandle_t s_commands;
static esp_console_repl_t *s_repl;

static bool parse_double_arg(const char *text, double *value)
{
    if (text == NULL || value == NULL) return false;
    errno = 0;
    char *end = NULL;
    const double parsed = strtod(text, &end);
    if (errno != 0 || end == text || *end != '\0' || !isfinite(parsed)) return false;
    *value = parsed;
    return true;
}

static int enqueue_command(const tracker_command_t *command)
{
    if (s_commands == NULL || xQueueSend(s_commands, command, 0) != pdTRUE) {
        printf("[CONSOLE] Request queue full/unavailable; command not accepted.\n");
        return 1;
    }
    printf("[CONSOLE] Request queued for app task; no hardware action has yet been confirmed.\n");
    return 0;
}

static int cmd_status(int argc, char **argv)
{
    (void)argv;
    if (argc != 1) return 2;
    tracker_command_t cmd = {.kind = CMD_STATUS};
    return enqueue_command(&cmd);
}

static int cmd_preview(int argc, char **argv)
{
    (void)argv;
    if (argc != 1) return 2;
    tracker_command_t cmd = {.kind = CMD_PREVIEW};
    return enqueue_command(&cmd);
}

static int cmd_bench_enter(int argc, char **argv)
{
    if (argc != 9 || strcmp(argv[2], "ENA_UNCONNECTED") != 0) {
        printf("Usage: tracker-bench-enter <physical_ref_deg> ENA_UNCONNECTED <max_hz> <accel_pulses_s2> <min_deg> <max_deg> <max_correction_deg> <positive_dir_level:0|1>\n");
        return 2;
    }
    tracker_command_t cmd = {.kind = CMD_BENCH_ENTER};
    cmd.enable_mode = MOTOR_ENABLE_MODE_ENA_UNCONNECTED;
    const int source_indices[7] = {1, 3, 4, 5, 6, 7, 8};
    const int destination_indices[7] = {0, 3, 4, 5, 6, 7, 8};
    for (int i = 0; i < 7; ++i) {
        if (!parse_double_arg(argv[source_indices[i]], &cmd.value[destination_indices[i]])) {
            printf("Invalid numeric argument: %s.\n", argv[source_indices[i]]);
            return 2;
        }
    }
    if (cmd.value[8] != 0.0 && cmd.value[8] != 1.0) {
        printf("Direction level must be 0 or 1.\n");
        return 2;
    }
    return enqueue_command(&cmd);
}

static int cmd_reference(int argc, char **argv)
{
    tracker_command_t cmd = {.kind = CMD_REFERENCE};
    if (argc != 3 || !parse_double_arg(argv[1], &cmd.value[0]) ||
        strcmp(argv[2], "CONFIRM_PHYSICAL_REFERENCE") != 0) {
        printf("Usage: tracker-reference <angle_deg> CONFIRM_PHYSICAL_REFERENCE\n");
        return 2;
    }
    return enqueue_command(&cmd);
}

static int cmd_jog(int argc, char **argv)
{
    tracker_command_t cmd = {.kind = CMD_JOG};
    if (argc != 3 || !parse_double_arg(argv[1], &cmd.value[0]) ||
        strcmp(argv[2], "CONFIRM_UNLOADED_JOG") != 0 ||
        cmd.value[0] == 0.0 || fabs(cmd.value[0]) > (double)MOTOR_BENCH_MAX_RELATIVE_DEG) {
        printf("Usage: tracker-jog <signed_delta_deg, max 1.0> CONFIRM_UNLOADED_JOG\n");
        return 2;
    }
    return enqueue_command(&cmd);
}

static int cmd_simple(int argc, char **argv, tracker_command_kind_t kind,
                      const char *subcommand)
{
    (void)argv;
    (void)subcommand;
    if (argc != 1) return 2;
    tracker_command_t cmd = {.kind = kind};
    return enqueue_command(&cmd);
}

static int cmd_arm(int argc, char **argv) { return cmd_simple(argc, argv, CMD_ARM, "arm"); }
static int cmd_disarm(int argc, char **argv) { return cmd_simple(argc, argv, CMD_DISARM, "disarm"); }
static int cmd_track_start(int argc, char **argv) { return cmd_simple(argc, argv, CMD_TRACK_START, "track-start"); }
static int cmd_track_stop(int argc, char **argv) { return cmd_simple(argc, argv, CMD_TRACK_STOP, "stop"); }

static int cmd_direction_clear(int argc, char **argv)
{
    return cmd_simple(argc, argv, CMD_DIRECTION_CLEAR, "direction-clear");
}

static int cmd_direction_confirm(int argc, char **argv)
{
    if (argc != 2 || strcmp(argv[1], "CONFIRM_DIRECTION_MAPPING") != 0) {
        printf("Usage: tracker-direction-confirm CONFIRM_DIRECTION_MAPPING\n");
        return 2;
    }
    tracker_command_t cmd = {.kind = CMD_DIRECTION_CONFIRM};
    return enqueue_command(&cmd);
}

static int cmd_fault_clear(int argc, char **argv)
{
    if (argc != 2 || strcmp(argv[1], "CONFIRM_FAULT_CAUSE_INSPECTED") != 0) {
        printf("Usage: tracker-fault-clear CONFIRM_FAULT_CAUSE_INSPECTED\n");
        return 2;
    }
    tracker_command_t cmd = {.kind = CMD_FAULT_CLEAR};
    return enqueue_command(&cmd);
}

static const esp_console_cmd_t s_console_commands[] = {
    {.command = "tracker-status", .help = "Display GPS, tracker and motor status", .func = cmd_status},
    {.command = "tracker-preview", .help = "Show current SPA azimuth and proposed direct move", .func = cmd_preview},
    {.command = "tracker-bench-enter", .help = "Optional physical configuration: reference, speed, limits, direction; motor must be disarmed", .func = cmd_bench_enter},
    {.command = "tracker-reference", .help = "Arm and start motion if calibrated: <deg> CONFIRM_PHYSICAL_REFERENCE", .func = cmd_reference},
    {.command = "tracker-jog", .help = "Supervised unloaded relative jog, limited to +/-1 degree", .func = cmd_jog},
    {.command = "tracker-arm", .help = "Explicitly arm the verified driver enable", .func = cmd_arm},
    {.command = "tracker-disarm", .help = "Software stop and disarm", .func = cmd_disarm},
    {.command = "tracker-track-start", .help = "Explicitly start 7-minute tracking", .func = cmd_track_start},
    {.command = "tracker-direction-confirm", .help = "Save observed gearbox direction in NVS after unloaded jog", .func = cmd_direction_confirm},
    {.command = "tracker-direction-clear", .help = "Forget saved direction and reference while disarmed", .func = cmd_direction_clear},
    {.command = "tracker-stop", .help = "Stop tracking and cancel queued/active RMT motion", .func = cmd_track_stop},
    {.command = "tracker-fault-clear", .help = "Clear fault after inspecting the cause", .func = cmd_fault_clear},
};

bool tracker_console_init(void)
{
    if (s_commands != NULL) return false;
    s_commands = xQueueCreate(COMMAND_QUEUE_LENGTH, sizeof(tracker_command_t));
    if (s_commands == NULL) return false;

    esp_console_dev_uart_config_t uart_config = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    /* The parser/command path uses strtod, printf, and ESP-IDF logging. */
    repl_config.task_stack_size = 6144;
    repl_config.prompt = "CSP> ";
    /* This API owns UART0 driver installation and initializes esp_console. */
    esp_err_t err = esp_console_new_repl_uart(&uart_config, &repl_config, &s_repl);
    if (err != ESP_OK) {
        /*
         * ESP-IDF 5.5.3 switches UART VFS to driver mode before completing
         * REPL setup, but its failure cleanup deletes the driver without
         * switching VFS back. Restore FIFO-backed output before logging the
         * error, or ESP_LOG can recurse through a deleted UART driver.
         */
        uart_vfs_dev_use_nonblocking(uart_config.channel);
        ESP_LOGE(TAG, "UART REPL creation failed: %s", esp_err_to_name(err));
        return false;
    }

    /* The REPL helper has initialized the command registry and help command. */
    for (size_t i = 0; i < sizeof(s_console_commands) / sizeof(s_console_commands[0]); ++i) {
        err = esp_console_cmd_register(&s_console_commands[i]);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Command registration failed: %s", esp_err_to_name(err));
            return false;
        }
    }

    err = esp_console_start_repl(s_repl);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "UART REPL start failed: %s", esp_err_to_name(err));
        return false;
    }
    printf("[CONSOLE] DISARMED. With saved direction, tracker-reference arms and starts physical tracking immediately. Otherwise it arms for jog only.\n");
    printf("[CONSOLE] ENA_UNCONNECTED means the DM542 remains default-enabled; software disarm does not remove motor power.\n");
    return true;
}

void tracker_console_process(const gps_data_t *gps)
{
    if (s_commands == NULL) return;
    tracker_command_t cmd;
    while (xQueueReceive(s_commands, &cmd, 0) == pdTRUE) {
        switch (cmd.kind) {
        case CMD_STATUS:
            azimuth_tracker_print_status(gps);
            break;
        case CMD_PREVIEW:
            azimuth_tracker_print_preview(gps);
            break;
        case CMD_BENCH_ENTER: {
            azimuth_tracker_bench_config_t a = {0};
            a.manual_reference_deg = cmd.value[0];
            a.direction_mapping_verified = false;
            a.physical_min_azimuth_deg = cmd.value[5];
            a.physical_max_azimuth_deg = cmd.value[6];
            a.maximum_correction_deg = cmd.value[7];
            motor_control_get_default_config(&a.motor_config);
            a.motor_config.enable_mode = cmd.enable_mode;
            a.motor_config.enable_mode_verified = true;
            a.motor_config.driver_enable_gpio = GPIO_NUM_NC;
            a.motor_config.max_pulse_frequency_hz = (float)cmd.value[3];
            a.motor_config.acceleration_pulses_per_s2 = (float)cmd.value[4];
            a.motor_config.direction_positive_level = (int)cmd.value[8];
            printf("[CONSOLE] Physical configuration requested: ENA_UNCONNECTED. Existing RMT/task reused while DISARMED.\n");
            (void)azimuth_tracker_enter_bench(&a);
            break;
        }
        case CMD_REFERENCE:
            (void)azimuth_tracker_confirm_manual_reference(cmd.value[0], true);
            break;
        case CMD_JOG:
            (void)azimuth_tracker_manual_jog(cmd.value[0], true);
            break;
        case CMD_ARM:
            (void)azimuth_tracker_arm_bench();
            break;
        case CMD_DISARM:
            (void)azimuth_tracker_set_enabled(false);
            printf("[CONSOLE] Software stop/disarm requested. The active finite RMT chunk may complete before cancellation.\n");
            break;
        case CMD_TRACK_START:
            (void)azimuth_tracker_set_enabled(true);
            break;
        case CMD_TRACK_STOP:
            (void)azimuth_tracker_set_enabled(false);
            printf("[CONSOLE] Software stop requested.\n");
            break;
        case CMD_DIRECTION_CONFIRM:
            (void)azimuth_tracker_confirm_direction_mapping(true);
            break;
        case CMD_DIRECTION_CLEAR:
            (void)azimuth_tracker_clear_direction();
            break;
        case CMD_FAULT_CLEAR:
            (void)azimuth_tracker_set_enabled(false);
            printf("[CONSOLE] Fault clear requested after inspection. Position reference will be invalidated; re-reference and re-arm are required.\n");
            (void)azimuth_tracker_clear_motor_fault();
            break;
        }
    }
}
