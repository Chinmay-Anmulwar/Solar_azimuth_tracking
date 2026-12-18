#ifndef TRACKER_CONSOLE_H
#define TRACKER_CONSOLE_H

#include <stdbool.h>
#include "gps.h"

/* REPL callbacks only enqueue requests. app_main remains the sole tracker owner. */
bool tracker_console_init(void);
void tracker_console_process(const gps_data_t *gps);

#endif
