#pragma once
#include <stdbool.h>
#include "cJSON.h"

/* Storage sleep: when the CP Plus (LIN master) has been silent for 10 minutes,
 * the DC bus is off. Deep sleep the bridge, waking on LIN RX activity or every
 * 15 minutes, and go back to sleep after a 30 s LIN check if the bus is still
 * dead. Never sends heater commands. */

/* Call at the very start of app_main: records the wake cause and releases the
 * LIN transceiver enable pad if it was held low through deep sleep. */
void storage_sleep_boot_init(void);

/* Starts the monitor task. */
void storage_sleep_start(void);

/* Adds lin_dead_s, sleep_enabled, last_wake_reason (and detail) to a JSON object. */
void storage_sleep_add_json(cJSON *o);

bool storage_sleep_enabled(void);
void storage_sleep_set_enabled(bool en);

/* Block sleep while an OTA upload is in progress. */
void storage_sleep_ota_active(bool active);
