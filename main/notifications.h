#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "cJSON.h"
#include "app_config.h"

enum {
    NOTIF_WATER_HOT = 0,
    NOTIF_RESERVED_1,       /* Preserve saved notification bit positions. */
    NOTIF_LINK_RESTORED,
    NOTIF_TRUMA_WARNING,
    NOTIF_FREEZE_RISK,
    NOTIF_LINK_LOST,
    NOTIF_TRUMA_FAULT,
    NOTIF_FREEZING,
    NOTIF_ROOM_NOT_REACHING,
    NOTIF_COUNT
};
#define NOTIF_ALL_ENABLED ((1U << NOTIF_COUNT) - 1U)

void notifications_init(void);
void notifications_start(void);
void notifications_add_json(cJSON *o);
void notifications_config_get_json(cJSON *o);
/* Validates notification settings. Returns NULL or an error message. */
const char *notifications_config_validate(const cJSON *root);
void notifications_config_apply(const cJSON *root, void *cfg);


