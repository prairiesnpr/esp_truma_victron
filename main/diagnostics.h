#pragma once
#include "cJSON.h"
#include "esp_err.h"
#include "esp_http_server.h"

/* Read-only web diagnostics. Nothing here changes Shelly components. */
cJSON *truma_lin_diagnostics(void);
cJSON *shelly_rpc_diagnostics(void);
void diagnostics_time_synced(const char *source);
esp_err_t diagnostics_init(httpd_handle_t server);
void diagnostics_add_age(cJSON *o, const char *key, long long ms);
