#pragma once
#include "esp_err.h"
#include "esp_http_server.h"
#include "truma_lin.h"

esp_err_t shelly_rpc_init(httpd_handle_t server);
void shelly_rpc_notify_state(const truma_state_t *st);
void shelly_rpc_notify_all(void);
void shelly_rpc_set_enabled(bool enabled);
bool shelly_rpc_is_enabled(void);
const char *shelly_rpc_device_id(void);

/* USB builds: true when the peer is on 172.26.26.0/24. WiFi builds: always true. */
bool shelly_rpc_peer_allowed(httpd_req_t *req);
