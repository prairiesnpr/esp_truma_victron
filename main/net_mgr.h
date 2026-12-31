#pragma once
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"
#include "esp_netif.h"

esp_err_t net_mgr_start(void);
bool net_mgr_is_connected(void);
bool net_mgr_is_ap_mode(void);
void net_mgr_get_ip(char *out, size_t out_size);
void net_mgr_get_transport_desc(char *out, size_t out_size);
esp_netif_t *net_mgr_get_netif(void);
void net_mgr_trigger_reconnect(void);
