#pragma once

#include <cstdio>
#include "esp_err.h"

struct esp_netif_t;
struct esp_ip4_addr_t { unsigned addr; };
struct esp_netif_ip_info_t { esp_ip4_addr_t ip, netmask, gw; };

inline esp_netif_t* esp_netif_get_default_netif() { return nullptr; }
inline esp_err_t esp_netif_get_ip_info(esp_netif_t*, esp_netif_ip_info_t*) { return ESP_FAIL; }
inline char* esp_ip4addr_ntoa(const esp_ip4_addr_t*, char* buf, int len) { snprintf(buf, len, "0.0.0.0"); return buf; }
