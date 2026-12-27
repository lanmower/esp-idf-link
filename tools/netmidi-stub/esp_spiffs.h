#pragma once

#include <cstddef>
#include "esp_err.h"

struct esp_vfs_spiffs_conf_t {
    const char* base_path;
    const char* partition_label;
    size_t max_files;
    bool format_if_mount_failed;
};

extern bool witness_mounted;

inline bool esp_spiffs_mounted(const char*) { return witness_mounted; }
inline esp_err_t esp_vfs_spiffs_register(const esp_vfs_spiffs_conf_t*) { return witness_mounted ? ESP_OK : ESP_FAIL; }
inline esp_err_t esp_spiffs_info(const char*, size_t* total, size_t* used) {
    if (!witness_mounted) return ESP_FAIL;
    *total = 100000;
    *used = 0;
    return ESP_OK;
}
