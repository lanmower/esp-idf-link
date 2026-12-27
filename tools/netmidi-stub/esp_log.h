#pragma once

#include <cstdio>

#define ESP_LOGI(tag, ...) ((void)(tag), (void)snprintf(nullptr, 0, __VA_ARGS__))
#define ESP_LOGW(tag, ...) ((void)(tag), (void)snprintf(nullptr, 0, __VA_ARGS__))
#define ESP_LOGE(tag, ...) ((void)(tag), (void)snprintf(nullptr, 0, __VA_ARGS__))
