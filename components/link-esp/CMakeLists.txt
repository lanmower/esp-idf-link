idf_component_register(REQUIRES esp_netif asio esp_timer freertos log)

# Single-core targets (ESP32-S2/C3/C6/H2...) have no CPU1; pin only where it exists.
if(CONFIG_FREERTOS_UNICORE OR CONFIG_LINK_TASK_AFFINITY_NO_AFFINITY)
  set(LINK_ESP_TASK_CORE_ID tskNO_AFFINITY)
elseif(CONFIG_LINK_TASK_AFFINITY_CPU1)
  set(LINK_ESP_TASK_CORE_ID 1)
else()
  set(LINK_ESP_TASK_CORE_ID 0)
endif()

target_compile_definitions(${COMPONENT_LIB} INTERFACE LINK_ESP_TASK_CORE_ID=${LINK_ESP_TASK_CORE_ID})

# Link's own Asio submodule is not vendored: the espressif/asio component provides Asio
# (with its lwIP select() port and the sock_utils socketpair interrupter).
set(LINK_USE_BUNDLED_ASIO OFF)
include(link/AbletonLinkConfig.cmake)
target_link_libraries(${COMPONENT_LIB} INTERFACE Ableton::Link)
