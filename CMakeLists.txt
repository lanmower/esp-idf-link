cmake_minimum_required(VERSION 3.5)
if("$ENV{IDF_PATH}" STREQUAL "")
    message(FATAL_ERROR "IDF_PATH is not set; source your ESP-IDF export.sh before configuring.")
endif()
set(EXTRA_COMPONENT_DIRS "$ENV{IDF_PATH}/examples/common_components/protocol_examples_common")
# Experiment build only (CI workflow_dispatch input): hook on, lwIP pool stats on.
# main keeps LINK_SESS_HOOK defaulting to 0 in Sessions.hpp.
if("$ENV{LINK_SESS_EXPERIMENT}" STREQUAL "1")
    add_compile_definitions(LINK_SESS_HOOK=1 MEMP_STATS=1)
    add_link_options(-Wl,--wrap=esp_wifi_internal_tx -Wl,--wrap=esp_wifi_internal_tx_by_ref -Wl,--wrap=esp_wifi_internal_reg_rxcb)
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(link-idf-example)
