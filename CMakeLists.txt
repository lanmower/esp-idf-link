cmake_minimum_required(VERSION 3.5)
if("$ENV{IDF_PATH}" STREQUAL "")
    message(FATAL_ERROR "IDF_PATH is not set; source your ESP-IDF export.sh before configuring.")
endif()
set(EXTRA_COMPONENT_DIRS "$ENV{IDF_PATH}/examples/common_components/protocol_examples_common")
# Experiment build (CI workflow_dispatch link_sess_experiment): hook on, Wi-Fi TX/RX wraps.
# MEMP_STATS follows LINK_MEMP_STATS: 1 forces it on, 0 forces it off; unset keeps the experiment default (on).
# main keeps LINK_SESS_HOOK defaulting to 0 in Sessions.hpp; production builds set neither variable.
if("$ENV{LINK_SESS_EXPERIMENT}" STREQUAL "1")
    add_compile_definitions(LINK_SESS_HOOK=1)
    add_link_options(-Wl,--wrap=esp_wifi_internal_tx -Wl,--wrap=esp_wifi_internal_tx_by_ref -Wl,--wrap=esp_wifi_internal_reg_rxcb)
endif()
if("$ENV{LINK_MEMP_STATS}" STREQUAL "1" OR (("$ENV{LINK_SESS_EXPERIMENT}" STREQUAL "1") AND NOT ("$ENV{LINK_MEMP_STATS}" STREQUAL "0")))
    add_compile_definitions(MEMP_STATS=1)
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(link-idf-example)
