# Emulation only: the ticker firmware in QEMU, with OpenCores Ethernet standing in for Wi-Fi.
# The project adds this directory only when TICKER_EMULATION=1 (see /CMakeLists.txt), so a
# shipped build never compiles or links any of it.
idf_component_register(SRCS "virtual_radio.c" "virtual_inputs.c"
                       REQUIRES esp_wifi esp_eth esp_netif esp_event esp_timer esp_adc driver
                                esp_driver_uart esp_driver_touch_sens esp_driver_gptimer esp_hal_wdt
                       WHOLE_ARCHIVE)

set(wrapped
    esp_netif_create_default_wifi_sta esp_netif_create_default_wifi_ap esp_netif_destroy_default_wifi
    esp_wifi_init esp_wifi_start esp_wifi_stop esp_wifi_set_mode esp_wifi_get_mode
    esp_wifi_set_config esp_wifi_get_config esp_wifi_connect esp_wifi_disconnect
    esp_wifi_scan_start esp_wifi_scan_get_ap_num esp_wifi_scan_get_ap_records
    esp_wifi_set_ps esp_wifi_get_mac esp_wifi_sta_get_ap_info esp_wifi_statis_dump
    adc_oneshot_new_unit adc_oneshot_config_channel adc_oneshot_read
    touch_pad_init touch_pad_set_voltage touch_pad_filter_start touch_pad_set_fsm_mode
    touch_pad_config touch_pad_set_cnt_mode touch_pad_read_filtered
    gptimer_register_event_callbacks gptimer_set_alarm_action gptimer_start _Z14midi_bulk_pumpv)
foreach(sym IN LISTS wrapped)
    target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=${sym}")
endforeach()
# Same legacy touch header as main/.
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-error=cpp)
