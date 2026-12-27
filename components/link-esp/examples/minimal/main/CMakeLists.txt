idf_component_register(SRCS "main.cpp"
                       REQUIRES link-esp esp_netif esp_event esp_timer nvs_flash
                                esp_driver_uart esp_wifi esp_eth)
