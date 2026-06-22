idf_component_register(SRCS "ir_blaster.c"
                       INCLUDE_DIRS "."
                       REQUIRES driver esp_wifi esp_event esp_netif nvs_flash esp_http_server)
