idf_component_register(SRCS "main.c" "router_stub.c" INCLUDE_DIRS "."
                       REQUIRES ieee802154 driver esp_timer nvs_flash esp_wifi esp_event esp_netif esp_coex app_update)
