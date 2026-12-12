idf_component_register(SRCS "main.c" INCLUDE_DIRS "."
                       REQUIRES ieee802154 driver esp_timer nvs_flash)
