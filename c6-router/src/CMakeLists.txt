idf_component_register(SRCS "main.c" INCLUDE_DIRS "."
                       REQUIRES driver esp_timer nvs_flash app_update ieee802154)
