idf_component_register(SRCS "main.c" INCLUDE_DIRS "."
                       REQUIRES driver esp_timer nvs_flash app_update ieee802154)
# v0.11.3: o LQI de cada quadro e refeito pelo RSSI antes de chegar ao ZBOSS
target_link_libraries(${COMPONENT_LIB} INTERFACE
    "-Wl,--wrap=esp_ieee802154_receive_done"
    "-Wl,--wrap=esp_ieee802154_transmit_done")
