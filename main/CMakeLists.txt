idf_component_register(SRCS   "sfdt_modem/sfdt_modem.cc"
                             "sfdt_modem/sfdt_audio.cc"
                             "sfdt_modem/sfdt_pcm_dump.cc"
                             "sfdt_modem/audio_codec.cc"
                             "main.cc"
                    PRIV_REQUIRES mbedtls esp_driver_spi esp_driver_gpio esp_driver_i2s esp_driver_i2c esp_psram esp_mm esp_pm esp_http_client spi_flash esp_app_format esp_timer app_update esp_driver_usb_serial_jtag
                    INCLUDE_DIRS "." "sfdt_modem")
