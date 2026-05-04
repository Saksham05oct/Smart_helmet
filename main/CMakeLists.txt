idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    EMBED_FILES "index.html"
                    REQUIRES "esp_http_server" "nvs_flash" "esp_wifi" "freertos" "esp_driver_gpio" "esp_driver_uart" "esp_driver_i2c" "esp_adc")
