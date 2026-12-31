set(srcs "esp_hid_host_main.c")
set(include_dirs ".")

idf_component_register(SRCS "${srcs}"
                       INCLUDE_DIRS "${include_dirs}"
                       REQUIRES bt esp_driver_uart
                       PRIV_REQUIRES nvs_flash)
