idf_component_register(
    SRCS "main.c" "sht45.c"
    INCLUDE_DIRS "."
    REQUIRES common driver esp_adc esp_event esp_timer esp_wifi nvs_flash freertos
)

target_include_directories(${COMPONENT_LIB} PRIVATE "${CMAKE_SOURCE_DIR}/..")
