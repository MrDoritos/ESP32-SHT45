idf_component_register(
    SRCS "main.c" "httpd_api.c"
    INCLUDE_DIRS "."
    EMBED_FILES "web/index.html.gz"
    REQUIRES common storage esp_event esp_http_server esp_netif esp_timer esp_wifi json mdns nvs_flash freertos
)

target_include_directories(${COMPONENT_LIB} PRIVATE "${CMAKE_SOURCE_DIR}/..")
