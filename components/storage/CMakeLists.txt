idf_component_register(
    SRCS "ringbuf.c"
    INCLUDE_DIRS "include"
    REQUIRES common esp_partition freertos
)
