idf_component_register(SRCS "mcp2518fd_can.c" "mcp_spi.c"
                        INCLUDE_DIRS "include"
                        REQUIRES driver esp_timer)
