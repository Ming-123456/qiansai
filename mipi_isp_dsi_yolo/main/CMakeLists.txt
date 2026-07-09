idf_component_register(SRCS "face_detect.cpp" "mipi_isp_dsi_main.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_mm esp_driver_isp esp_driver_cam esp_driver_i2c esp_driver_uart
                                 dsi_init sensor_init
                                 esp-dl human_face_detect
                       )

# Touch main.c before each build so ninja always recompiles it.
# This ensures __DATE__/__TIME__ in the serial output reflects the actual build time.
add_custom_command(TARGET ${COMPONENT_LIB} PRE_BUILD
    COMMAND ${CMAKE_COMMAND} -E touch ${CMAKE_CURRENT_SOURCE_DIR}/mipi_isp_dsi_main.c
    COMMENT "Force main.c rebuild for fresh timestamp"
)
