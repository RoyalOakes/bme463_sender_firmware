add_library(bme463_drivers INTERFACE)

set(BME463_DRIVER_SOURCES
    ${CMAKE_CURRENT_LIST_DIR}/bme463_hw.c
    ${CMAKE_CURRENT_LIST_DIR}/hw_config.c
    ${CMAKE_CURRENT_LIST_DIR}/mcp4728t.c
    ${CMAKE_CURRENT_LIST_DIR}/cat24c256.c
    ${CMAKE_CURRENT_LIST_DIR}/slave_spi.c
    ${CMAKE_CURRENT_LIST_DIR}/status_leds.c
)

target_sources(bme463_drivers INTERFACE ${BME463_DRIVER_SOURCES})

set_source_files_properties(${BME463_DRIVER_SOURCES} PROPERTIES COMPILE_OPTIONS
    "-Wall;-Wextra;-Wshadow;-Wvla;-Wstack-usage=384;-fstack-protector-strong"
)

target_include_directories(bme463_drivers INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_SOURCE_DIR}/include
)

target_link_libraries(bme463_drivers INTERFACE
    pico_stdlib
    FatFs_SPI
    hardware_spi
    hardware_i2c
    hardware_dma
    hardware_pio
    hardware_watchdog
)
