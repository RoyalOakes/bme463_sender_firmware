add_library(bme463_app INTERFACE)

set(BME463_APP_SOURCES
    ${CMAKE_CURRENT_LIST_DIR}/bme463_cli.c
    ${CMAKE_CURRENT_LIST_DIR}/bme463_cmd.c
    ${CMAKE_CURRENT_LIST_DIR}/bme463_wfdb.c
    ${CMAKE_CURRENT_LIST_DIR}/bme463_wavegen.c
    ${CMAKE_CURRENT_LIST_DIR}/bme463_noise.c
    ${CMAKE_CURRENT_LIST_DIR}/bme463_patchbay.c
    ${CMAKE_CURRENT_LIST_DIR}/bme463_stream.c
)

target_sources(bme463_app INTERFACE ${BME463_APP_SOURCES})

set_source_files_properties(${BME463_APP_SOURCES} PROPERTIES COMPILE_OPTIONS
    "-Wall;-Wextra;-Wshadow;-Wvla;-Wstack-usage=384;-fstack-protector-strong"
)

target_include_directories(bme463_app INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_SOURCE_DIR}/include
)

target_link_libraries(bme463_app INTERFACE
    pico_stdlib
    pico_multicore
    bme463_drivers
    FatFs_SPI
)
