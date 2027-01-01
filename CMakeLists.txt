# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Initialise pico_sdk from installed location
# (note this can come from environment, CMake cache etc)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico2 CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(BME463_SENDER C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# Add executable. Default name is the project name, version 0.1

add_subdirectory(fatfs)
add_subdirectory(drivers)
add_subdirectory(app)

# Umbrella INTERFACE library for BME463 Sender firmware targets
add_library(BME463_Sender_Library INTERFACE)
target_link_libraries(BME463_Sender_Library INTERFACE
        bme463_app
        bme463_drivers
)

add_executable(BME463_SENDER
        BME463_SENDER.c
)

pico_set_program_name(BME463_SENDER "BME463_SENDER")
pico_set_program_version(BME463_SENDER "1.0")

# Generate PIO header (uncomment when a .pio file is added)
# pico_generate_pio_header(BME463_SENDER ${CMAKE_CURRENT_LIST_DIR}/blink.pio)

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(BME463_SENDER 0)
pico_enable_stdio_usb(BME463_SENDER 1)

# Add the standard library to the build
target_link_libraries(BME463_SENDER
        pico_stdlib)

# Add the standard include files to the build
target_include_directories(BME463_SENDER PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
)

# Add any user requested libraries
target_link_libraries(BME463_SENDER 
        BME463_Sender_Library
        FatFs_SPI
        hardware_spi
        hardware_i2c
        hardware_dma
        hardware_pio
        hardware_interp
        hardware_timer
        hardware_watchdog
        hardware_clocks
        )

pico_add_extra_outputs(BME463_SENDER)

# Hardware Cortex-M33 MSPLIM stack guards and full 4 KB scratch stacks per core
target_compile_definitions(BME463_SENDER PRIVATE
        PICO_USE_STACK_GUARDS=1
        PICO_STACK_SIZE=0x1000
        PICO_CORE1_STACK_SIZE=0x1000
)

# Strict NASA Power-of-Ten compiler checks on first-party entry point
set_source_files_properties(
        ${CMAKE_CURRENT_LIST_DIR}/BME463_SENDER.c
        PROPERTIES COMPILE_OPTIONS
        "-Wall;-Wextra;-Wshadow;-Wvla;-Wstack-usage=384;-fstack-protector-strong"
)

# Silence third-party FatFs debug/trace prints without modifying fatfs/ files
target_link_options(BME463_SENDER PRIVATE
        -Wl,--wrap=my_printf
)
set_source_files_properties(
        ${CMAKE_CURRENT_LIST_DIR}/fatfs/sd_driver/sd_spi.c
        ${CMAKE_CURRENT_LIST_DIR}/fatfs/sd_driver/sd_card.c
        PROPERTIES COMPILE_DEFINITIONS
        "printf=bme463_fatfs_silent_printf"
)


