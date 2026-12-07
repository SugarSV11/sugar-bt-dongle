cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD waveshare_rp2040_zero CACHE STRING "Board")
list(APPEND CMAKE_PREFIX_PATH ${CMAKE_CURRENT_LIST_DIR}/cmake)

include(pico_sdk_import.cmake)

project(sugar_bt_rp2040 C CXX ASM)
set(CMAKE_C_STANDARD 11)

pico_sdk_init()

add_executable(sugar_bt_rp2040
    main.c
    sugar_bth.c
    usb_descriptors.c
)
target_include_directories(sugar_bt_rp2040 PRIVATE ${CMAKE_CURRENT_LIST_DIR})
target_compile_options(sugar_bt_rp2040 PRIVATE -Wall -Wextra -Wno-unused-parameter)
target_link_libraries(sugar_bt_rp2040 PRIVATE
    pico_stdlib
    pico_unique_id
    hardware_uart
    hardware_pio
    hardware_watchdog
    tinyusb_device
)
# La UART0 es para el ESP32: nada de stdio por ahi
pico_enable_stdio_uart(sugar_bt_rp2040 0)
pico_enable_stdio_usb(sugar_bt_rp2040 0)

pico_add_extra_outputs(sugar_bt_rp2040)
