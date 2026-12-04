cmake_minimum_required(VERSION 3.20)

# Pull in SDK (must be before project())
include(pico_sdk_import.cmake)

project(moto_dynamics_fw C CXX ASM)

set(PICO_BOARD "pico2" CACHE STRING "Board type (RP2350A)")
# XIAO RP2350: RP2350A with 16 MB of flash
set(PICO_PLATFORM "rp2350-arm-s" CACHE STRING "Platform (Cortex-M33 core)")

pico_sdk_init()
find_package(Python3 COMPONENTS Interpreter REQUIRED)

add_executable(moto_dynamics_fw
    src/main.c
    src/app/dynamics.c
    src/app/radar_parser.c
    src/app/render.c
    src/app/speed_tracker.c
    src/core/dsp.c
    src/core/filter.c
    src/drivers/doppler_analog.c
    src/drivers/doppler_uart.c
    src/drivers/font5x7.c
    src/drivers/lsm6ds3.c
    src/drivers/ssd1306.c
    src/hal/i2c_bus.c
)

target_include_directories(moto_dynamics_fw PRIVATE
    src
    config
)

set(MDF_DOPPLER_SOURCE "analog" CACHE STRING "Doppler radar input: analog or uart")
if (MDF_DOPPLER_SOURCE STREQUAL "uart")
    target_compile_definitions(moto_dynamics_fw PRIVATE MDF_DOPPLER_SOURCE_UART)
elseif (NOT MDF_DOPPLER_SOURCE STREQUAL "analog")
    message(FATAL_ERROR "MDF_DOPPLER_SOURCE must be 'analog' or 'uart'")
endif()

target_compile_definitions(moto_dynamics_fw PRIVATE
    PICO_FLASH_SIZE_BYTES=16777216
    PICO_STDIO_USB_CONNECT_WAIT_TIMEOUT_MS=0
    # Debug console on USB and on UART1 (D11/D12 back pads); UART0 is reserved
    # for the radar module on the front header.
    PICO_DEFAULT_UART=1
    PICO_DEFAULT_UART_TX_PIN=20
    PICO_DEFAULT_UART_RX_PIN=21
    PICO_DEFAULT_UART_BAUD_RATE=115200
)

target_compile_options(moto_dynamics_fw PRIVATE -Wall -Wextra -Wno-unused-parameter)

target_link_libraries(moto_dynamics_fw
    pico_stdlib
    pico_stdio_usb
    hardware_i2c
    hardware_adc
    hardware_dma
    hardware_watchdog
)

set_target_properties(moto_dynamics_fw PROPERTIES OUTPUT_NAME "moto-dynamics-fw")
pico_set_program_name(moto_dynamics_fw "moto-dynamics-fw")
pico_set_program_version(moto_dynamics_fw "0.1.0")

option(MDF_USE_PICOTOOL "Use picotool (needs a host compiler) to produce .uf2/.bin" OFF)
if (MDF_USE_PICOTOOL)
    pico_add_extra_outputs(moto_dynamics_fw)
else()
    # Minimal toolchain path: objcopy + a small Python script produce the flash image.
    set(MDF_OUT_DIR ${CMAKE_CURRENT_BINARY_DIR})
    add_custom_command(TARGET moto_dynamics_fw POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:moto_dynamics_fw> ${MDF_OUT_DIR}/moto-dynamics-fw.bin
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/make_uf2.py
                ${MDF_OUT_DIR}/moto-dynamics-fw.bin ${MDF_OUT_DIR}/moto-dynamics-fw.uf2
        BYPRODUCTS ${MDF_OUT_DIR}/moto-dynamics-fw.bin ${MDF_OUT_DIR}/moto-dynamics-fw.uf2
        COMMENT "Generating moto-dynamics-fw.bin and .uf2"
        VERBATIM)
endif()
