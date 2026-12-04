# Zephyr application for moto-dynamics-fw (Seeed XIAO RP2350).
#
# Reuses the hardware-independent logic from the repository root
# (src/core, src/app and the I2C sensor/display drivers) and replaces the
# Pico SDK transport layer with Zephyr backends (zephyr/src/*).
#
# Build:  west build -b xiao_rp2350/rp2350a/m33_0 zephyr
# UART variant: add -- -DCONFIG_MDF_DOPPLER_SOURCE_UART=y

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(moto_dynamics_fw_zephyr)

set(MDF_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)

target_sources(app PRIVATE
  src/main.c
  src/i2c_bus_zephyr.c
  # shared, host-tested estimation core of the analog front end
  ${MDF_ROOT}/src/drivers/doppler_analog.c
  ${MDF_ROOT}/src/core/dsp.c
  ${MDF_ROOT}/src/core/filter.c
  ${MDF_ROOT}/src/app/dynamics.c
  ${MDF_ROOT}/src/app/radar_parser.c
  ${MDF_ROOT}/src/app/render.c
  ${MDF_ROOT}/src/app/speed_tracker.c
  ${MDF_ROOT}/src/drivers/font5x7.c
  ${MDF_ROOT}/src/drivers/lsm6ds3.c
  ${MDF_ROOT}/src/drivers/ssd1306.c
)

# The Pico SDK shims (zephyr/include/hardware/*) must be found before
# anything else for the "hardware/i2c.h" includes of the shared code.
target_include_directories(app PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${MDF_ROOT}/config
  ${MDF_ROOT}/src
)

target_compile_definitions(app PRIVATE MDF_ZEPHYR_PORT)

if(CONFIG_MDF_DOPPLER_SOURCE_UART)
  target_sources(app PRIVATE src/doppler_uart_zephyr.c)
  target_compile_definitions(app PRIVATE MDF_DOPPLER_SOURCE_UART)
else()
  target_sources(app PRIVATE src/doppler_analog_zephyr.c)
endif()
