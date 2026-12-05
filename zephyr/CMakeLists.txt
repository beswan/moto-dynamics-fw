# Zephyr C++20 application for moto-dynamics-fw (Seeed XIAO RP2350).
#
# Build:        west build -b xiao_rp2350/rp2350a/m33_0 zephyr
# UART variant: west build -b xiao_rp2350/rp2350a/m33_0 zephyr -- -DCONFIG_MDF_DOPPLER_SOURCE_UART=y

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(moto_dynamics_fw_zephyr LANGUAGES C CXX ASM)

set(MDF_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)

target_sources(app PRIVATE
  src/main.cpp
  src/firmware_runner.cpp
  src/zephyr_housekeeping.cpp
  src/zephyr_i2c_bus.cpp
  ${MDF_ROOT}/src/core/dsp.cpp
  ${MDF_ROOT}/src/core/filter.cpp
  ${MDF_ROOT}/src/app/control_coordinator.cpp
  ${MDF_ROOT}/src/app/dynamics.cpp
  ${MDF_ROOT}/src/app/font5x7.cpp
  ${MDF_ROOT}/src/app/imu_decimator.cpp
  ${MDF_ROOT}/src/app/radar_parser.cpp
  ${MDF_ROOT}/src/app/render.cpp
  ${MDF_ROOT}/src/app/speed_tracker.cpp
  ${MDF_ROOT}/src/app/telemetry.cpp
  ${MDF_ROOT}/src/drivers/lsm6ds3.cpp
  ${MDF_ROOT}/src/drivers/ssd1306.cpp
)

target_include_directories(app PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${MDF_ROOT}
  ${MDF_ROOT}/src
)

target_compile_options(app PRIVATE -Wall -Wextra -Werror)

if(CONFIG_MDF_DOPPLER_SOURCE_UART)
  target_sources(app PRIVATE src/zephyr_doppler_uart.cpp)
  target_compile_definitions(app PRIVATE MDF_DOPPLER_SOURCE_UART)
else()
  target_sources(app PRIVATE
    src/zephyr_doppler_analog.cpp
    ${MDF_ROOT}/src/drivers/analog_doppler_proc.cpp
  )
endif()
