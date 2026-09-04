cmake_minimum_required(VERSION 3.13)

# Pull in the Pico SDK (must be before project()).
include(pico_sdk_import.cmake)

project(rp2040_bldc_speed_controller C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_executable(bldc_speed_controller
    src/main.c
    src/pid.c
    src/commutation.c
    src/pwm_drive.c
    src/hall.c
    src/uart_log.c
    src/safety.c
)

target_include_directories(bldc_speed_controller PRIVATE src)

target_link_libraries(bldc_speed_controller
    pico_stdlib
    pico_multicore
    hardware_pwm
    hardware_gpio
    hardware_timer
    hardware_uart
    hardware_clocks
)

# Telemetry uses the hardware UART directly; keep stdio on USB for the
# '?' status command and debug prints.
pico_enable_stdio_usb(bldc_speed_controller 1)
pico_enable_stdio_uart(bldc_speed_controller 0)

pico_add_extra_outputs(bldc_speed_controller)  # .uf2 / .hex / .bin / .map / .dis

# Treat firmware warnings as errors in CI-style builds.
target_compile_options(bldc_speed_controller PRIVATE
    -Wall -Wextra -Wno-unused-parameter
)
