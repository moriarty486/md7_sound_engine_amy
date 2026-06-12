# The following lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.16)

set(EXTRA_COMPONENT_DIRS
    ${CMAKE_CURRENT_SOURCE_DIR}/components
)

# ESP32-S3 USB Serial/JTAG: make Arduino "Serial" use the USB port
# ARDUINO_USB_MODE=1        -> hardware USB Serial/JTAG (not TinyUSB)
# ARDUINO_USB_CDC_ON_BOOT=1 -> "Serial" object maps to USB Serial/JTAG
add_compile_definitions(
    ARDUINO_USB_MODE=1
    ARDUINO_USB_CDC_ON_BOOT=1
)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(ml_synth_sampler_example)
