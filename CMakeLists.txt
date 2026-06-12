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

# Wrap Sampler_NewSample/ClearAllSamples to bypass the hardcoded
# 239-sample limit.  Use C++ mangled names because sf_to_sampler.cpp
# calls these with C++ linkage (the header lacks extern "C").
target_link_options(${CMAKE_PROJECT_NAME}.elf PUBLIC
    -Wl,--wrap=_Z17Sampler_NewSamplev
    -Wl,--wrap=_Z23Sampler_ClearAllSamplesv)
