# ML_SynthTools component wrapper for ESP-IDF
#
# This component wraps the ML_SynthTools and ML_SynthTools_Libraries Arduino
# libraries so they can be used in an ESP-IDF project.

set(ML_SYNTHTOOLS_PATH "/Users/steve/Documents/Arduino/libraries/ML_SynthTools")
set(ML_SYNTHTOOLS_LIB_PATH "/Users/steve/Documents/Arduino/libraries/ML_SynthTools_Libraries")

# Collect all .cpp source files from ML_SynthTools/src
file(GLOB ML_SYNTHTOOLS_SRCS
    "${ML_SYNTHTOOLS_PATH}/src/*.cpp"
)

# Remove non-ESP32 sources that won't compile on ESP32-S3
list(FILTER ML_SYNTHTOOLS_SRCS EXCLUDE REGEX "RP2040_AudioPwm\\.cpp$")

idf_component_register(
    SRCS ${ML_SYNTHTOOLS_SRCS}
    INCLUDE_DIRS
        "${ML_SYNTHTOOLS_PATH}/src"
        "${ML_SYNTHTOOLS_LIB_PATH}/src"
    PRIV_REQUIRES arduino
)

# Link the precompiled ESP32-S3 library from ML_SynthTools_Libraries
target_link_libraries(${COMPONENT_LIB} PUBLIC
    "${ML_SYNTHTOOLS_LIB_PATH}/src/esp32s3/libML_SynthTools.a"
)
