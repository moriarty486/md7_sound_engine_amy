# Main component CMakeLists.txt
#
# All project source files are compiled as separate .cpp translation units.
# Arduino's app_main() (via CONFIG_AUTOSTART_ARDUINO) calls setup() and loop().

set(PROJECT_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/..")

idf_component_register(
    SRCS
        "main.cpp"
        "uart_slave_c.c"
        "ml_synth_bridge.cpp"
        "sd_card_bridge.cpp"
        "wrap_sampler.cpp"
        "es8388_driver.c"
        "es8388_bridge.cpp"
        "${PROJECT_ROOT}/ml_synth_sampler_example.cpp"
        "${PROJECT_ROOT}/loaddata_examples.cpp"
        "${PROJECT_ROOT}/ml_inline.cpp"
        "${PROJECT_ROOT}/z_config.cpp"
        "${PROJECT_ROOT}/sf_to_sampler.cpp"
        "${PROJECT_ROOT}/wav_to_sampler.cpp"
        "${PROJECT_ROOT}/easySynth.cpp"
    INCLUDE_DIRS
        "${PROJECT_ROOT}"
        "${PROJECT_ROOT}/config"
    LDFRAGMENTS
        "linker.lf"
    PRIV_REQUIRES arduino ML_SynthTools
)

# Define BOARD_HAS_PSRAM so the PSRAM code paths are enabled
target_compile_definitions(${COMPONENT_LIB} PRIVATE BOARD_HAS_PSRAM)