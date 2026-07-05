# Main component CMakeLists.txt
#
# All project source files are compiled as separate .cpp translation units.
# Arduino's app_main() (via CONFIG_AUTOSTART_ARDUINO) calls setup() and loop().

set(PROJECT_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/..")

idf_component_register(
    SRCS
        "main.cpp"
        "comm/uart_slave_c.c"
        "comm/button_handler.cpp"
        "amy_bridge.cpp"
        "sd_card_bridge.cpp"
        "es8388_driver.c"
        "es8388_bridge.cpp"
        "${PROJECT_ROOT}/main.cpp"
        # ── AMY synth engine (MIT, github.com/shorepine/amy) ──
        "amy/algorithms.c"
        "amy/amy.c"
        "amy/amy_midi.c"
        "amy/amy-message.c"
        "amy/amy-piano.c"
        "amy/api.c"
        "amy/custom.c"
        "amy/cv_trigger.c"
        "amy/delay.c"
        "amy/envelope.c"
        "amy/filters.c"
        "amy/i2s.c"
        "amy/instrument.c"
        "amy/interp_partials.c"
        "amy/log2_exp2.c"
        "amy/midi_mappings.c"
        "amy/oscillators.c"
        "amy/parse.c"
        "amy/patches.c"
        "amy/pcm.c"
        "amy/sequencer.c"
        "amy/transfer.c"
    INCLUDE_DIRS
        "${PROJECT_ROOT}"
        "${PROJECT_ROOT}/config"
        "amy"
    LDFRAGMENTS
        "linker.lf"
    PRIV_REQUIRES arduino
)

# Define BOARD_HAS_PSRAM so the PSRAM code paths are enabled
target_compile_definitions(${COMPONENT_LIB} PRIVATE BOARD_HAS_PSRAM)