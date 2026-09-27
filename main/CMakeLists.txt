# Main component CMakeLists.txt — Pure ESP-IDF project (no Arduino)

idf_component_register(
    SRCS
        "main.cpp"
        "comm/uart_slave_c.c"
        "amy_bridge.cpp"
        "sd_card_bridge.cpp"
        "load_info.c"
        "mic_recorder.c"
        "bt_antenna_test.cpp"
        "usb_audio_host.c"
        "usb_headset_hid.c"
        "es8388_driver.c"
        "es8388_bridge.cpp"
        # AMY synth engine (MIT, github.com/shorepine/amy)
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
        "."
        ".."
        "../config"
        "amy"
        "comm"
    REQUIRES
        nvs_flash
        esp_timer
        hal
        bt
        usb
        usb_host_uac
        usb_host_hid
        esp_ringbuf
        driver
        esp_adc
        fatfs
        sdmmc
        vfs
        json
)

# C++ is stricter about int→enum conversion than C; the pin_config_c.h
# uses bare integers for GPIO pins. Suppress this for compatibility.
target_compile_options(${COMPONENT_LIB} PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:-fpermissive>
    -Wno-error=format-truncation
)
