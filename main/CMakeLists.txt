# Main component CMakeLists.txt — Pure ESP-IDF project (no Arduino)

idf_component_register(
    SRCS
        "main.cpp"
        "comm/uart_slave_c.c"
        "amy_bridge.cpp"
        "sd_card_bridge.cpp"
        "sd_card_detect.c"
        "sd_speed_loop.c"      # TEMPORARY bench tool (1 MB R/W speed loop)
        "outpwr_test.c"        # TEMPORARY speaker output-power test
        "raw_pwr_test.c"       # TEMPORARY RAW output-power test (AMY bypassed)
        "load_info.c"
        "patch_edits.c"        # the user's versions of factory patches
        "patch_live.c"         # takes a patch from the host in pieces
        "patch_text.c"         # checks their text (host-tested: test/host)
        "mic_recorder.c"
        "bt_antenna_test.cpp"
        "usb_audio_host.c"
        "usb_headset_hid.c"
        "usb_midi_dev.c"       # USB MIDI + HID device (composite)
        "usb_update_mode.c"    # release the Data port for the firmware updater
        "ble_midi.c"           # BLE-MIDI + BLE-HID GATT services
        "midi_out.c"           # MIDI/HID fan-out + persisted role
        "midi_clock.c"         # MIDI clock and transport rules (host-tested)
        "midi_clock_esp.c"     # their glue: AMY sequencer, UART, output task
        "midi_in.c"            # MIDI input from USB/BLE → Board A
        "midi_in_parse.c"      # MIDI byte parsing (host-tested: test/host)
        "part_mix.c"           # CC7/CC11/CC10 → gain and pan (host-tested)
        "md7_sysex.c"          # MD-7 SysEx protocol (host-tested: test/host)
        "md7_card.c"           # its SD card commands (host-tested: test/host)
        "md7_card_esp.c"       # their FatFs, SHA and sync hooks
        "md7_tunnel.c"         # SysEx requests for Board A (host-tested)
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
        esp_tinyusb
        usb_host_uac
        usb_host_hid
        esp_ringbuf
        driver
        esp_adc
        fatfs
        sdmmc
        vfs
        json
        mbedtls
        md7_protocol
)

# ── exFAT + GPT support in FatFs ─────────────────────────────────────
# ESP-IDF hardcodes FF_FS_EXFAT/FF_LBA64 in components/fatfs/src/ffconf.h
# with no Kconfig option, so they are enabled by patching the IDF install
# (see README "SD card filesystems").  Without them a card formatted exFAT
# (macOS' default for SD cards, usually GPT-partitioned) fails to mount
# with "failed to mount card (13)" — FR_NO_FILESYSTEM.  Warn instead of
# failing so a fresh IDF checkout can still be built and used with FAT32.
file(READ "${idf_path}/components/fatfs/src/ffconf.h" _fatfs_ffconf)
foreach(_opt FF_FS_EXFAT FF_LBA64)
    if(_fatfs_ffconf MATCHES "#define[ \t]+${_opt}[ \t]+0")
        message(WARNING
            "${_opt} is 0 in ${idf_path}/components/fatfs/src/ffconf.h — "
            "exFAT/GPT SD cards will fail to mount (FR_NO_FILESYSTEM). "
            "Set it to 1 to match this project's configuration.")
    endif()
endforeach()
# ff.c's exFAT paths use FF_USE_LABEL as a runtime value, so an unset
# CONFIG_FATFS_USE_LABEL does not compile — a hard error, not a warning.
if(_fatfs_ffconf MATCHES "#define[ \t]+FF_FS_EXFAT[ \t]+1" AND
   NOT CONFIG_FATFS_USE_LABEL)
    message(FATAL_ERROR
        "FF_FS_EXFAT=1 but CONFIG_FATFS_USE_LABEL is not set: ff.c will not "
        "compile. Run 'idf.py menuconfig' → Component config → FAT Filesystem "
        "→ Use FATFS volume label, or add CONFIG_FATFS_USE_LABEL=y to "
        "sdkconfig (it is already in sdkconfig.defaults).")
endif()

# C++ is stricter about int→enum conversion than C; the pin_config_c.h
# uses bare integers for GPIO pins. Suppress this for compatibility.
target_compile_options(${COMPONENT_LIB} PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:-fpermissive>
    -Wno-error=format-truncation
)
