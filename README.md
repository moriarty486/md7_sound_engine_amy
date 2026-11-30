<h1 align="center">ml_synth_sampler_example</h1>
<h3 align="center"Arduino synthesizer sampler with loader for wav and sf2 soundfont files</h3>  
<p align="center"> 
  <img src="img/splash.jpg" alt="project picture" width="480px" height="270px"><br>
  <a href="https://youtu.be/G6Go3KIiWPE">link to the video ESP32</a>
</p>

## SD card filesystems

The SD card is mounted through ESP-IDF's FatFs (VFS). FAT12/16/32 and exFAT
volumes are supported, with either a superfloppy layout or an MBR/GPT partition
table — so cards formatted by macOS (`diskutil eraseDisk ExFAT ...`, GPT by
default) and Windows both work.

exFAT and GPT are not exposed as `sdkconfig` options in ESP-IDF v5.5.3, so two
lines of the installed IDF must be patched:

    esp-idf/components/fatfs/src/ffconf.h
        #define FF_FS_EXFAT   1     (was 0 — exFAT volumes)
        #define FF_LBA64      1     (was 0 — GPT partition tables)

Both are wrapped in `#ifndef`, so a project that does not want them can pin
them back from its top-level `CMakeLists.txt`:

    idf_build_set_property(COMPILE_OPTIONS "-DFF_FS_EXFAT=0" APPEND)
    idf_build_set_property(COMPILE_OPTIONS "-DFF_LBA64=0" APPEND)

(`lvgl_test`, Board A, does exactly that: it never mounts a filesystem itself
and keeps long-filename support off, which exFAT code requires.)

`main/CMakeLists.txt` warns at configure time if either is still 0. Without
them the mount fails with `failed to mount card (13)` (FR_NO_FILESYSTEM) and
`SD_BRIDGE` dumps the card's boot sectors to the console to show why.

## USB speaker mode

Board A Settings includes `USB-Audio`. Select it with M0 and press the C# key
to toggle the persisted Board C USB role. Board C reboots after each change.

- `OFF`: GPIO19/20 remain the normal USB programming/device port.
- `ON`: GPIO19/20 run as a USB Audio Class 1.0 host for a self-powered speaker.
- Supported stream: 48 kHz, 16-bit, stereo PCM.
- While USB is streaming, the Mode Nav M1 volume control shows `USB` and
  adjusts a separately persisted USB-speaker volume for each synth mode.
- USB is the sole paced output while streaming; local ES8388 I2S resumes when
  USB audio is not active.

No switched VBUS output is controlled by this firmware. The speaker must be
self-powered, but some USB devices still require 5 V on their VBUS pin as an
attach/reference signal. To return to programming mode, toggle `USB-Audio` off
from Board A, then reconnect the programming computer after Board C reboots.

## MIDI / USB Out

Board A's `MIDI / USB` page drives three modules on Board C:

- `ble_midi.c` — BLE-MIDI (service 03B80E5A-EDE8-4B33-A751-6CE34EC4C700) and a
  BLE HID mouse (0x1812) in one GATTS app. Advertising is connectable and
  carries both UUIDs plus the mouse appearance, so a MIDI host and a PC can
  both find the board. Bluedroid accepts **one primary service per attribute
  table**, so MIDI and HID are registered as two tables (inst ids 0/1); the
  tables are created at boot and advertising starts once a transport is
  enabled (the `bt_antenna_test` beacon is suspended meanwhile).
- `usb_midi_dev.c` — a class-compliant composite USB device (MIDI + HID mouse)
  built with `espressif/esp_tinyusb` v3. It supplies its own device/configuration
  descriptors (`TUD_MIDI_DESCRIPTOR` + `TUD_HID_DESCRIPTOR`, device class
  MISC/IAD) and requires `CONFIG_TINYUSB_MIDI_COUNT=1` and
  `CONFIG_TINYUSB_HID_COUNT=1` in sdkconfig.
- `midi_out.c` — the fan-out. `amy_bridge_note_on()/note_off()` call it, so
  every note the engine plays (keys, sequencer, drums via the note path) leaves
  the board over whichever transports are enabled. Each note also mirrors a CC 1
  (Modulation) with its velocity. `midi_out_hid_scroll()/hid_move()` feed the
  knob-as-trackpad feature.

### USB OTG is exclusive

The ESP32-S3 has one OTG peripheral. `midi_out_usb_requested()` decides at boot
whether `usb_audio_host_start()` (UAC microphone, host mode) runs or the MIDI
device stack is installed. Enabling USB MIDI/HID from Board A persists the role,
disables the audio host and reboots Board C; disabling reboots back. BLE works
in either role.

UART commands (see `md7_protocol.h` in the shared `md7_protocol` component): `CMD_MIDI_CFG` (flags +
channel), `CMD_MIDI_CC`, `CMD_MIDI_HID` (knob motion), `CMD_MIDI_STATUS_REQ`
and `CMD_MIDI_STATUS` (transport state, note counter, BLE bring-up stage and
last error — the `stage`/`err` pair is what makes BLE problems visible on
hardware whose own console is unavailable).

## DJ WAV decks

Board C exposes two independent file-backed AMY PCM decks to Board A. Files are
streamed from the SD card instead of being copied fully into RAM. Supported deck
files are RIFF/WAVE, uncompressed PCM, 16-bit, mono or stereo; AMY resamples the
source rate to the 48 kHz output rate. DJ files must be in the SD-card root
directory. Stereo files are currently mixed to center by each deck before the
crossfader.

Deck A and B use independent file handles and presets. Crossfader gain follows
an equal-power curve, master level is applied before the shared AMY output, and
EQ tilt spans approximately -9 dB to +9 dB. Pause/resume retains each source
frame. Signed platter scrub requests are converted using the WAV sample rate and
a 33 1/3 RPM record model, then consumed inside AMY's render task to avoid
concurrent `fseek`/`fread`. PONG status includes active-deck bits plus current and
total source frames for progress display and end-of-file motor release.



The required library can be found here: https://github.com/marcel-licence/ML_SynthTools
Version 1.2.0 will be required (will be released soon)

Supported versions of board library
---
This project is an example supporting the following platforms:
- ESP32, RP2040: for more details look <a href="doc/board_info.md">here</a>


I would recommend to take a look at the loaddata_examples.ino
Here you would find different possibilities to load data into the sampler:
- single wav file to preset (all keys used for playback of the same sample with different pitch)
- wav files to different keys (each key can playback another sample)
- folder to different keys (wav files contained in a folder mapped to different keys)
- folder to presets (each file found in a folder will be used as a new sound)
- samples from soundfont (ignoring the rest within the soundfont the samples only will be loaded)
- instruments from soundfont (this allows to get key mapping: notes and velocity)
- load complete soundfont (the sample data will be copied completely and loading the properties)

Some features of soundfonts are not supported (like modulators etc.)

More information will be available in future

## download & compile
### Step 1: Download and Install ML_SynthTools and ML_SynthTools_Lib
- Navigate to the **ML_SynthTools** GitHub repository: [ML_SynthTools](https://github.com/marcel-licence/ML_SynthTools)
  and follow the instructions
- Navigate to the **ML_SynthTools_Lib** GitHub repository: [ML_SynthTools_Lib](https://github.com/marcel-licence/ML_SynthTools_Lib)
  and follow the instructions
### Step 2: Download the Arduino project
- Navigate to the **ml_synth_sampler_example** GitHub repository: [ml_synth_sampler_example]([https://github.com/marcel-licence/ML_SynthTools](https://github.com/marcel-licence/ml_synth_sampler_example).
- Click the green **Code** button and select **Download ZIP**.
- Extract the contents of the zip-archive to a directory of your choice
### Step 3: Open the project
- locate **ml_synth_sampler_example.ino** in your project folder and open it within the Arduino IDE
### Step 4: Choose your configuration
- This project might be compatible for different configurations. You could choose the ESP32 in your board manager as an example. Compatible and tested configurations are listed here: [board_info](doc/board_info.md)
### Step 5: Run the compilation
- You can run the compiler
### Step 6: Upload the firmware
- Finally, you can upload the firmware
### Step 7: Check your hardware configuration
- It is higly recommended to open the serial monitor. It displays some pin settings for different components like the audio codec and other used pins
