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
