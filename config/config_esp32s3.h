/*
 * Copyright (c) 2026 Marcel Licence
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/**
 * @file config_esp32s3.h
 * @author Steve
 *
 * @brief Configuration for ESP32-S3
 */

#if (defined ESP32) && (defined ARDUINO_ESP32S3_DEV)

#define MEMORY_FROM_HEAP

/* Board selection - activate the one matching your hardware */
// #define BOARD_ML_V1
// #define BOARD_ML_SYNTH_V2
// #define BOARD_ESP32_AUDIO_KIT_AC101
#define BOARD_ESP32_AUDIO_KIT_ES8388
// #define BOARD_ESP32_DOIT

#define LED_PIN     BLINK_LED_PIN

#define SAMPLE_HDR_CNT  256
#define SAMPLE_SIZE_16BIT
#define MAX_DELAY_Q 12000
#define SAMPLER_STATIC_BUFFER_SIZE  512
#define SAMPLER_DYNAMIC_BUFFER_SIZE (1024 * 1024 * 4)  /* 4 MB for SF2 */
// #define REVERB_ENABLED
/* NOTE: REVERB_ENABLED requires recompiling ML_SynthTools.a with reverb support.
   Effects parameter UART commands are routed but act as no-ops until then. */

/*
 * include the board configuration
 * there you will find the most hardware depending pin settings
 */
// #include <ml_boards.h>  /* replaced by pin_config_c.h */

// #ifdef BOARD_ESP32_AUDIO_KIT_ES8388
/* ES8388 board specific settings are inherited from pin_config_c.h */
// #endif

/* SAMPLE_BUFFER_SIZE and SAMPLE_RATE are defined in config.h
 * which includes this file — avoid redefinition warnings */
#ifndef SAMPLE_BUFFER_SIZE
#define SAMPLE_BUFFER_SIZE  48
#endif
#ifndef SAMPLE_RATE
#define SAMPLE_RATE 48000
#endif

/* MIDI_VIA_USB_ENABLED activates MIDI via USB */
// #define MIDI_VIA_USB_ENABLED

#endif /* (defined ESP32) && (defined ARDUINO_ESP32S3_DEV) */
