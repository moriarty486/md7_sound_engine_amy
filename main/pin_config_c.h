/*
 * pin_config_c.h — Board C Audio Engine Pin Definitions
 * Project: ml_synth_sampler_example (ESP32-S3)
 *
 * All pin assignments verified against schematic and locked.
 * DO NOT modify without hardware design review.
 */
#pragma once

/* ── SD Card (SPI Mode) ─────────────────────────── */
#define PIN_SD_MISO           4
#define PIN_SD_DAT1           5
#define PIN_SD_DAT2           6
#define PIN_SD_CS             9   /* SD_DAT3 */
#define PIN_SD_CLK            15
#define PIN_SD_MOSI           7   /* SD_CMD */
#define PIN_SD_DET            8   /* Card detect switch */

/* ── ES8388 Audio Codec (I²S + I²C) ─────────────── */
#define PIN_I2S_DIN           10
#define PIN_I2S_BCLK          11
#define PIN_I2S_LRCK          12
#define PIN_I2S_DOUT          13
#define PIN_I2S_MCLK          14
#define PIN_ES8388_SDA        21
#define PIN_ES8388_SCL        47

/* ── Amplifier & Headphone ──────────────────────── */
#define PIN_AMP_EN            42
#define PIN_HP_DET            41

/* ── Extra Buttons (active-low) ─────────────────── */
#define PIN_BTN_C_HIGH        16
#define PIN_BTN_FN            17
#define PIN_BTN_AUX1          18
#define PIN_BTN_AUX3          48
#define PIN_BTN_AUX2          40

/* ── Shared I²C Bus ─────────────────────────────── */
#define PIN_I2C_SDA           39
#define PIN_I2C_SCL           38

/* ── USB (MIDI + Digital Audio) ─────────────────── */
#define PIN_USB_DM            19
#define PIN_USB_DP            20