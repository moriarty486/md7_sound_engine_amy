/*
 * main.cpp — MD-7 Synthesizer (Board C)
 * AMY synth engine + ES8388 codec + UART slave
 */

#include "config.h"
#include "main/comm/uart_slave_c.h"
#include "main/amy_bridge.h"
#include <Arduino.h>

const char shortName[] = "MD-7";

/* ─── PA (Power Amplifier) & Headphone Detect ───────────────────────── */
#define PA_ENABLE_PIN 42
#define HP_DETECT_PIN 41

static void pa_update_from_hp_detect(void) {
#if 0  /* disabled — always keep amp on */
    int hp_state = digitalRead(HP_DETECT_PIN);
    digitalWrite(PA_ENABLE_PIN, (hp_state == LOW) ? LOW : HIGH);
#endif
}

void pa_enable(void) {
    pinMode(PA_ENABLE_PIN, OUTPUT);
    pinMode(HP_DETECT_PIN, INPUT_PULLUP);
    digitalWrite(PA_ENABLE_PIN, HIGH);   /* active-high: HIGH = speakers ON */
    Serial.printf("PA ON\n");
}

/* ─── Core 0 (idle — available for WAV streaming) ─────────────────── */
static TaskHandle_t s_core0_task;

static void core0_loop(void *param) {
    while (1) { delay(100); yield(); }
}

/* ─── setup ────────────────────────────────────────────────────────── */
void setup(void) {
    Serial.begin(SERIAL_BAUDRATE);
    delay(500);

    pa_enable();

#ifdef ESP32
    /* Pre-allocate PSRAM */
    if (ESP.getFreePsram() > 0) {
        uint32_t bytes = ESP.getFreePsram();
        ps_calloc(bytes, 1);
        Serial.printf("PSRAM: %" PRIu32 " bytes\n", bytes);
    }
#endif

    es8388_init_i2c();
    amy_bridge_init();
    uart_slave_c_init();

    xTaskCreatePinnedToCore(core0_loop, "core0", 4096, NULL, 1, &s_core0_task, 0);

    Serial.printf("MD-7 ready\n");
}

/* ─── loop ─────────────────────────────────────────────────────────── */
void loop(void) {
    amy_bridge_update();//hi
}
