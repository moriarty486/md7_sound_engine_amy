/*
 * main.cpp — MD-7 Synthesizer Board C (Pure ESP-IDF)
 * AMY synth engine + ES8388 codec + UART slave
 */

#include "config.h"
#include "comm/uart_slave_c.h"
#include "amy_bridge.h"
#include "fw_version.h"
#include "pin_config_c.h"
#include "sd_card_bridge.h"
#include "sd_card_detect.h"
#include "outpwr_test.h"     /* TEMPORARY speaker output-power test */
#include "raw_pwr_test.h"    /* TEMPORARY RAW output-power test */
#include "load_info.h"
#include "patch_edits.h"
#include "mic_recorder.h"
#include "es8388_driver.h"
#include "bt_antenna_test.h"
#include "usb_audio_host.h"
#include "usb_update_mode.h"
#include "midi_out.h"
#include "midi_clock_esp.h"
#include "midi_in.h"

#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "nvs_flash.h"

/* amy_update_handle is needed by AMY's multithreaded I2S renderer to
 * notify app_main() when audio blocks are ready. In Arduino this is set
 * automatically; in pure ESP-IDF we must set it explicitly. */
extern TaskHandle_t amy_update_handle;

static const char *TAG = "MAIN";

/* ─── Firmware updater handshake ─────────────────────────────────────
 * The website sends "md7id? <token>" on the USB console and waits for
 * "MD7ID:C:<version>:<token>"; Board A answers the same command with "A".
 * The token lets the page ignore stale log lines and earlier replies.
 * The console is offline while USB-audio host or USB-MIDI owns the OTG;
 * the updater falls back to the flash application descriptor there. */
static void updater_identify_task(void *param)
{
    (void)param;
    char line[48];
    size_t n = 0;
    bool swallow_lf = false;

    for (;;) {
        char c;
        if (read(STDIN_FILENO, &c, 1) != 1) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        if (c == '\n' && swallow_lf) {
            swallow_lf = false;
            continue;
        }
        swallow_lf = false;
        if (c == '\r' || c == '\n') {
            swallow_lf = (c == '\r');
            line[n] = '\0';
            if (strncmp(line, "md7id?", 6) == 0) {
                char token[17] = "";
                bool valid = false;
                if (line[6] == '\0') {
                    valid = true;
                } else if (line[6] == ' ') {
                    const char *arg = line + 7;
                    size_t len = strlen(arg);
                    if (len > 0 && len < sizeof(token)) {
                        bool ok = true;
                        for (size_t i = 0; i < len; i++) {
                            const char ch = arg[i];
                            if (!((ch >= '0' && ch <= '9') ||
                                  (ch >= 'A' && ch <= 'Z') ||
                                  (ch >= 'a' && ch <= 'z') ||
                                  ch == '-' || ch == '_')) {
                                ok = false;
                                break;
                            }
                        }
                        if (ok) {
                            memcpy(token, arg, len + 1);
                            valid = true;
                        }
                    }
                }
                if (valid) {
                    if (token[0] != '\0') {
                        ESP_LOGI(TAG, "MD7ID:C:%s:%s", FW_VERSION_STRING, token);
                    } else {
                        ESP_LOGI(TAG, "MD7ID:C:%s", FW_VERSION_STRING);
                    }
                }
            }
            n = 0;
            continue;
        }
        if (n < sizeof(line) - 1) {
            line[n++] = c;
        }
    }
}

/* ─── Prepare codec power with the Class-D amplifiers held off ─────── */
static void audio_power_prepare(void) {
    gpio_set_direction(PIN_AMP_EN, GPIO_MODE_OUTPUT);
    gpio_set_direction(PIN_AVDD_EN, GPIO_MODE_OUTPUT);
    gpio_set_direction(PIN_HP_DET, GPIO_MODE_INPUT);
    gpio_set_pull_mode(PIN_HP_DET, GPIO_PULLUP_ONLY);
    gpio_set_level(PIN_AMP_EN, 0);
    gpio_set_level(PIN_AVDD_EN, 1);
    vTaskDelay(pdMS_TO_TICKS(20));
}

/* ─── Headphone detect task: report to Board A on change + 1s heartbeat ──
 *  The speaker amp (PIN_AMP_EN) follows the jack state inside
 *  es8388_set_headphone_active() — including the Dual Out setting, which
 *  keeps it enabled while headphones are plugged.
 *  PIN_HP_DET is analog (GPIO2 = ADC1_CH1): voltage < 3.0 V means plugged. */
static void hp_detect_task(void *param) {
    adc_oneshot_unit_handle_t adc_unit = NULL;
    adc_cali_handle_t cali = NULL;

    const adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    const adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_11,
        .bitwidth = ADC_BITWIDTH_12,
    };
    if (adc_oneshot_new_unit(&unit_cfg, &adc_unit) != ESP_OK ||
        adc_oneshot_config_channel(adc_unit, ADC_CHANNEL_1, &chan_cfg) != ESP_OK) {
        ESP_LOGE(TAG, "HP detect ADC unavailable");
        vTaskDelete(NULL);
        return;
    }

    /* Float the pad so the internal pull-up cannot shift the measured voltage. */
    gpio_set_pull_mode(PIN_HP_DET, GPIO_FLOATING);

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    const adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id = ADC_UNIT_1,
        .chan = ADC_CHANNEL_1,
        .atten = ADC_ATTEN_DB_11,
        .bitwidth = ADC_BITWIDTH_12,
    };
    adc_cali_create_scheme_curve_fitting(&cali_cfg, &cali);
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    const adc_cali_line_fitting_config_t cali_cfg = {
        .unit_id = ADC_UNIT_1,
        .chan = ADC_CHANNEL_1,
        .atten = ADC_ATTEN_DB_11,
        .bitwidth = ADC_BITWIDTH_12,
    };
    adc_cali_create_scheme_line_fitting(&cali_cfg, &cali);
#endif

    auto hp_voltage_mv = [&]() -> int {
        int raw = 0;
        if (adc_oneshot_read(adc_unit, ADC_CHANNEL_1, &raw) != ESP_OK) return 0;
        if (cali) {
            int mv = 0;
            if (adc_cali_raw_to_voltage(cali, raw, &mv) == ESP_OK) return mv;
        }
        /* 11 dB attenuation: ~3100 mV full scale across the 12-bit range. */
        return raw * 3100 / 4096;
    };

    bool last_plugged = hp_voltage_mv() < 3000;
    /* Apply the detected state NOW: the codec path select, amp enable and
     * Board A report must reflect reality even when no plug transition
     * has occurred yet.  (Previously only the boot-time DIGITAL read of
     * this analog pin set the state, and the change-only task could then
     * never correct it — the HP volume path stayed inactive while A was
     * told headphones were plugged, so nav volume did nothing.) */
    es8388_dual_out_init();   /* persisted setting, before the first gate */
    es8388_set_headphone_active(last_plugged);
    uart_slave_c_send_hp_status(last_plugged ? 1 : 0);
    uint32_t last_sent_ms = (uint32_t)(esp_timer_get_time() / 1000);
    while (1) {
        bool plugged = hp_voltage_mv() < 3000;  /* <3.0 V = plugged in */
        uint32_t now_ms = esp_timer_get_time() / 1000;
        if (plugged != last_plugged) {
            last_plugged = plugged;
            last_sent_ms = now_ms;
            es8388_set_headphone_active(plugged);
            ESP_LOGI(TAG, "HP %s → amp %s", plugged ? "plugged" : "unplugged",
                     (plugged && !es8388_get_dual_out()) ? "OFF" : "ON");
            uart_slave_c_send_hp_status(plugged ? 1 : 0);
        } else if ((now_ms - last_sent_ms) >= 1000) {
            last_sent_ms = now_ms;
            uart_slave_c_send_hp_status(plugged ? 1 : 0);
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

static void beat_report_task(void *param)
{
    (void)param;
    for (;;) {
        uint8_t beat_step, beat_total;
        if (amy_bridge_beat_poll(&beat_step, &beat_total)) {
            uart_slave_c_send_beat(beat_step, beat_total);
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

/* ─── app_main ─────────────────────────────────────────────────────── */
extern "C" void app_main(void)
{
    esp_err_t nvs_ret = nvs_flash_init();
    if (nvs_ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs_ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_ret);

    /* Read the updater's update-mode flag (and drop it after a power-on). */
    usb_update_mode_init();

    /* Set the USB-C Data port 5V enable as soon as the persisted USB role is
     * known: HIGH for the USB-audio host, LOW for the USB-MIDI device role.
     * A connected USB audio device is then powered and settled through the
     * startup delay and peripheral init, before usb_host_install() runs. */
    usb_audio_host_power_prepare();

    /* ── Startup delay: let USB serial enumerate and power rails settle ── */
    vTaskDelay(pdMS_TO_TICKS(500));

    audio_power_prepare();

    /* AMY's multithreaded I2S renderer needs the current task handle
     * to notify us when audio blocks are ready. In Arduino this is set
     * automatically; in pure ESP-IDF we set it explicitly. */
    amy_update_handle = xTaskGetCurrentTaskHandle();

    /* ── Init peripherals ──
     *  es8388_init_i2c() also programs the speaker protection ceiling:
     *  DACCONTROL26/27 (LOUT2/ROUT2) = 0x13 (-11 dB).  DO NOT RAISE THAT
     *  VALUE — OUT2 is the last gain stage before the NS4150C and the
     *  8 ohm / 1 W speaker; anything above 0x13 overheats the voice coil.
     *  See the warning block in amy_bridge.cpp (es8388_init_i2c). */
    es8388_init_i2c();
    /* PIN_HP_DET is an ANALOG line (GPIO2 = ADC1_CH1): do NOT read it
     * digitally here — a bogus value would latch the wrong headphone-
     * active state that the change-only detect task never corrects.
     * hp_detect_task applies the real (ADC) state when it starts. */
    gpio_set_level(PIN_AMP_EN, 0);   /* amp silent until the detect task runs */
    patch_edits_init();     /* AMY asks for edits as soon as it loads a patch */
    amy_bridge_init();      /* allocates PSRAM for I2S DMA / audio buffers */
    uart_slave_c_init();
    bt_antenna_test_init(); /* low-duty broadcast only; no scan/poll task */
    /* The OTG is a single peripheral: either the audio host (USB mic) or the
     * MIDI + HID device owns it.  The audio role wins if both are stored
     * (enabling USB audio clears USB-MIDI in usb_audio_host_set_enabled; this
     * also resolves a board left with both by an older build).
     *
     * While Settings → Firmware is open (CMD_USB_UPDATE_MODE from Board A)
     * neither role starts: the OTG stays free so the Data port enumerates as
     * the USB-Serial-JTAG console the web updater flashes.  The saved roles
     * are untouched and return on the next boot once the flag is cleared. */
    const bool update_mode = usb_update_mode_active();
    if (update_mode) {
        ESP_LOGW(TAG, "USB update mode: OTG roles parked, console on Data port");
    } else if (usb_audio_host_is_enabled()) {
        midi_out_usb_role_clear();
        esp_err_t usb_ret = usb_audio_host_start();
        if (usb_ret != ESP_OK) {
            ESP_LOGE(TAG, "USB audio host unavailable: %s",
                     esp_err_to_name(usb_ret));
        }
    } else if (!midi_out_usb_requested()) {
        esp_err_t usb_ret = usb_audio_host_start();
        if (usb_ret != ESP_OK) {
            ESP_LOGE(TAG, "USB audio host unavailable: %s",
                     esp_err_to_name(usb_ret));
        }
    }
    /* MIDI input first, so it is ready when the transports start. */
    midi_in_init();
    /* BLE-MIDI / BLE-HID services + (when enabled) the USB device stack. */
    midi_out_init();
    midi_clock_init();

    if (xTaskCreate(updater_identify_task, "updater_id", 3072, NULL, 2,
                    NULL) != pdPASS) {
        ESP_LOGW(TAG, "updater identify task failed to start");
    }

    /* ── Headphone plug detection → Board A ──
     *  Stack 4096: uart_slave_send_framed_response() builds a frame buffer
     *  plus a 256-byte hex dump on its stack — 2048 overflowed. */
    xTaskCreate(hp_detect_task, "hp_detect", 4096, NULL, 5, NULL);
    xTaskCreate(beat_report_task, "beat_report", 3072, NULL, 3, NULL);

    /* ── PSRAM pre-allocation: keep the excess out of the general heap ──
     * SD WAV streams need PSRAM headroom: every open file holds a 16 KB
     * stdio buffer plus a 32 KB (mono) / 64 KB (stereo) AMY stream window —
     * the window doubles as the reverse-scrub read-ahead chunk — so 17 banks
     * can take ~1.4 MB.  Leave 4 MB free for those buffers and hold on to the
     * remainder so unrelated allocations cannot splinter it. */
    #define PSRAM_KEEP_FREE_BYTES (4 * 1024 * 1024)
    size_t psram_free = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    size_t psram_sz = (psram_free > PSRAM_KEEP_FREE_BYTES)
                        ? psram_free - PSRAM_KEEP_FREE_BYTES : 0;
    if (psram_sz > 0) {
        void *ps = heap_caps_calloc(1, psram_sz, MALLOC_CAP_SPIRAM);
        if (ps) {
            printf("PSRAM: %u bytes reserved, %u left for audio buffers\n",
                   (unsigned)psram_sz,
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
        }
    }

    /* ── Restore the WAV banks from /sdcard/load_info.json ──
     * Runs after AMY + SD init and after the PSRAM reservation, so the
     * per-bank stream buffers land in the 4 MB margin.  Logs and skips
     * on failure — boot must never be blocked by a bad manifest. */
    load_info_restore();
    patch_edits_restore();
    /* Watch the socket's card-detect contact (GPIO8) from now on: a card
     * inserted or pulled out at runtime is mounted/unmounted and Board A's
     * SD browsers are told (CMD_SD_STATUS).  Started after the boot mount
     * and restore, which it mirrors on every later insert. */
    sd_card_detect_start();
    mic_recorder_init();   /* USB mic take recorder (ring + SD writer task) */

    printf("MD-7 ready\n");

    /* TEMPORARY: speaker output-power characterisation.  Starts ~6 s after
     * boot, runs ~45 s, then restores the app configuration; see
     * main/outpwr_test.c.  Disabled now that the OUT2 ceiling is set —
     * uncomment to re-measure. */
    //outpwr_test_start();

    /* TEMPORARY: RAW output-power test — writes its own sine straight to
     * I2S, so AMY's bus volume/limiter/FX are out of the measurement path.
     * Uncomment to run it (~6 s after boot): it holds a constant 0 dBFS tone
     * and OUT2 is driven from the console (Up/Down = +/-1 dB, x/r = stop/
     * resume, o<hex> = direct register, s = status).  It starts at the
     * 0x13 (-11 dB) ceiling and warns above it.  See main/raw_pwr_test.c. */
    //raw_pwr_test_start();

    /* AMY render/fill tasks run at the highest priority on cores 0/1.
     * Keep this notification/I2S pump immediately below them. */
    vTaskPrioritySet(NULL, configMAX_PRIORITIES - 2);

    /* ── Audio pump: amy_update and blocking I2S provide natural pacing ── */
    while (1) {
        amy_bridge_update();
    }
}
