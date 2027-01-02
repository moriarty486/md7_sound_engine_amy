#include "usb_audio_host.h"
#include "usb_headset_hid.h"
#include "midi_out.h"
#include "usb_update_mode.h"
#include "es8388_driver.h"
#include "pin_config_c.h"

#include <inttypes.h>
#include <stdatomic.h>
#include <string.h>
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/ringbuf.h"
#include "freertos/task.h"
#include "hal/usb_serial_jtag_ll.h"
#include "driver/gpio.h"
#include "nvs.h"
#include "usb/usb_host.h"
#include "usb/uac.h"
#include "usb/uac_host.h"
#include "soc/usb_dwc_struct.h"

static const char *TAG = "USB_AUDIO";

#define USB_AUDIO_NVS_NAMESPACE "system"
#define USB_AUDIO_NVS_KEY       "usb_audio"
#define USB_AUDIO_SAMPLE_RATE   48000U
#define USB_AUDIO_FALLBACK_RATE 44100U
#define USB_AUDIO_CHANNELS      2U
#define USB_AUDIO_BITS          16U
#define USB_AUDIO_SUBFRAME_SIZE 2U
#define USB_AUDIO_BLOCK_BYTES   1024U
/* Shared-output (Dual Audio Output) drops a block when this queue is full, so
 * 2 blocks (~10.7 ms) left no slack for USB scheduling jitter or the MP3
 * prefetch bursts and produced audible stutter.  4 blocks (~21 ms) keeps
 * enough internal RAM free for the MP3 decoder in USB-host mode. */
#define USB_AUDIO_QUEUE_DEPTH   4U
#define USB_AUDIO_EVENT_DEPTH   8U
#define USB_AUDIO_UAC_BUFFER    4096U
#define USB_AUDIO_UAC_THRESHOLD 1024U
#define USB_AUDIO_MIC_CHANNELS  1U
#define USB_AUDIO_MIC_BUFFER    8192U
#define USB_AUDIO_MIC_THRESHOLD 512U
#define USB_AUDIO_MIC_RING_SIZE 8192U

/* TEMP DIAGNOSTIC — full-duplex test. When 1, the USB speaker interface is
 * never opened: the AB13X runs capture-only, isolating whether simultaneous
 * playback+capture on this chip is what corrupts the mic stream to noise.
 * Set back to 0 after the experiment. */
#define USB_AUDIO_MIC_ONLY_TEST 0
#define USB_AUDIO_UAC_PRIO      (configMAX_PRIORITIES - 1)
#define USB_AUDIO_MANAGER_PRIO  (configMAX_PRIORITIES - 2)
#define USB_AUDIO_HOST_PRIO     (configMAX_PRIORITIES - 3)

enum {
    USB_AUDIO_STATUS_DISABLED = 0,
    USB_AUDIO_STATUS_WAITING = 1,
    USB_AUDIO_STATUS_STREAMING = 2,
    USB_AUDIO_STATUS_UNSUPPORTED = 3,
    USB_AUDIO_STATUS_INIT_ERROR = 4,
    USB_AUDIO_STATUS_OPEN_ERROR = 5,
    USB_AUDIO_STATUS_START_ERROR = 6,
    USB_AUDIO_STATUS_TRANSFER_ERROR = 7,
    USB_AUDIO_STATUS_WRITE_ERROR = 8,
    USB_AUDIO_STATUS_LOADING = 9,   /* device attached, stream starting */
};

typedef struct {
    uint16_t bytes;
    uint8_t data[USB_AUDIO_BLOCK_BYTES];
} usb_audio_block_t;

typedef struct {
    int64_t next_position;
    int16_t previous[USB_AUDIO_CHANNELS];
    bool has_previous;
} usb_audio_resampler_t;

typedef enum {
    USB_AUDIO_EVENT_DRIVER,
    USB_AUDIO_EVENT_DEVICE,
    USB_AUDIO_EVENT_VOLUME,
} usb_audio_event_group_t;

typedef struct {
    usb_audio_event_group_t group;
    union {
        struct {
            uint8_t addr;
            uint8_t iface_num;
            uac_host_driver_event_t event;
        } driver;
        struct {
            uac_host_device_handle_t handle;
            uac_host_device_event_t event;
        } device;
        uint8_t volume;
    };
} usb_audio_event_t;

static QueueHandle_t s_event_queue;
static QueueHandle_t s_pcm_queue;
static QueueSetHandle_t s_queue_set;
static uac_host_device_handle_t s_speaker;
static uac_host_device_handle_t s_microphone;
static RingbufHandle_t s_mic_ring;
static atomic_bool s_streaming;
static atomic_bool s_mic_streaming;
static atomic_bool s_mic_drain_pending;
static atomic_uchar s_mic_level;
static atomic_uchar s_mic_volume = 50;      /* 0-100 → UAC capture volume (FU) */
static atomic_uint s_diagnostics;
static atomic_uint s_mic_diag;
static atomic_uint s_mic_diag_prev;
static atomic_uint s_dropped_blocks;
static atomic_uchar s_volume = 100;
static atomic_uint s_stream_sample_rate = USB_AUDIO_SAMPLE_RATE;
static usb_audio_resampler_t s_resampler;

static void set_status(uint8_t status, esp_err_t error)
{
    uint32_t diagnostics = status | ((uint32_t)(uint16_t)error << 8);
    atomic_store_explicit(&s_diagnostics, diagnostics, memory_order_release);
}

static void set_error_status(uint8_t status, esp_err_t error)
{
    set_status(status, error);
}

/* Mic path diagnostics (same encoding as the main one): stage in the low
 * byte, esp_err_t in bits 8+. Reported to Board A via PONG so mic failures
 * stay visible while Board C's own USB console is offline in host mode.
 * The previous value is kept too, so a record that lives for less than one
 * heartbeat still shows up as "prev" on the next PONG. */
static void set_mic_status(uint8_t status, esp_err_t error)
{
    uint32_t diagnostics = status | ((uint32_t)(uint16_t)error << 8);
    atomic_store_explicit(&s_mic_diag_prev,
                          atomic_load_explicit(&s_mic_diag, memory_order_relaxed),
                          memory_order_relaxed);
    atomic_store_explicit(&s_mic_diag, diagnostics, memory_order_release);
}

static bool alt_supports_rate(const uac_host_dev_alt_param_t *alt,
                              uint32_t sample_rate)
{
    if (alt->sample_freq_type == 0) {
        return sample_rate >= alt->sample_freq_lower &&
               sample_rate <= alt->sample_freq_upper;
    }
    uint8_t count = alt->sample_freq_type;
    if (count > UAC_FREQ_NUM_MAX) count = UAC_FREQ_NUM_MAX;
    for (uint8_t i = 0; i < count; i++) {
        if (alt->sample_freq[i] == sample_rate) return true;
    }
    return false;
}

static void reset_resampler(void)
{
    memset(&s_resampler, 0, sizeof(s_resampler));
}

static int16_t interpolate_sample(int16_t first, int16_t second,
                                  uint32_t fraction, uint32_t denominator)
{
    int64_t value = (int64_t)first * (denominator - fraction) +
                    (int64_t)second * fraction;
    value += value >= 0 ? denominator / 2 : -(int64_t)(denominator / 2);
    return (int16_t)(value / denominator);
}

static size_t resample_48k_to_44k1(const int16_t *input, size_t input_frames,
                                   int16_t *output, size_t output_capacity)
{
    int64_t position = s_resampler.next_position;
    size_t output_frames = 0;

    while (output_frames < output_capacity) {
        const int16_t *first;
        const int16_t *second;
        uint32_t fraction;

        if (position < 0) {
            if (!s_resampler.has_previous) break;
            first = s_resampler.previous;
            second = input;
            fraction = (uint32_t)(position + USB_AUDIO_FALLBACK_RATE);
        } else {
            size_t frame = (size_t)(position / USB_AUDIO_FALLBACK_RATE);
            fraction = (uint32_t)(position % USB_AUDIO_FALLBACK_RATE);
            if (frame >= input_frames ||
                    (fraction != 0 && frame + 1 >= input_frames)) break;
            first = input + frame * USB_AUDIO_CHANNELS;
            second = fraction ? first + USB_AUDIO_CHANNELS : first;
        }

        for (size_t channel = 0; channel < USB_AUDIO_CHANNELS; channel++) {
            output[output_frames * USB_AUDIO_CHANNELS + channel] =
                interpolate_sample(first[channel], second[channel], fraction,
                                   USB_AUDIO_FALLBACK_RATE);
        }
        output_frames++;
        position += USB_AUDIO_SAMPLE_RATE;
    }

    s_resampler.next_position = position -
                                (int64_t)input_frames * USB_AUDIO_FALLBACK_RATE;
    for (size_t channel = 0; channel < USB_AUDIO_CHANNELS; channel++) {
        s_resampler.previous[channel] =
            input[(input_frames - 1) * USB_AUDIO_CHANNELS + channel];
    }
    s_resampler.has_previous = true;
    return output_frames;
}

static void uac_device_callback(uac_host_device_handle_t handle,
                                uac_host_device_event_t event, void *arg)
{
    (void)arg;
    if (event != UAC_HOST_DRIVER_EVENT_DISCONNECTED &&
        event != UAC_HOST_DEVICE_EVENT_TRANSFER_ERROR &&
        event != UAC_HOST_DEVICE_EVENT_RX_DONE) return;

    if (event == UAC_HOST_DEVICE_EVENT_RX_DONE &&
        atomic_exchange_explicit(&s_mic_drain_pending, true,
                                 memory_order_acq_rel)) return;

    usb_audio_event_t queued = {
        .group = USB_AUDIO_EVENT_DEVICE,
        .device = {
            .handle = handle,
            .event = event,
        },
    };
    BaseType_t sent = event == UAC_HOST_DRIVER_EVENT_DISCONNECTED
        ? xQueueSendToFront(s_event_queue, &queued, 0)
        : xQueueSend(s_event_queue, &queued, 0);
    if (sent != pdTRUE && event == UAC_HOST_DEVICE_EVENT_RX_DONE) {
        atomic_store_explicit(&s_mic_drain_pending, false,
                              memory_order_release);
    }
}

static void uac_driver_callback(uint8_t addr, uint8_t iface_num,
                                uac_host_driver_event_t event, void *arg)
{
    (void)arg;
    if (event != UAC_HOST_DRIVER_EVENT_TX_CONNECTED &&
        event != UAC_HOST_DRIVER_EVENT_RX_CONNECTED) return;

    usb_audio_event_t queued = {
        .group = USB_AUDIO_EVENT_DRIVER,
        .driver = {
            .addr = addr,
            .iface_num = iface_num,
            .event = event,
        },
    };
    xQueueSend(s_event_queue, &queued, 0);
}

/* Publish a mic start failure via the PONG diagnostics.  The mic diag is
 * only visible when a PONG happens to sample it, so each record is held
 * ~1.5 s (enough for the ~1 s status heartbeat) before the next change.
 * Layout: bits 0-8 = esp_err_t, 9-11 = stage, 12-15 = iface state.
 * A stage==3 (resume) failure also publishes a detail record whose state
 * nibble is 0xB: bits 9-11 = resume stage (1 clock, 2 alt0-reset, 3 alt
 * switch, 4 RX submit), bits 0-8 = the failing call's esp_err_t. */
static void mic_publish_start_failure(esp_err_t err, uint8_t stage,
                                      uint8_t state, bool pre_retry)
{
    uint16_t packed = (uint16_t)((err & 0x1FF) |
                                 ((uint16_t)(stage & 0x7) << 9) |
                                 ((uint16_t)(state & 0xF) << 12));
    if (pre_retry) packed |= 0x8000;
    set_mic_status(USB_AUDIO_STATUS_START_ERROR, packed);
    if (stage == 3) {
        vTaskDelay(pdMS_TO_TICKS(2500));
        uint16_t rerr = uac_host_get_last_resume_err();
        uint8_t rstage = uac_host_get_last_resume_stage();
        set_mic_status(USB_AUDIO_STATUS_START_ERROR,
                       (uint16_t)((rerr & 0x1FF) |
                                  ((uint16_t)(rstage & 0x7) << 9) |
                                  (0xB << 12)));
    }
    vTaskDelay(pdMS_TO_TICKS(2500));
}

static esp_err_t open_microphone(uint8_t addr, uint8_t iface_num)
{
    if (s_microphone != NULL) return ESP_ERR_INVALID_STATE;

    const uac_host_device_config_t device_config = {
        .addr = addr,
        .iface_num = iface_num,
        .buffer_size = USB_AUDIO_MIC_BUFFER,
        .buffer_threshold = USB_AUDIO_MIC_THRESHOLD,
        .callback = uac_device_callback,
        .callback_arg = NULL,
    };
    uac_host_device_handle_t handle = NULL;
    esp_err_t ret = uac_host_device_open(&device_config, &handle);
    if (ret != ESP_OK) {
        set_mic_status(USB_AUDIO_STATUS_OPEN_ERROR, ret);
        return ret;
    }

    uac_host_dev_info_t info;
    ret = uac_host_get_device_info(handle, &info);
    if (ret != ESP_OK) {
        set_mic_status(USB_AUDIO_STATUS_OPEN_ERROR, ret);
        goto fail;
    }

    uac_host_dev_alt_param_t selected = {0};
    bool found = false;
    for (uint8_t alt = 1; alt <= info.iface_alt_num; alt++) {
        uac_host_dev_alt_param_t candidate;
        if (uac_host_get_device_alt_param(handle, alt, &candidate) != ESP_OK) {
            continue;
        }
        if (candidate.format != UAC_TYPE_I_PCM ||
            candidate.channels != USB_AUDIO_MIC_CHANNELS ||
            candidate.bit_resolution != USB_AUDIO_BITS ||
            candidate.subframe_size != USB_AUDIO_SUBFRAME_SIZE) continue;

        if (alt_supports_rate(&candidate, USB_AUDIO_SAMPLE_RATE)) {
            selected = candidate;
            found = true;
            break;
        }
    }
    if (!found) {
        ret = ESP_ERR_NOT_SUPPORTED;
        set_mic_status(USB_AUDIO_STATUS_UNSUPPORTED, ret);
        goto fail;
    }

    const uac_host_stream_config_t stream_config = {
        .channels = selected.channels,
        .bit_resolution = selected.bit_resolution,
        .sample_freq = USB_AUDIO_SAMPLE_RATE,
        .flags = 0,
    };
    bool retried_stale = false;
    ret = uac_host_device_start(handle, &stream_config);
    if (ret == ESP_ERR_INVALID_STATE) {
        /* Publish attempt #1's failure first (bit 15 = pre-retry record). */
        mic_publish_start_failure(ret, uac_host_get_last_start_stage(),
                                  uac_host_device_get_iface_state(handle), true);
        ESP_LOGW(TAG, "Mic start: retry after stage %u",
                 (unsigned)uac_host_get_last_start_stage());
        esp_err_t close_ret = uac_host_device_close(handle);
        handle = NULL;
        if (close_ret != ESP_OK) {
            /* Stale entry survived the close (release blocked) — report
             * stage 7 and stop; a reopen would just revive the zombie. */
            mic_publish_start_failure(ret, 7, 0xF, false);
            return ret;
        }
        ret = uac_host_device_open(&device_config, &handle);
        if (ret == ESP_OK) {
            ret = uac_host_device_start(handle, &stream_config);
            retried_stale = (ret == ESP_OK);
        }
    }
    if (ret != ESP_OK) {
        mic_publish_start_failure(ret, uac_host_get_last_start_stage(),
                                  uac_host_device_get_iface_state(handle), false);
        goto fail;
    }

    esp_err_t mute_ret = uac_host_device_set_mute(handle, false);
    if (mute_ret != ESP_OK && mute_ret != ESP_ERR_NOT_SUPPORTED) {
        ESP_LOGW(TAG, "Mic unmute failed: %s", esp_err_to_name(mute_ret));
    }
    /* Restore the user's capture volume on the chip's feature unit. */
    esp_err_t mic_vol_ret = uac_host_device_set_volume(
        handle,
        (uint8_t)atomic_load_explicit(&s_mic_volume, memory_order_relaxed));
    if (mic_vol_ret != ESP_OK && mic_vol_ret != ESP_ERR_NOT_SUPPORTED) {
        ESP_LOGW(TAG, "Mic volume failed: %s", esp_err_to_name(mic_vol_ret));
    }

    s_microphone = handle;
    atomic_store_explicit(&s_mic_level, 0, memory_order_relaxed);
    atomic_store_explicit(&s_mic_streaming, true, memory_order_release);
    /* Breadcrumbs for Board A's "Board C MIC: streaming (2), err=0xXXXX":
     *   0xBEEF = stale-handle retry succeeded
     *   0xBADD = chip has no UAC capture volume (SET_CUR refused) — the
     *            IN VOL knob would be a no-op on this device */
    esp_err_t oc = retried_stale ? (esp_err_t)0xBEEF : ESP_OK;
    if (!retried_stale && mic_vol_ret == ESP_ERR_NOT_SUPPORTED) {
        oc = (esp_err_t)0xBADD;
    }
    set_mic_status(USB_AUDIO_STATUS_STREAMING, oc);
    ESP_LOGI(TAG, "USB microphone active: %uHz 16-bit mono",
             USB_AUDIO_SAMPLE_RATE);
    return ESP_OK;

fail:
    uac_host_device_close(handle);
    return ret;
}

static esp_err_t open_speaker(uint8_t addr, uint8_t iface_num)
{
    if (s_speaker != NULL) return ESP_ERR_INVALID_STATE;

    const uac_host_device_config_t device_config = {
        .addr = addr,
        .iface_num = iface_num,
        .buffer_size = USB_AUDIO_UAC_BUFFER,
        .buffer_threshold = USB_AUDIO_UAC_THRESHOLD,
        .callback = uac_device_callback,
        .callback_arg = NULL,
    };
    uac_host_device_handle_t handle = NULL;
    esp_err_t ret = uac_host_device_open(&device_config, &handle);
    if (ret != ESP_OK) {
        set_error_status(USB_AUDIO_STATUS_OPEN_ERROR, ret);
        return ret;
    }

    uac_host_dev_info_t info;
    ret = uac_host_get_device_info(handle, &info);
    if (ret != ESP_OK) {
        set_error_status(USB_AUDIO_STATUS_OPEN_ERROR, ret);
        goto fail;
    }

    uac_host_dev_alt_param_t selected = {0};
    uint32_t selected_rate = 0;
    bool found = false;
    for (uint8_t alt = 1; alt <= info.iface_alt_num; alt++) {
        uac_host_dev_alt_param_t candidate;
        if (uac_host_get_device_alt_param(handle, alt, &candidate) != ESP_OK) {
            continue;
        }
        if (candidate.format == UAC_TYPE_I_PCM &&
            candidate.channels == USB_AUDIO_CHANNELS &&
            candidate.bit_resolution == USB_AUDIO_BITS &&
            candidate.subframe_size == USB_AUDIO_SUBFRAME_SIZE) {
            if (alt_supports_rate(&candidate, USB_AUDIO_SAMPLE_RATE)) {
                selected = candidate;
                selected_rate = USB_AUDIO_SAMPLE_RATE;
                found = true;
                break;
            }
            if (!found && alt_supports_rate(&candidate,
                                             USB_AUDIO_FALLBACK_RATE)) {
                selected = candidate;
                selected_rate = USB_AUDIO_FALLBACK_RATE;
                found = true;
            }
        }
    }
    if (!found) {
        ESP_LOGE(TAG, "Speaker lacks 48/44.1kHz 16-bit stereo PCM");
        set_error_status(USB_AUDIO_STATUS_UNSUPPORTED,
                         ESP_ERR_NOT_SUPPORTED);
        ret = ESP_ERR_NOT_SUPPORTED;
        goto fail;
    }

    const uac_host_stream_config_t stream_config = {
        .channels = selected.channels,
        .bit_resolution = selected.bit_resolution,
        .sample_freq = selected_rate,
        .flags = 0,
    };
    bool retried_stale = false;
    ret = uac_host_device_start(handle, &stream_config);
    if (ret == ESP_ERR_INVALID_STATE) {
        /* Stale handle from a missed disconnect close — reopen and retry. */
        ESP_LOGW(TAG, "Speaker start: stale handle (state %u), re-opening",
                 (unsigned)uac_host_device_get_iface_state(handle));
        uac_host_device_close(handle);
        handle = NULL;
        ret = uac_host_device_open(&device_config, &handle);
        if (ret == ESP_OK) {
            ret = uac_host_device_start(handle, &stream_config);
            retried_stale = (ret == ESP_OK);
        }
    }
    if (ret != ESP_OK) {
        set_error_status(USB_AUDIO_STATUS_START_ERROR, ret);
        goto fail;
    }

    /* The UAC feature-unit volume stays at full scale: Board A applies the
     * user's per-mode level as a source gain in AMY, so attenuating here
     * would also change the background Turntable WAV's level. */
    const uint8_t volume = 100;
    esp_err_t volume_ret = uac_host_device_set_volume(handle, volume);
    if (volume_ret != ESP_OK && volume_ret != ESP_ERR_NOT_SUPPORTED) {
        ESP_LOGW(TAG, "Set volume failed: %s", esp_err_to_name(volume_ret));
    }
    esp_err_t mute_ret = uac_host_device_set_mute(handle, false);
    if (mute_ret != ESP_OK && mute_ret != ESP_ERR_NOT_SUPPORTED) {
        ESP_LOGW(TAG, "Unmute failed: %s", esp_err_to_name(mute_ret));
    }

    xQueueReset(s_pcm_queue);
    reset_resampler();
    atomic_store_explicit(&s_stream_sample_rate, selected_rate,
                          memory_order_relaxed);
    s_speaker = handle;
    atomic_store_explicit(&s_streaming, true, memory_order_release);
    set_status(USB_AUDIO_STATUS_STREAMING,
               retried_stale ? (esp_err_t)0xBEEF : ESP_OK);
    ESP_LOGI(TAG, "USB speaker active: %" PRIu32 "Hz 16-bit stereo, volume %u%%",
             selected_rate, volume);
    /* Dual Audio Output ON: the local codec now plays alongside USB and
     * follows the USB-Audio volume / headphone-jack route. */
    es8388_refresh_output();
    return ESP_OK;

fail:
    uac_host_device_close(handle);
    return ret;
}

static void close_speaker(uac_host_device_handle_t handle)
{
    if (handle != s_speaker) return;
    atomic_store_explicit(&s_streaming, false, memory_order_release);
    set_status(USB_AUDIO_STATUS_WAITING, ESP_OK);
    s_speaker = NULL;
    xQueueReset(s_pcm_queue);
    uac_host_device_close(handle);
    ESP_LOGW(TAG, "USB speaker disconnected");
    /* Back to the local-only routing, volume and Dual Audio Output rules. */
    es8388_refresh_output();
}

static void clear_mic_ring(void)
{
    if (!s_mic_ring) return;
    size_t bytes = 0;
    void *data;
    while ((data = xRingbufferReceiveUpTo(s_mic_ring, &bytes, 0,
                                          USB_AUDIO_MIC_RING_SIZE)) != NULL) {
        vRingbufferReturnItem(s_mic_ring, data);
    }
}

static void close_microphone(uac_host_device_handle_t handle)
{
    if (handle != s_microphone) return;
    atomic_store_explicit(&s_mic_streaming, false, memory_order_release);
    atomic_store_explicit(&s_mic_level, 0, memory_order_relaxed);
    s_microphone = NULL;
    clear_mic_ring();
    uac_host_device_close(handle);
    set_mic_status(USB_AUDIO_STATUS_WAITING, ESP_OK);
    ESP_LOGW(TAG, "USB microphone disconnected");
}

static void drain_microphone(void)
{
    if (!s_microphone || !s_mic_ring) return;

    int16_t samples[USB_AUDIO_MIC_THRESHOLD / sizeof(int16_t)];
    uint32_t bytes_read = 0;
    esp_err_t ret = uac_host_device_read(s_microphone, (uint8_t *)samples,
                                         sizeof(samples), &bytes_read, 0);
    if (ret != ESP_OK || bytes_read == 0) return;

    /* Fixed 2x makeup boost; the volume knob drives the chip's UAC capture
     * feature unit (master VOLUME+MUTE — the same control macOS shows). */
    uint16_t peak = 0;
    size_t sample_count = bytes_read / sizeof(int16_t);
    for (size_t i = 0; i < sample_count; i++) {
        int32_t value = (int32_t)samples[i] * 2;
        if (value > 32767) value = 32767;
        else if (value < -32768) value = -32768;
        samples[i] = (int16_t)value;
        int32_t magnitude = samples[i];
        if (magnitude < 0) magnitude = -magnitude;
        if (magnitude > peak) peak = magnitude;
    }
    atomic_store_explicit(&s_mic_level,
                          (uint8_t)((uint32_t)peak * 100U / 32767U),
                          memory_order_relaxed);

    if (xRingbufferSend(s_mic_ring, samples, bytes_read, 0) != pdTRUE) {
        size_t stale_bytes = 0;
        void *stale = xRingbufferReceiveUpTo(s_mic_ring, &stale_bytes, 0,
                                             bytes_read);
        if (stale) vRingbufferReturnItem(s_mic_ring, stale);
        xRingbufferSend(s_mic_ring, samples, bytes_read, 0);
    }
}

/* ── Hot-plug assist ─────────────────────────────────────────────────
 * Plugged into an already-powered USB-C Data port, some bus-powered dongles
 * never bring up their USB side (D+ stays low, HPRT.PRTCONNSTS stays 0), so
 * the host does not see a connection until the port 5V is cycled.  While no
 * device is attached, briefly drop the 5V enable so a freshly inserted
 * device gets a clean power-up.  Only runs while PCSTS reports no device, so
 * an enumerating or streaming device is never disturbed. */
#define USB_HOTPLUG_PULSE_MS     200
#define USB_HOTPLUG_PERIOD_MS    1000
#define USB_LOADING_TIMEOUT_MS   4000

static bool usb_port_device_connected(void)
{
    /* HPRT.PRTCONNSTS (bit 0): a device is attached to the root port. */
    return (USB_DWC.hprt_reg.val & 0x1U) != 0;
}

static void usb_hotplug_poll(void)
{
    static TickType_t loading_since;
    static TickType_t last_pulse;
    static bool loading_hold;
    TickType_t now = xTaskGetTickCount();
    bool connected = usb_port_device_connected();
    uint8_t status = usb_audio_host_get_status();

    if (connected) {
        /* Device attached but not streaming yet: tell Board A so the nav and
         * Free Play volume readouts can show "Loading..." while the UAC
         * interface opens and starts. */
        if (status == USB_AUDIO_STATUS_WAITING && !loading_hold) {
            set_status(USB_AUDIO_STATUS_LOADING, ESP_OK);
            loading_since = now;
            loading_hold = true;
        } else if (status == USB_AUDIO_STATUS_LOADING &&
                   (now - loading_since) >
                       pdMS_TO_TICKS(USB_LOADING_TIMEOUT_MS)) {
            /* Attached device with no usable UAC interface — stop claiming
             * it is loading. */
            set_status(USB_AUDIO_STATUS_WAITING, ESP_OK);
        }
        return;
    }

    loading_hold = false;
    if (status == USB_AUDIO_STATUS_LOADING ||
        status >= USB_AUDIO_STATUS_UNSUPPORTED) {
        /* Device gone: clear a stale loading/error state. */
        set_status(USB_AUDIO_STATUS_WAITING, ESP_OK);
    }

    if ((now - last_pulse) < pdMS_TO_TICKS(USB_HOTPLUG_PERIOD_MS)) return;
    last_pulse = now;
    gpio_set_level(PIN_USB_AUDIO_EN, 0);
    vTaskDelay(pdMS_TO_TICKS(USB_HOTPLUG_PULSE_MS));
    gpio_set_level(PIN_USB_AUDIO_EN, 1);
}

static void usb_audio_manager_task(void *arg)
{
    (void)arg;
    for (;;) {
        QueueSetMemberHandle_t ready = xQueueSelectFromSet(s_queue_set,
                                                           pdMS_TO_TICKS(50));
        if (ready == NULL) {
            usb_hotplug_poll();
            continue;
        }
        if (ready == s_event_queue) {
            usb_audio_event_t event;
            if (xQueueReceive(s_event_queue, &event, 0) != pdTRUE) continue;
            if (event.group == USB_AUDIO_EVENT_DRIVER &&
                event.driver.event == UAC_HOST_DRIVER_EVENT_TX_CONNECTED) {
#if USB_AUDIO_MIC_ONLY_TEST
                ESP_LOGW(TAG, "MIC-ONLY TEST: speaker open skipped (iface %u)",
                         (unsigned)event.driver.iface_num);
#else
                esp_err_t ret = open_speaker(event.driver.addr,
                                             event.driver.iface_num);
                if (ret != ESP_OK) {
                    ESP_LOGE(TAG, "Open speaker failed: %s",
                             esp_err_to_name(ret));
                }
#endif
            } else if (event.group == USB_AUDIO_EVENT_DRIVER &&
                       event.driver.event == UAC_HOST_DRIVER_EVENT_RX_CONNECTED) {
                esp_err_t ret = open_microphone(event.driver.addr,
                                                event.driver.iface_num);
                if (ret != ESP_OK) {
                    ESP_LOGE(TAG, "Open microphone failed: %s",
                             esp_err_to_name(ret));
                }
            } else if (event.group == USB_AUDIO_EVENT_DEVICE) {
                if (event.device.event == UAC_HOST_DRIVER_EVENT_DISCONNECTED) {
                    uac_host_device_handle_t disconnected = event.device.handle;
                    bool tracked = (disconnected == s_speaker) ||
                                   (disconnected == s_microphone);
                    close_speaker(disconnected);
                    close_microphone(disconnected);
                    if (!tracked) {
                        /* Interface that never reached the open state
                         * (failed open/start): still complete the driver's
                         * deferred delete, or the stale entry survives and
                         * poisons every later attach. */
                        uac_host_device_close(disconnected);
                    }
                } else if (event.device.event == UAC_HOST_DEVICE_EVENT_RX_DONE &&
                           event.device.handle == s_microphone) {
                      atomic_store_explicit(&s_mic_drain_pending, false,
                                memory_order_release);
                    drain_microphone();
                } else if (event.device.event ==
                           UAC_HOST_DEVICE_EVENT_TRANSFER_ERROR) {
                      set_error_status(USB_AUDIO_STATUS_TRANSFER_ERROR,
                              ESP_FAIL);
                    ESP_LOGW(TAG, "USB speaker transfer error");
                }
            } else if (event.group == USB_AUDIO_EVENT_VOLUME &&
                       s_speaker != NULL) {
                esp_err_t ret = uac_host_device_set_volume(s_speaker,
                                                            event.volume);
                if (ret != ESP_OK && ret != ESP_ERR_NOT_SUPPORTED) {
                    ESP_LOGW(TAG, "Set USB volume failed: %s",
                             esp_err_to_name(ret));
                }
            }
        } else if (ready == s_pcm_queue) {
            usb_audio_block_t block;
            if (xQueueReceive(s_pcm_queue, &block, 0) != pdTRUE) continue;
            if (s_speaker == NULL) continue;
            esp_err_t ret = uac_host_device_write(s_speaker, block.data,
                                                   block.bytes,
                                                   pdMS_TO_TICKS(20));
            if (ret != ESP_OK) {
                set_error_status(USB_AUDIO_STATUS_WRITE_ERROR, ret);
                ESP_LOGW(TAG, "USB audio write failed: %s",
                         esp_err_to_name(ret));
            }
        }
    }
}

static void usb_host_event_task(void *arg)
{
    (void)arg;
    for (;;) {
        uint32_t event_flags;
        esp_err_t ret = usb_host_lib_handle_events(portMAX_DELAY, &event_flags);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "USB host event error: %s", esp_err_to_name(ret));
        }
    }
}

bool usb_audio_host_is_enabled(void)
{
    nvs_handle_t handle;
    uint8_t enabled = 0;
    if (nvs_open(USB_AUDIO_NVS_NAMESPACE, NVS_READONLY, &handle) == ESP_OK) {
        nvs_get_u8(handle, USB_AUDIO_NVS_KEY, &enabled);
        nvs_close(handle);
    }
    return enabled != 0;
}

/* ── 5V port enable (PIN_USB_AUDIO_EN) ───────────────────────────────
 * HIGH powers the USB-C Data port's 5V output for the USB-audio host role,
 * LOW otherwise.  5.1k pulldowns on CC1/CC2 identify the board as a sink,
 * so the port needs this GPIO to power a USB-C speaker or headset.
 *
 * Timing:
 *   - Boot: usb_audio_host_power_prepare() sets it right after NVS init,
 *     before the startup delay and peripheral init, so a connected device
 *     has VBUS well before usb_host_install() starts the host.
 *   - Role switch: usb_audio_host_set_enabled() drops it before rebooting;
 *     the next boot raises it again only if the audio-host role won.
 *   - usb_audio_host_start() re-asserts it before usb_host_install() for
 *     callers that skip power_prepare(). */
static bool s_5v_configured;
static bool s_5v_port_on;

static void usb_audio_set_5v(bool on)
{
    if (!s_5v_configured) {
        gpio_config_t cfg = {
            .pin_bit_mask = 1ULL << PIN_USB_AUDIO_EN,
            /* Input kept enabled so the pad level can be read back and logged */
            .mode         = GPIO_MODE_INPUT_OUTPUT,
            .pull_up_en   = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type    = GPIO_INTR_DISABLE,
        };
        if (gpio_config(&cfg) != ESP_OK) return;
        s_5v_configured = true;
    }
    gpio_set_level(PIN_USB_AUDIO_EN, on ? 1 : 0);
    s_5v_port_on = on;
    ESP_LOGI(TAG, "USB 5V port enable GPIO%d = %d (pad reads %d)",
             PIN_USB_AUDIO_EN, (int)on,
             gpio_get_level(PIN_USB_AUDIO_EN));
}

void usb_audio_host_power_prepare(void)
{
    /* USB audio and USB-MIDI share the OTG and are exclusive; the audio role
     * wins if a pre-fix build left both stored (app_main clears the MIDI flag
     * before starting the host).  Switching USB-MIDI on always clears the
     * audio flag, so this is LOW for a genuine device-role boot.
     * In update mode the Data port belongs to the computer (serial console),
     * so its 5V output stays off. */
    usb_audio_set_5v(!usb_update_mode_active() && usb_audio_host_is_enabled());
}

bool usb_audio_host_is_streaming(void)
{
    return atomic_load_explicit(&s_streaming, memory_order_acquire);
}

bool usb_audio_host_mic_is_streaming(void)
{
    return atomic_load_explicit(&s_mic_streaming, memory_order_acquire);
}

uint8_t usb_audio_host_get_mic_level(void)
{
    return atomic_load_explicit(&s_mic_level, memory_order_relaxed);
}

uint8_t usb_audio_host_get_status(void)
{
    return (uint8_t)atomic_load_explicit(&s_diagnostics,
                                         memory_order_acquire);
}

uint16_t usb_audio_host_get_error(void)
{
    return (uint16_t)(atomic_load_explicit(&s_diagnostics,
                                           memory_order_acquire) >> 8);
}

void usb_audio_host_get_diagnostics(uint8_t *status, uint16_t *error)
{
    uint32_t diagnostics = atomic_load_explicit(&s_diagnostics,
                                                 memory_order_acquire);
    if (status) *status = (uint8_t)diagnostics;
    if (error) *error = (uint16_t)(diagnostics >> 8);
}

void usb_audio_host_get_mic_diagnostics(uint8_t *status, uint16_t *error)
{
    uint32_t diagnostics = atomic_load_explicit(&s_mic_diag,
                                                 memory_order_acquire);
    if (status) *status = (uint8_t)diagnostics;
    if (error) *error = (uint16_t)(diagnostics >> 8);
}

void usb_audio_host_get_mic_prev_diagnostics(uint8_t *status, uint16_t *error)
{
    uint32_t diagnostics = atomic_load_explicit(&s_mic_diag_prev,
                                                 memory_order_acquire);
    if (status) *status = (uint8_t)diagnostics;
    if (error) *error = (uint16_t)(diagnostics >> 8);
}

esp_err_t usb_audio_host_set_enabled(bool enabled)
{
    bool previous = usb_audio_host_is_enabled();
    nvs_handle_t handle;
    esp_err_t ret = nvs_open(USB_AUDIO_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (ret != ESP_OK) return ret;
    ret = nvs_set_u8(handle, USB_AUDIO_NVS_KEY, enabled ? 1 : 0);
    if (ret == ESP_OK) ret = nvs_commit(handle);
    nvs_close(handle);
    if (ret != ESP_OK) return ret;

    /* USB audio host and the USB-MIDI device role share the OTG: enabling
     * the host wins, mirroring midi_out_set_enabled() making USB-MIDI win
     * when it is switched on.  Without this, a boot with USB-MIDI active
     * skipped usb_audio_host_start() and the 5V port never came up. */
    bool midi_role_was_on = enabled && midi_out_usb_role_clear();
    if (previous == enabled && !midi_role_was_on) return ret;

    /* Cut the 5V port across the restart: the next boot raises it early
     * only if the audio-host role actually starts (power_prepare). */
    usb_audio_set_5v(false);
    ESP_LOGW(TAG, "USB-Audio %s saved; rebooting USB role",
             enabled ? "ON" : "OFF");
    if (!enabled) {
        atomic_store_explicit(&s_streaming, false, memory_order_release);
        usb_serial_jtag_ll_phy_enable_external(false);
        usb_serial_jtag_ll_phy_enable_pad(true);
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    esp_restart();
    return ESP_OK;
}

esp_err_t usb_audio_host_set_volume(uint8_t pct)
{
    if (pct > 100) pct = 100;
    /* State only: the UAC hardware volume is fixed at full scale and Board A
     * applies the active mode's level as an AMY source gain.  This value is
     * what status/inline-headset reports carry so the host page and the
     * headset buttons track the selected mode's USB volume. */
    atomic_store_explicit(&s_volume, pct, memory_order_relaxed);
    return ESP_OK;
}

uint8_t usb_audio_host_get_volume(void)
{
    return atomic_load_explicit(&s_volume, memory_order_relaxed);
}

uint8_t usb_audio_host_adjust_volume(int8_t delta)
{
    uint8_t current = atomic_load_explicit(&s_volume, memory_order_relaxed);
    uint8_t updated;
    do {
        int value = current + delta;
        if (value < 0) value = 0;
        if (value > 100) value = 100;
        updated = (uint8_t)value;
    } while (!atomic_compare_exchange_weak_explicit(
        &s_volume, &current, updated, memory_order_relaxed,
        memory_order_relaxed));
    /* Reported to Board A, which turns it into the selected mode's source
     * gain; the UAC feature-unit volume is not touched (it stays at 100). */
    return updated;
}

esp_err_t usb_audio_host_start(void)
{
    /* Runs whether or not USB audio is enabled: the 5V port must be LOW on a
     * disabled boot as well.  power_prepare() normally set it early in boot;
     * re-assert here in case that was skipped. */
    bool enabled = usb_audio_host_is_enabled();
    bool was_on = s_5v_port_on;
    usb_audio_set_5v(enabled);
    if (!enabled) {
        set_status(USB_AUDIO_STATUS_DISABLED, ESP_OK);
        return ESP_OK;
    }
    /* If VBUS was only just switched on, let it rise before the host starts. */
    if (!was_on) vTaskDelay(pdMS_TO_TICKS(50));
    s_event_queue = xQueueCreate(USB_AUDIO_EVENT_DEPTH,
                                 sizeof(usb_audio_event_t));
    s_pcm_queue = xQueueCreate(USB_AUDIO_QUEUE_DEPTH,
                               sizeof(usb_audio_block_t));
    s_mic_ring = xRingbufferCreate(USB_AUDIO_MIC_RING_SIZE,
                                   RINGBUF_TYPE_BYTEBUF);
    s_queue_set = xQueueCreateSet(USB_AUDIO_EVENT_DEPTH +
                                  USB_AUDIO_QUEUE_DEPTH);
    if (!s_event_queue || !s_pcm_queue || !s_mic_ring || !s_queue_set) {
        set_error_status(USB_AUDIO_STATUS_INIT_ERROR, ESP_ERR_NO_MEM);
        return ESP_ERR_NO_MEM;
    }
    xQueueAddToSet(s_event_queue, s_queue_set);
    xQueueAddToSet(s_pcm_queue, s_queue_set);

    /* Custom FIFO split so BOTH endpoints of this class of headset fit in
     * the 200-line (S3) FIFO RAM:
     *   - mic isoc IN  MPS 208 needs RX  lines > 208/4+2 = 54 -> 70 (272 B)
     *   - speaker isoc OUT MPS 384 needs PTX lines > 384/4   = 96 -> 112 (448 B)
     * The default "Periodic OUT" bias leaves RX at 34 lines (128 B), which
     * makes hcd_pipe_alloc reject the mic pipe with ESP_ERR_NOT_SUPPORTED. */
    const usb_host_config_t host_config = {
        .skip_phy_setup = false,
        .intr_flags = 0,
        .fifo_settings_custom = {
            .nptx_fifo_lines = 16,
            .ptx_fifo_lines = 112,
            .rx_fifo_lines = 70,
        },
    };
    esp_err_t ret = usb_host_install(&host_config);
    if (ret != ESP_OK) {
        set_error_status(USB_AUDIO_STATUS_INIT_ERROR, ret);
        return ret;
    }

    if (xTaskCreatePinnedToCore(usb_host_event_task, "usb_host", 4096, NULL,
                                USB_AUDIO_HOST_PRIO, NULL, 0) != pdPASS) {
        set_error_status(USB_AUDIO_STATUS_INIT_ERROR, ESP_ERR_NO_MEM);
        return ESP_ERR_NO_MEM;
    }

    const uac_host_driver_config_t uac_config = {
        .create_background_task = true,
        .task_priority = USB_AUDIO_UAC_PRIO,
        .stack_size = 4096,
        .core_id = 0,
        .callback = uac_driver_callback,
        .callback_arg = NULL,
    };
    ret = uac_host_install(&uac_config);
    if (ret != ESP_OK) {
        set_error_status(USB_AUDIO_STATUS_INIT_ERROR, ret);
        return ret;
    }

    ret = usb_headset_hid_start();
    if (ret != ESP_OK) {
        set_error_status(USB_AUDIO_STATUS_INIT_ERROR, ret);
        return ret;
    }

    set_status(USB_AUDIO_STATUS_WAITING, ESP_OK);
    set_mic_status(USB_AUDIO_STATUS_WAITING, ESP_OK);

    if (xTaskCreatePinnedToCore(usb_audio_manager_task, "usb_audio", 6144,
                                NULL, USB_AUDIO_MANAGER_PRIO, NULL, 0) != pdPASS) {
        set_error_status(USB_AUDIO_STATUS_INIT_ERROR, ESP_ERR_NO_MEM);
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGW(TAG, "USB host mode active on GPIO19/20; programming USB offline");
    return ESP_OK;
}

bool usb_audio_host_write(const int16_t *samples, size_t bytes,
                          bool wait)
{
    if (!samples || bytes != USB_AUDIO_BLOCK_BYTES || !s_pcm_queue ||
        !atomic_load_explicit(&s_streaming, memory_order_acquire)) return false;

    usb_audio_block_t block = {0};
    uint32_t sample_rate = atomic_load_explicit(&s_stream_sample_rate,
                                                 memory_order_relaxed);
    if (sample_rate == USB_AUDIO_SAMPLE_RATE) {
        block.bytes = (uint16_t)bytes;
        memcpy(block.data, samples, bytes);
    } else if (sample_rate == USB_AUDIO_FALLBACK_RATE) {
        size_t input_frames = bytes / (USB_AUDIO_CHANNELS * sizeof(int16_t));
        size_t output_frames = resample_48k_to_44k1(
            samples, input_frames, (int16_t *)block.data,
            sizeof(block.data) / (USB_AUDIO_CHANNELS * sizeof(int16_t)));
        if (!output_frames) return false;
        block.bytes = output_frames * USB_AUDIO_CHANNELS * sizeof(int16_t);
    } else {
        return false;
    }
    if (!wait) {
        /* Shared-output mode: never stall the render pump on the USB side. */
        if (xQueueSend(s_pcm_queue, &block, 0) == pdTRUE) return true;
        atomic_fetch_add_explicit(&s_dropped_blocks, 1, memory_order_relaxed);
        return false;
    }
    while (atomic_load_explicit(&s_streaming, memory_order_acquire)) {
        if (xQueueSend(s_pcm_queue, &block, pdMS_TO_TICKS(20)) == pdTRUE) {
            return true;
        }
        atomic_fetch_add_explicit(&s_dropped_blocks, 1, memory_order_relaxed);
    }
    return false;
}

size_t usb_audio_host_read_mic(int16_t *samples, size_t max_frames)
{
    if (!samples || !max_frames || !s_mic_ring ||
        !atomic_load_explicit(&s_mic_streaming, memory_order_acquire)) return 0;

    size_t bytes_read = 0;
    size_t requested = max_frames * sizeof(int16_t);
    void *data = xRingbufferReceiveUpTo(s_mic_ring, &bytes_read, 0, requested);
    if (!data) return 0;
    memcpy(samples, data, bytes_read);
    vRingbufferReturnItem(s_mic_ring, data);
    return bytes_read / sizeof(int16_t);
}

void usb_audio_host_set_mic_volume(uint8_t pct)
{
    if (pct > 100) pct = 100;
    atomic_store_explicit(&s_mic_volume, pct, memory_order_relaxed);
    /* Apply to the capture feature unit (SET_CUR) when the mic is open. */
    if (s_microphone != NULL) {
        esp_err_t ret = uac_host_device_set_volume(s_microphone, pct);
        if (ret != ESP_OK && ret != ESP_ERR_NOT_SUPPORTED) {
            ESP_LOGW(TAG, "Mic UAC volume %u%% failed: %s", (unsigned)pct,
                     esp_err_to_name(ret));
        }
    }
    ESP_LOGI(TAG, "USB mic input vol -> %u%% (UAC capture)", (unsigned)pct);
}
