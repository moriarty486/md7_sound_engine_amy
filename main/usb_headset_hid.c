#include "usb_headset_hid.h"

#include <stdbool.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "usb/hid_host.h"
#include "comm/uart_slave_c.h"
#include "usb_audio_host.h"

static const char *TAG = "USB_HEADSET_HID";

#define HID_USAGE_PAGE_CONSUMER 0x0CU
#define HID_USAGE_PLAY_PAUSE    0xCDU
#define HID_USAGE_VOLUME_UP     0xE9U
#define HID_USAGE_VOLUME_DOWN   0xEAU
#define HID_USAGE_VOICE_COMMAND 0xCFU
#define HID_MAX_LOCAL_USAGES    16U
#define HID_MAX_INTERFACES      4U
#define HID_REPORT_DATA_MAX     64U
#define HID_EVENT_QUEUE_DEPTH   4U
#define HID_TASK_PRIORITY       4U

typedef struct {
    uint16_t bit_offset;
    uint8_t bit_size;
    bool present;
    bool pressed;
} headset_control_t;

typedef struct {
    bool used;
    hid_host_device_handle_t handle;
    uint8_t report_id;
    headset_control_t play_pause;
    headset_control_t volume_up;
    headset_control_t volume_down;
    headset_control_t voice_command;
} headset_interface_t;

typedef struct {
    hid_host_device_handle_t handle;
    hid_host_driver_event_t event;
} hid_driver_event_t;

typedef struct {
    uint32_t usage_page;
    uint32_t report_size;
    uint32_t report_count;
    uint8_t report_id;
} hid_global_state_t;

typedef struct {
    uint32_t usages[HID_MAX_LOCAL_USAGES];
    uint8_t usage_count;
    uint32_t usage_min;
    uint32_t usage_max;
    bool has_usage_range;
} hid_local_state_t;

static QueueHandle_t s_hid_event_queue;
static headset_interface_t s_interfaces[HID_MAX_INTERFACES];
static atomic_uchar s_status;
static atomic_uchar s_report_count;
static atomic_uchar s_last_mask;

static uint32_t item_value(const uint8_t *data, size_t size)
{
    uint32_t value = 0;
    for (size_t i = 0; i < size; i++) value |= (uint32_t)data[i] << (8 * i);
    return value;
}

static void set_control(headset_interface_t *interface, uint32_t usage,
                        uint8_t report_id, uint16_t bit_offset,
                        uint8_t bit_size)
{
    headset_control_t *control = NULL;
    switch (usage) {
    case HID_USAGE_PLAY_PAUSE: control = &interface->play_pause; break;
    case HID_USAGE_VOLUME_UP: control = &interface->volume_up; break;
    case HID_USAGE_VOLUME_DOWN: control = &interface->volume_down; break;
    case HID_USAGE_VOICE_COMMAND: control = &interface->voice_command; break;
    default: return;
    }
    if (control->present || bit_size == 0 || bit_size > 16) return;
    if (interface->report_id != 0 && interface->report_id != report_id) return;
    interface->report_id = report_id;
    control->bit_offset = bit_offset;
    control->bit_size = bit_size;
    control->present = true;
}

static uint32_t local_usage(const hid_local_state_t *local, uint32_t index)
{
    if (index < local->usage_count) return local->usages[index];
    if (local->has_usage_range && local->usage_min + index <= local->usage_max) {
        return local->usage_min + index;
    }
    return 0;
}

static bool parse_consumer_descriptor(headset_interface_t *interface,
                                      const uint8_t *descriptor, size_t length)
{
    hid_global_state_t global = {0};
    hid_global_state_t stack[4];
    size_t stack_depth = 0;
    hid_local_state_t local = {0};
    uint16_t report_offsets[256] = {0};

    for (size_t offset = 0; offset < length;) {
        uint8_t prefix = descriptor[offset++];
        if (prefix == 0xFE) {
            if (offset + 2 > length) return false;
            size_t long_size = descriptor[offset];
            offset += 2 + long_size;
            if (offset > length) return false;
            continue;
        }

        size_t size = prefix & 0x03;
        if (size == 3) size = 4;
        if (offset + size > length) return false;
        uint8_t type = (prefix >> 2) & 0x03;
        uint8_t tag = (prefix >> 4) & 0x0F;
        uint32_t value = item_value(descriptor + offset, size);
        offset += size;

        if (type == 1) {
            switch (tag) {
            case 0: global.usage_page = value; break;
            case 7: global.report_size = value; break;
            case 8: global.report_id = value; break;
            case 9: global.report_count = value; break;
            case 10:
                if (stack_depth < sizeof(stack) / sizeof(stack[0])) {
                    stack[stack_depth++] = global;
                }
                break;
            case 11:
                if (stack_depth) global = stack[--stack_depth];
                break;
            default: break;
            }
        } else if (type == 2) {
            switch (tag) {
            case 0:
                if (local.usage_count < HID_MAX_LOCAL_USAGES) {
                    local.usages[local.usage_count++] = value;
                }
                break;
            case 1:
                local.usage_min = value;
                local.has_usage_range = true;
                break;
            case 2: local.usage_max = value; break;
            default: break;
            }
        } else if (type == 0) {
            if (tag == 8) {
                uint16_t bit_offset = report_offsets[global.report_id];
                bool constant = value & 0x01;
                bool variable = value & 0x02;
                if (!constant && variable &&
                    global.usage_page == HID_USAGE_PAGE_CONSUMER) {
                    for (uint32_t i = 0; i < global.report_count; i++) {
                        set_control(interface, local_usage(&local, i),
                                    global.report_id,
                                    bit_offset + i * global.report_size,
                                    global.report_size);
                    }
                }
                report_offsets[global.report_id] +=
                    global.report_size * global.report_count;
            }
            memset(&local, 0, sizeof(local));
        }
    }

    return interface->volume_up.present || interface->volume_down.present ||
           interface->play_pause.present;
}

static bool read_control(const headset_control_t *control, const uint8_t *data,
                         size_t length, size_t report_offset)
{
    if (!control->present) return false;
    uint32_t bit = report_offset + control->bit_offset;
    if (bit + control->bit_size > length * 8) return false;
    uint32_t value = 0;
    for (uint8_t i = 0; i < control->bit_size; i++) {
        value |= ((data[(bit + i) / 8] >> ((bit + i) % 8)) & 1U) << i;
    }
    return value != 0;
}

static void handle_control(headset_control_t *control, bool pressed,
                           int8_t volume_delta, const char *name)
{
    if (pressed && !control->pressed) {
        if (volume_delta != 0) {
            uint8_t volume = usb_audio_host_adjust_volume(volume_delta);
            ESP_LOGI(TAG, "%s: USB volume %u%%", name, volume);
        } else {
            ESP_LOGI(TAG, "%s", name);
        }
    }
    control->pressed = pressed;
}

static void hid_interface_callback(hid_host_device_handle_t handle,
                                   hid_host_interface_event_t event, void *arg)
{
    headset_interface_t *interface = arg;
    if (!interface || interface->handle != handle) return;

    if (event == HID_HOST_INTERFACE_EVENT_INPUT_REPORT) {
        uint8_t data[HID_REPORT_DATA_MAX];
        size_t length = 0;
        if (hid_host_device_get_raw_input_report_data(handle, data, sizeof(data),
                                                       &length) != ESP_OK ||
            length == 0) return;
        size_t report_offset = 0;
        if (interface->report_id != 0) {
            if (data[0] != interface->report_id) return;
            report_offset = 8;
        }
        bool volume_up = read_control(&interface->volume_up, data, length,
                                      report_offset);
        bool volume_down = read_control(&interface->volume_down, data, length,
                                        report_offset);
        bool play_pause = read_control(&interface->play_pause, data, length,
                                       report_offset);
        bool voice_command = read_control(&interface->voice_command, data,
                                          length, report_offset);
        uint8_t mask = (play_pause ? 1 : 0) | (volume_up ? 2 : 0) |
                       (volume_down ? 4 : 0) | (voice_command ? 8 : 0);
        atomic_store_explicit(&s_last_mask, mask, memory_order_relaxed);
        atomic_fetch_add_explicit(&s_report_count, 1, memory_order_relaxed);
        handle_control(&interface->volume_up, volume_up, 5, "Volume up");
        handle_control(&interface->volume_down, volume_down, -5, "Volume down");
        handle_control(&interface->play_pause, play_pause, 0, "Play/pause");
        handle_control(&interface->voice_command, voice_command, 0,
                       "Voice command");
        uart_slave_c_send_usb_headset_report(data, (uint8_t)length,
                                              usb_audio_host_get_volume());
    } else if (event == HID_HOST_INTERFACE_EVENT_DISCONNECTED) {
        hid_host_device_close(handle);
        memset(interface, 0, sizeof(*interface));
        atomic_fetch_and_explicit(&s_status, (uint8_t)~2U,
                                  memory_order_relaxed);
    } else if (event == HID_HOST_INTERFACE_EVENT_TRANSFER_ERROR) {
        ESP_LOGW(TAG, "Headset HID transfer error");
    }
}

static headset_interface_t *allocate_interface(hid_host_device_handle_t handle)
{
    for (size_t i = 0; i < HID_MAX_INTERFACES; i++) {
        if (!s_interfaces[i].used) {
            s_interfaces[i].used = true;
            s_interfaces[i].handle = handle;
            return &s_interfaces[i];
        }
    }
    return NULL;
}

static void open_hid_interface(hid_host_device_handle_t handle)
{
    headset_interface_t *interface = allocate_interface(handle);
    if (!interface) {
        ESP_LOGW(TAG, "No free headset HID interface slot");
        return;
    }

    const hid_host_device_config_t config = {
        .callback = hid_interface_callback,
        .callback_arg = interface,
    };
    esp_err_t ret = hid_host_device_open(handle, &config);
    if (ret != ESP_OK) goto fail;

    size_t descriptor_length = 0;
    const uint8_t *descriptor = hid_host_get_report_descriptor(
        handle, &descriptor_length);
    if (!descriptor ||
        !parse_consumer_descriptor(interface, descriptor, descriptor_length)) {
        hid_host_device_close(handle);
        memset(interface, 0, sizeof(*interface));
        return;
    }

    ret = hid_host_device_start(handle);
    if (ret != ESP_OK) goto close;
    atomic_fetch_or_explicit(&s_status, 2U, memory_order_relaxed);
    ESP_LOGI(TAG, "Consumer controls active, report ID %u", interface->report_id);
    return;

close:
    hid_host_device_close(handle);
fail:
    ESP_LOGW(TAG, "Unable to open headset controls: %s", esp_err_to_name(ret));
    memset(interface, 0, sizeof(*interface));
}

static void hid_driver_callback(hid_host_device_handle_t handle,
                                hid_host_driver_event_t event, void *arg)
{
    (void)arg;
    hid_driver_event_t queued = {
        .handle = handle,
        .event = event,
    };
    xQueueSend(s_hid_event_queue, &queued, 0);
}

static void hid_manager_task(void *arg)
{
    (void)arg;
    hid_driver_event_t event;
    for (;;) {
        if (xQueueReceive(s_hid_event_queue, &event, portMAX_DELAY) == pdTRUE &&
            event.event == HID_HOST_DRIVER_EVENT_CONNECTED) {
            open_hid_interface(event.handle);
        }
    }
}

esp_err_t usb_headset_hid_start(void)
{
    s_hid_event_queue = xQueueCreate(HID_EVENT_QUEUE_DEPTH,
                                     sizeof(hid_driver_event_t));
    if (!s_hid_event_queue) return ESP_ERR_NO_MEM;
    if (xTaskCreatePinnedToCore(hid_manager_task, "usb_hid", 4096, NULL,
                                HID_TASK_PRIORITY, NULL, 0) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    const hid_host_driver_config_t config = {
        .create_background_task = true,
        .task_priority = HID_TASK_PRIORITY,
        .stack_size = 4096,
        .core_id = 0,
        .callback = hid_driver_callback,
        .callback_arg = NULL,
    };
    esp_err_t ret = hid_host_install(&config);
    if (ret == ESP_OK) {
        atomic_fetch_or_explicit(&s_status, 1U, memory_order_relaxed);
    }
    return ret;
}

uint8_t usb_headset_hid_get_status(void)
{
    return atomic_load_explicit(&s_status, memory_order_relaxed);
}

uint8_t usb_headset_hid_get_report_count(void)
{
    return atomic_load_explicit(&s_report_count, memory_order_relaxed);
}

uint8_t usb_headset_hid_get_last_mask(void)
{
    return atomic_load_explicit(&s_last_mask, memory_order_relaxed);
}