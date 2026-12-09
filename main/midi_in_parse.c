/*
 * midi_in_parse.c — see midi_in_parse.h. No ESP-IDF includes: this file is
 * also compiled by test/host/Makefile.
 */
#include "midi_in_parse.h"

#include <string.h>

/* Data bytes after a channel status byte (high nibble 8..E). */
static uint8_t channel_data_len(uint8_t status)
{
    uint8_t hi = status & 0xF0;
    return (hi == 0xC0 || hi == 0xD0) ? 1 : 2;
}

void midi_parser_reset(midi_parser_t *p)
{
    memset(p, 0, sizeof(*p));
}

static bool emit_short(midi_parser_t *p, midi_msg_t *out)
{
    out->kind = MIDI_MSG_SHORT;
    out->len = (uint8_t)(1 + p->need);
    out->bytes = p->msg;
    p->have = 0;
    return true;
}

bool midi_parser_feed(midi_parser_t *p, uint8_t b, midi_msg_t *out)
{
    /* Real-time bytes (F8..FF) may appear anywhere, even inside another
     * message or a SysEx, and change nothing else. F9 and FD are undefined. */
    if (b >= 0xF8) {
        if (b == 0xF9 || b == 0xFD) return false;
        p->rt = b;
        out->kind = MIDI_MSG_SHORT;
        out->len = 1;
        out->bytes = &p->rt;
        return true;
    }

    if (b == 0xF7) {
        bool done = p->in_sysex && !p->sysex_overflow;
        p->in_sysex = false;
        p->running = 0;             /* F7 is a status byte too */
        p->have = 0;
        if (!done) return false;
        p->sysex[p->sysex_len++] = b;   /* room kept for F7, see below */
        out->kind = MIDI_MSG_SYSEX;
        out->len = p->sysex_len;
        out->bytes = p->sysex;
        return true;
    }

    if (b & 0x80) {
        /* Any other status byte ends an unfinished SysEx (dropped) and the
         * running status, then starts its own message. */
        p->in_sysex = false;
        p->running = 0;
        p->have = 0;
        p->msg[0] = b;

        if (b == 0xF0) {
            p->in_sysex = true;
            p->sysex_overflow = false;
            p->sysex_len = 0;
            p->sysex[p->sysex_len++] = b;
            return false;
        }
        if (b < 0xF0) {             /* channel message: becomes running status */
            p->running = b;
            p->need = channel_data_len(b);
            return false;
        }
        switch (b) {                /* system common */
        case 0xF1: case 0xF3: p->need = 1; p->running = b; return false;
        case 0xF2:            p->need = 2; p->running = b; return false;
        case 0xF6:            p->need = 0; return emit_short(p, out);
        default:              return false;   /* F4, F5 undefined */
        }
    }

    /* Data byte. */
    if (p->in_sysex) {
        /* Keep one byte free for the closing F7. */
        if (p->sysex_len < MIDI_SYSEX_MAX - 1) {
            p->sysex[p->sysex_len++] = b;
        } else {
            p->sysex_overflow = true;
        }
        return false;
    }
    if (p->running == 0) return false;   /* stray data byte */

    if (p->have == 0) p->msg[0] = p->running;
    p->msg[1 + p->have++] = b;
    if (p->have < p->need) return false;

    /* System common messages are not running status: the next data byte
     * without a new status is stray. */
    if (p->running >= 0xF0) p->running = 0;
    return emit_short(p, out);
}

/*
 * BLE-MIDI packets (Apple / MMA "MIDI over Bluetooth LE"):
 *   header     1 0 t t t t t t   (timestamp bits 12..7)
 *   then any number of:
 *   [timestamp 1 t t t t t t t]  (bits 6..0) before every status byte
 *   status / data bytes          running status may omit the status
 * A high-bit byte straight after a timestamp is a status byte; any other
 * high-bit byte is a timestamp. A SysEx continuing from an earlier packet
 * starts with data bytes right after the header.
 */
size_t ble_midi_unpack(const uint8_t *pkt, size_t len, uint8_t *out,
                       size_t out_cap)
{
    if (!pkt || !out || len < 2 || (pkt[0] & 0xC0) != 0x80) return 0;

    size_t n = 0;
    bool after_ts = false;
    for (size_t i = 1; i < len && n < out_cap; i++) {
        uint8_t b = pkt[i];
        if ((b & 0x80) && !after_ts) {
            after_ts = true;          /* timestamp byte: skip */
            continue;
        }
        after_ts = false;
        out[n++] = b;
    }
    return n;
}

size_t ble_midi_pack(uint16_t ts_ms, const uint8_t *msg, size_t len,
                     uint8_t *out, size_t out_cap)
{
    if (!msg || !out || len == 0) return 0;
    bool sysex = msg[0] == 0xF0 && len >= 2 && msg[len - 1] == 0xF7;
    /* header + timestamp + message, and a timestamp before a SysEx's F7 */
    size_t need = 2 + len + (sysex ? 1 : 0);
    if (need > out_cap) return 0;

    uint8_t ts_hi = (uint8_t)(0x80 | ((ts_ms >> 7) & 0x3F));
    uint8_t ts_lo = (uint8_t)(0x80 | (ts_ms & 0x7F));
    size_t n = 0;
    out[n++] = ts_hi;
    out[n++] = ts_lo;
    if (sysex) {
        memcpy(&out[n], msg, len - 1);
        n += len - 1;
        out[n++] = ts_lo;
        out[n++] = 0xF7;
    } else {
        memcpy(&out[n], msg, len);
        n += len;
    }
    return n;
}

bool midi_is_device_inquiry(const uint8_t *msg, size_t len, uint8_t device_id)
{
    return msg && len == 6 && msg[0] == 0xF0 && msg[1] == 0x7E &&
           (msg[2] == 0x7F || msg[2] == device_id) && msg[3] == 0x06 &&
           msg[4] == 0x01 && msg[5] == 0xF7;
}

size_t midi_identity_reply(uint8_t device_id, uint8_t major, uint8_t minor,
                           uint8_t patch, uint8_t *out)
{
    const uint8_t reply[MIDI_IDENTITY_REPLY_LEN] = {
        0xF0, 0x7E, (uint8_t)(device_id & 0x7F), 0x06, 0x02,
        MIDI_IDENTITY_MANUFACTURER,
        MIDI_IDENTITY_FAMILY_LSB, MIDI_IDENTITY_FAMILY_MSB,
        MIDI_IDENTITY_MODEL_LSB, MIDI_IDENTITY_MODEL_MSB,
        (uint8_t)(major & 0x7F), (uint8_t)(minor & 0x7F),
        (uint8_t)(patch & 0x7F), 0x00,
        0xF7,
    };
    memcpy(out, reply, sizeof(reply));
    return sizeof(reply);
}
