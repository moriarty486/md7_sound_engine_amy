/*
 * midi_in_parse.h — MIDI input parsing for Board C (no ESP-IDF dependencies)
 *
 * Pure byte-level code, kept apart from the USB / BLE / UART glue in
 * midi_in.c so it builds and is tested on a computer (test/host/).
 *
 *   - midi_parser_*   turns a raw MIDI 1.0 byte stream into whole messages
 *                     (running status, System Exclusive, real-time bytes
 *                     interleaved anywhere).
 *   - ble_midi_unpack strips a BLE-MIDI packet's header and timestamps,
 *                     leaving the plain byte stream for the parser.
 *   - ble_midi_pack   does the reverse for one outgoing message.
 *   - midi_is_device_inquiry / midi_identity_reply handle the Universal
 *                     Device Inquiry that hosts and editors use to find out
 *                     what is connected.
 *
 * Everything here treats its input as untrusted: any byte sequence is
 * accepted without reading or writing out of bounds.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Longest System Exclusive message kept, F0 and F7 included. Longer ones
 * are dropped whole. Matches the MD-7 SysEx protocol's longest message
 * (MD7_SYSEX_MAX_MSG, md7_sysex.h). */
#define MIDI_SYSEX_MAX 512

typedef enum {
    MIDI_MSG_SHORT = 0,   /* channel, system common or real-time: 1-3 bytes */
    MIDI_MSG_SYSEX,       /* F0 ... F7, complete and within MIDI_SYSEX_MAX */
} midi_msg_kind_t;

typedef struct {
    midi_msg_kind_t kind;
    uint16_t len;
    /* Points into the parser; valid until the next midi_parser_feed(). */
    const uint8_t *bytes;
} midi_msg_t;

typedef struct {
    uint8_t running;        /* current running status, 0 = none */
    uint8_t need;           /* data bytes the current message takes */
    uint8_t have;           /* data bytes collected so far */
    uint8_t msg[3];
    uint8_t rt;             /* last real-time byte, for its midi_msg_t */
    bool in_sysex;
    bool sysex_overflow;
    uint16_t sysex_len;
    uint8_t sysex[MIDI_SYSEX_MAX];
} midi_parser_t;

void midi_parser_reset(midi_parser_t *p);

/** Feed one byte. Returns true, and fills *out, when it completes a message. */
bool midi_parser_feed(midi_parser_t *p, uint8_t byte, midi_msg_t *out);

/** Copy the MIDI bytes of one BLE-MIDI packet into out, dropping the header
 *  and timestamp bytes. Returns the number of bytes written, or 0 for a
 *  packet that is not BLE-MIDI. Never writes more than out_cap bytes. */
size_t ble_midi_unpack(const uint8_t *pkt, size_t len, uint8_t *out,
                       size_t out_cap);

/** Build a BLE-MIDI packet holding one message (short or SysEx) with a
 *  13-bit millisecond timestamp. Returns the packet length, or 0 if it
 *  does not fit in out_cap. */
size_t ble_midi_pack(uint16_t ts_ms, const uint8_t *msg, size_t len,
                     uint8_t *out, size_t out_cap);

/** True for F0 7E <id> 06 01 F7 where <id> is 7F (all devices) or device_id. */
bool midi_is_device_inquiry(const uint8_t *msg, size_t len, uint8_t device_id);

/* Identity Reply contents. The manufacturer ID is the MMA's 0x7D
 * ("non-commercial / development") until Mach Devices has its own. */
#define MIDI_IDENTITY_MANUFACTURER 0x7D
#define MIDI_IDENTITY_FAMILY_LSB   0x4D   /* "M7", as the USB product ID */
#define MIDI_IDENTITY_FAMILY_MSB   0x37
#define MIDI_IDENTITY_MODEL_LSB    0x01   /* MD-7 */
#define MIDI_IDENTITY_MODEL_MSB    0x00
#define MIDI_IDENTITY_REPLY_LEN    15

/** Write the Identity Reply (F0 7E <id> 06 02 ... F7) for firmware version
 *  major.minor.patch into out, which must hold MIDI_IDENTITY_REPLY_LEN
 *  bytes. Version numbers are clamped to 7 bits. Returns the length. */
size_t midi_identity_reply(uint8_t device_id, uint8_t major, uint8_t minor,
                           uint8_t patch, uint8_t *out);

#ifdef __cplusplus
}
#endif
