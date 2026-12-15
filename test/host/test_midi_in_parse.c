/*
 * Host tests for main/midi_in_parse.c. Build and run with `make -C test/host`.
 * No ESP-IDF needed: the module under test has no platform dependencies.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "midi_in_parse.h"

static int failures;
static int checks;

#define CHECK(cond)                                                        \
    do {                                                                   \
        checks++;                                                          \
        if (!(cond)) {                                                     \
            failures++;                                                    \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__,         \
                    __LINE__, #cond);                                      \
        }                                                                  \
    } while (0)

/* Feeds bytes and collects every message as "len:hex hex ..;" in out. */
static void parse_all(const uint8_t *in, size_t len, char *out, size_t cap)
{
    midi_parser_t p;
    midi_parser_reset(&p);
    size_t pos = 0;
    out[0] = '\0';
    for (size_t i = 0; i < len; i++) {
        midi_msg_t m;
        if (!midi_parser_feed(&p, in[i], &m)) continue;
        pos += (size_t)snprintf(out + pos, cap - pos, "%s",
                                m.kind == MIDI_MSG_SYSEX ? "S" : "");
        for (uint16_t j = 0; j < m.len; j++) {
            pos += (size_t)snprintf(out + pos, cap - pos, "%02X%s",
                                    m.bytes[j], j + 1 < m.len ? " " : "");
        }
        pos += (size_t)snprintf(out + pos, cap - pos, ";");
    }
}

#define EXPECT_PARSE(expected, ...)                                        \
    do {                                                                   \
        const uint8_t in_[] = { __VA_ARGS__ };                             \
        char got_[1024];                                                   \
        parse_all(in_, sizeof(in_), got_, sizeof(got_));                   \
        checks++;                                                          \
        if (strcmp(got_, expected) != 0) {                                 \
            failures++;                                                    \
            fprintf(stderr, "%s:%d: parsed \"%s\", expected \"%s\"\n",     \
                    __FILE__, __LINE__, got_, expected);                   \
        }                                                                  \
    } while (0)

static void test_channel_messages(void)
{
    EXPECT_PARSE("90 3C 64;", 0x90, 0x3C, 0x64);
    EXPECT_PARSE("C5 07;", 0xC5, 0x07);
    EXPECT_PARSE("D0 40;", 0xD0, 0x40);
    EXPECT_PARSE("E1 00 40;", 0xE1, 0x00, 0x40);
    /* Running status: data without a new status byte reuses the last one. */
    EXPECT_PARSE("90 3C 64;90 3E 64;90 40 00;", 0x90, 0x3C, 0x64, 0x3E, 0x64,
                 0x40, 0x00);
    EXPECT_PARSE("C0 01;C0 02;", 0xC0, 0x01, 0x02);
    /* A new status abandons a half-finished message. */
    EXPECT_PARSE("B0 07 7F;", 0x90, 0x3C, 0xB0, 0x07, 0x7F);
}

static void test_stray_and_undefined(void)
{
    EXPECT_PARSE("", 0x3C, 0x64);                 /* data with no status */
    EXPECT_PARSE("", 0xF4, 0x01, 0xF5, 0x02);     /* undefined system common */
    EXPECT_PARSE("", 0xF9, 0xFD);                 /* undefined real-time */
    EXPECT_PARSE("90 3C 64;", 0xF7, 0x90, 0x3C, 0x64);   /* lone F7 */
    /* F7 cancels running status like any other status byte. */
    EXPECT_PARSE("90 3C 64;", 0x90, 0x3C, 0x64, 0xF7, 0x3E, 0x64);
}

static void test_system_common(void)
{
    EXPECT_PARSE("F2 10 20;", 0xF2, 0x10, 0x20);
    EXPECT_PARSE("F3 05;", 0xF3, 0x05);
    EXPECT_PARSE("F6;", 0xF6);
    /* System common is not running status. */
    EXPECT_PARSE("F3 05;", 0xF3, 0x05, 0x06);
    /* And it cancels the running status before it. */
    EXPECT_PARSE("90 3C 64;F6;", 0x90, 0x3C, 0x64, 0xF6, 0x3E, 0x64);
}

static void test_real_time(void)
{
    EXPECT_PARSE("F8;FA;FC;", 0xF8, 0xFA, 0xFC);
    /* Real-time bytes may land inside a message without breaking it. */
    EXPECT_PARSE("F8;90 3C 64;", 0x90, 0x3C, 0xF8, 0x64);
    /* ...and inside a SysEx. */
    EXPECT_PARSE("FE;SF0 7E 7F 06 01 F7;", 0xF0, 0x7E, 0x7F, 0xFE, 0x06, 0x01,
                 0xF7);
    /* ...without ending running status. */
    EXPECT_PARSE("90 3C 64;F8;90 3E 64;", 0x90, 0x3C, 0x64, 0xF8, 0x3E, 0x64);
}

static void test_sysex(void)
{
    EXPECT_PARSE("SF0 7E 7F 06 01 F7;", 0xF0, 0x7E, 0x7F, 0x06, 0x01, 0xF7);
    EXPECT_PARSE("SF0 F7;", 0xF0, 0xF7);
    /* A status byte inside a SysEx abandons it and starts a new message. */
    EXPECT_PARSE("90 3C 64;", 0xF0, 0x7E, 0x90, 0x3C, 0x64, 0xF7);
    /* Data after a SysEx with no status is stray. */
    EXPECT_PARSE("SF0 01 F7;", 0xF0, 0x01, 0xF7, 0x3C, 0x64);
}

static void test_sysex_limits(void)
{
    uint8_t in[MIDI_SYSEX_MAX + 8];
    char got[1024];

    /* Exactly MIDI_SYSEX_MAX bytes, F0 and F7 included: kept. */
    in[0] = 0xF0;
    for (int i = 1; i < MIDI_SYSEX_MAX - 1; i++) in[i] = 0x11;
    in[MIDI_SYSEX_MAX - 1] = 0xF7;
    midi_parser_t p;
    midi_parser_reset(&p);
    midi_msg_t m;
    int seen = 0;
    for (int i = 0; i < MIDI_SYSEX_MAX; i++) {
        if (midi_parser_feed(&p, in[i], &m)) {
            seen++;
            CHECK(m.kind == MIDI_MSG_SYSEX);
            CHECK(m.len == MIDI_SYSEX_MAX);
            CHECK(m.bytes[m.len - 1] == 0xF7);
        }
    }
    CHECK(seen == 1);

    /* One byte longer: dropped whole, and the parser recovers. */
    in[0] = 0xF0;
    for (int i = 1; i < MIDI_SYSEX_MAX; i++) in[i] = 0x11;
    in[MIDI_SYSEX_MAX] = 0xF7;
    in[MIDI_SYSEX_MAX + 1] = 0x90;
    in[MIDI_SYSEX_MAX + 2] = 0x3C;
    in[MIDI_SYSEX_MAX + 3] = 0x64;
    parse_all(in, MIDI_SYSEX_MAX + 4, got, sizeof(got));
    CHECK(strcmp(got, "90 3C 64;") == 0);

    /* A huge unterminated SysEx never writes past the buffer. */
    midi_parser_reset(&p);
    midi_parser_feed(&p, 0xF0, &m);
    for (int i = 0; i < 100000; i++) midi_parser_feed(&p, 0x22, &m);
    CHECK(p.sysex_len <= MIDI_SYSEX_MAX);
}

static void test_random_bytes_never_overrun(void)
{
    /* Any byte sequence: messages stay within their buffers. */
    midi_parser_t p;
    midi_parser_reset(&p);
    srand(7);
    for (int i = 0; i < 1000000; i++) {
        midi_msg_t m;
        if (midi_parser_feed(&p, (uint8_t)rand(), &m)) {
            if (m.kind == MIDI_MSG_SHORT) {
                CHECK(m.len >= 1 && m.len <= 3);
                CHECK(m.bytes[0] & 0x80);
                for (uint8_t j = 1; j < m.len; j++) CHECK(!(m.bytes[j] & 0x80));
            } else {
                CHECK(m.len >= 2 && m.len <= MIDI_SYSEX_MAX);
                CHECK(m.bytes[0] == 0xF0 && m.bytes[m.len - 1] == 0xF7);
            }
        }
    }
}

/* ── BLE-MIDI ─────────────────────────────────── */

static size_t unpack(const uint8_t *pkt, size_t len, uint8_t *out, size_t cap)
{
    return ble_midi_unpack(pkt, len, out, cap);
}

#define EXPECT_UNPACK(expected_arr, ...)                                   \
    do {                                                                   \
        const uint8_t pkt_[] = { __VA_ARGS__ };                            \
        const uint8_t exp_[] = expected_arr;                               \
        uint8_t out_[64];                                                  \
        size_t n_ = unpack(pkt_, sizeof(pkt_), out_, sizeof(out_));        \
        CHECK(n_ == sizeof(exp_) && memcmp(out_, exp_, n_) == 0);          \
    } while (0)
#define B(...) { __VA_ARGS__ }

static void test_ble_unpack(void)
{
    /* header, timestamp, note on */
    EXPECT_UNPACK(B(0x90, 0x3C, 0x64), 0x80, 0x81, 0x90, 0x3C, 0x64);
    /* two messages, each with a timestamp */
    EXPECT_UNPACK(B(0x90, 0x3C, 0x64, 0x80, 0x3C, 0x00), 0x80, 0x81, 0x90,
                  0x3C, 0x64, 0x82, 0x80, 0x3C, 0x00);
    /* running status with and without a new timestamp */
    EXPECT_UNPACK(B(0x90, 0x3C, 0x64, 0x3E, 0x64, 0x40, 0x64), 0x80, 0x81,
                  0x90, 0x3C, 0x64, 0x3E, 0x64, 0x82, 0x40, 0x64);
    /* one-byte messages back to back */
    EXPECT_UNPACK(B(0xF8, 0xFA), 0x80, 0x81, 0xF8, 0x82, 0xFA);
    /* SysEx in one packet: a timestamp comes before F7 */
    EXPECT_UNPACK(B(0xF0, 0x7E, 0x7F, 0x06, 0x01, 0xF7), 0x80, 0x81, 0xF0,
                  0x7E, 0x7F, 0x06, 0x01, 0x82, 0xF7);
    /* SysEx continued from an earlier packet: data straight after header */
    EXPECT_UNPACK(B(0x06, 0x01, 0xF7), 0x80, 0x06, 0x01, 0x81, 0xF7);

    uint8_t out[8];
    const uint8_t not_ble[] = { 0x3C, 0x64 };     /* data byte, not a header */
    CHECK(unpack(not_ble, sizeof(not_ble), out, sizeof(out)) == 0);
    const uint8_t bad_hdr[] = { 0xC0, 0x81, 0x90 };     /* bit 6 set */
    CHECK(unpack(bad_hdr, sizeof(bad_hdr), out, sizeof(out)) == 0);
    const uint8_t only_hdr[] = { 0x80 };
    CHECK(unpack(only_hdr, sizeof(only_hdr), out, sizeof(out)) == 0);
    CHECK(unpack(NULL, 4, out, sizeof(out)) == 0);

    /* Never writes past out_cap. */
    uint8_t big[200];
    big[0] = 0x80;
    memset(big + 1, 0x11, sizeof(big) - 1);
    uint8_t small[10];
    memset(small, 0xEE, sizeof(small));
    CHECK(unpack(big, sizeof(big), small, 8) == 8);
    CHECK(small[8] == 0xEE && small[9] == 0xEE);
}

static void test_ble_pack_round_trip(void)
{
    uint8_t pkt[32];
    uint8_t back[32];

    const uint8_t note[] = { 0x90, 0x3C, 0x64 };
    size_t n = ble_midi_pack(0x1ABC, note, sizeof(note), pkt, sizeof(pkt));
    CHECK(n == 5);
    CHECK(pkt[0] == (0x80 | ((0x1ABC >> 7) & 0x3F)));
    CHECK(pkt[1] == (0x80 | (0x1ABC & 0x7F)));
    CHECK(unpack(pkt, n, back, sizeof(back)) == 3 &&
          memcmp(back, note, 3) == 0);

    uint8_t reply[MIDI_IDENTITY_REPLY_LEN];
    midi_identity_reply(0x7F, 1, 2, 3, reply);
    n = ble_midi_pack(5, reply, sizeof(reply), pkt, sizeof(pkt));
    CHECK(n == sizeof(reply) + 3);
    CHECK(n <= 20);   /* fits the default 23-byte ATT MTU */
    CHECK(unpack(pkt, n, back, sizeof(back)) == sizeof(reply) &&
          memcmp(back, reply, sizeof(reply)) == 0);

    CHECK(ble_midi_pack(0, reply, sizeof(reply), pkt, 10) == 0);   /* no room */
    CHECK(ble_midi_pack(0, note, 0, pkt, sizeof(pkt)) == 0);
}

/* ── Device Inquiry ───────────────────────────── */

static void test_device_inquiry(void)
{
    const uint8_t all[] = { 0xF0, 0x7E, 0x7F, 0x06, 0x01, 0xF7 };
    const uint8_t ours[] = { 0xF0, 0x7E, 0x03, 0x06, 0x01, 0xF7 };
    const uint8_t other[] = { 0xF0, 0x7E, 0x05, 0x06, 0x01, 0xF7 };
    const uint8_t reply[] = { 0xF0, 0x7E, 0x7F, 0x06, 0x02, 0xF7 };
    CHECK(midi_is_device_inquiry(all, sizeof(all), 0x03));
    CHECK(midi_is_device_inquiry(ours, sizeof(ours), 0x03));
    CHECK(!midi_is_device_inquiry(other, sizeof(other), 0x03));
    CHECK(!midi_is_device_inquiry(reply, sizeof(reply), 0x03));
    CHECK(!midi_is_device_inquiry(all, 5, 0x03));
    CHECK(!midi_is_device_inquiry(NULL, 6, 0x03));

    uint8_t out[MIDI_IDENTITY_REPLY_LEN];
    CHECK(midi_identity_reply(0x03, 1, 0, 200, out) == MIDI_IDENTITY_REPLY_LEN);
    const uint8_t expected[] = { 0xF0, 0x7E, 0x03, 0x06, 0x02, 0x7D,
                                 0x4D, 0x37, 0x01, 0x00,
                                 0x01, 0x00, 200 & 0x7F, 0x00, 0xF7 };
    CHECK(memcmp(out, expected, sizeof(expected)) == 0);
    for (size_t i = 1; i + 1 < sizeof(out); i++) CHECK(!(out[i] & 0x80));
}

int main(void)
{
    test_channel_messages();
    test_stray_and_undefined();
    test_system_common();
    test_real_time();
    test_sysex();
    test_sysex_limits();
    test_random_bytes_never_overrun();
    test_ble_unpack();
    test_ble_pack_round_trip();
    test_device_inquiry();

    if (failures) {
        fprintf(stderr, "%d of %d checks failed\n", failures, checks);
        return 1;
    }
    printf("midi_in_parse: %d checks passed\n", checks);
    return 0;
}
