/*
 * Host tests for md7_sysex.c: the byte vectors of doc/sysex_implementation.md
 * §9, the spike commands, the repeat rule, and hostile input.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "md7_sysex.h"

static int checks, failures;

#define CHECK(cond)                                                        \
    do {                                                                   \
        checks++;                                                          \
        if (!(cond)) {                                                     \
            failures++;                                                    \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__,         \
                    __LINE__, #cond);                                      \
        }                                                                  \
    } while (0)

/* Parses "F0 7D …" into bytes. Returns the count. */
static size_t hex(const char *s, uint8_t *out)
{
    size_t n = 0;
    while (*s) {
        while (*s == ' ') s++;
        if (!*s) break;
        out[n++] = (uint8_t)strtoul(s, (char **)&s, 16);
    }
    return n;
}

static int sink_calls;
static uint32_t sink_bytes;
static uint8_t sink_sd(void *ctx, uint32_t offset, const uint8_t *data, size_t n,
                       bool last)
{
    (void)ctx; (void)offset; (void)data; (void)last;
    sink_calls++;
    sink_bytes += (uint32_t)n;
    return MD7_OK;
}

static const md7_sysex_device_t DEV = {
    .ctx = NULL,
    .version_c = { 1, 2, 0 },
    .version_a = { 1, 1, 0 },
    .version_b = { 0x7F, 0x7F, 0x7F },
    .capabilities = 0x07,
    .sink_sd = sink_sd,
};

static md7_sysex_session_t session;
static uint8_t reply[MD7_SYSEX_MAX_MSG];

/* Sends request hex and checks the reply against expected hex. */
static void expect_reply(const char *request, const char *expected)
{
    uint8_t req[MD7_SYSEX_MAX_MSG], want[MD7_SYSEX_MAX_MSG];
    size_t rn = hex(request, req), wn = hex(expected, want);
    size_t n = md7_sysex_handle(&session, &DEV, req, rn, reply);
    CHECK(n == wn);
    CHECK(n == wn && memcmp(reply, want, wn) == 0);
}

static void test_vectors(void)
{
    uint8_t out[64], raw[8] = { 0x00, 0x7F, 0x80, 0xFF, 0x01, 0x02, 0x03, 0x84 };
    uint8_t want[16];
    size_t wn = hex("0C 00 7F 00 7F 01 02 03 01 04", want);
    CHECK(md7_pack(raw, 8, out) == wn && memcmp(out, want, wn) == 0);
    uint8_t back[8];
    size_t bn = 0;
    CHECK(md7_unpack(out, wn, back, sizeof(back), &bn) && bn == 8 &&
          memcmp(back, raw, 8) == 0);

    CHECK(md7_crc32((const uint8_t *)"123456789", 9) == 0xCBF43926u);

    md7_sysex_session_reset(&session);
    expect_reply("F0 7D 4D 37 01 01 01 01 00 04 F7",
                 "F0 7D 4D 37 01 01 41 00 01 01 02 00 01 01 00 7F 7F 7F 07 00 00 04 00 03 F7");
    expect_reply("F0 7D 4D 37 01 02 02 F7", "F0 7D 4D 37 01 02 42 00 F7");
    expect_reply("F0 7D 4D 37 01 03 2F F7", "F0 7D 4D 37 01 03 6F 01 F7");
}

/* Builds a SPIKE_SINK message. */
static size_t sink_msg(uint8_t seq, uint8_t flags, uint32_t offset, const uint8_t *data,
                       size_t n, uint32_t crc, uint8_t *out)
{
    size_t o = 0;
    const uint8_t head[] = { 0xF0, 0x7D, 0x4D, 0x37, 0x01, seq, MD7_CMD_SPIKE_SINK, flags };
    memcpy(out, head, sizeof(head));
    o = sizeof(head);
    for (int i = 0; i < 5; i++) out[o++] = (uint8_t)((offset >> (7 * i)) & 0x7F);
    out[o++] = (uint8_t)(n & 0x7F);
    out[o++] = (uint8_t)(n >> 7);
    o += md7_pack(data, n, out + o);
    for (int i = 0; i < 5; i++) out[o++] = (uint8_t)((crc >> (7 * i)) & 0x7F);
    out[o++] = 0xF7;
    return o;
}

static void test_spike_sink(void)
{
    uint8_t data[MD7_SYSEX_MAX_CHUNK], msg[MD7_SYSEX_MAX_MSG];
    for (size_t i = 0; i < sizeof(data); i++) data[i] = (uint8_t)(i * 7);
    uint32_t crc = md7_crc32(data, sizeof(data));

    md7_sysex_session_reset(&session);
    sink_calls = 0;
    size_t n = sink_msg(5, MD7_SINK_TO_SD, 0, data, sizeof(data), crc, msg);
    CHECK(n <= MD7_SYSEX_MAX_MSG);
    size_t rn = md7_sysex_handle(&session, &DEV, msg, n, reply);
    CHECK(rn == 14 && reply[6] == MD7_REPLY(MD7_CMD_SPIKE_SINK) && reply[7] == MD7_OK);
    CHECK(sink_calls == 1 && sink_bytes == sizeof(data));

    /* The same request again: same reply, not written twice. */
    rn = md7_sysex_handle(&session, &DEV, msg, n, reply);
    CHECK(rn == 14 && reply[7] == MD7_OK && sink_calls == 1);

    /* The next offset is accepted; a gap is not. */
    n = sink_msg(6, MD7_SINK_TO_SD, MD7_SYSEX_MAX_CHUNK, data, sizeof(data), crc, msg);
    md7_sysex_handle(&session, &DEV, msg, n, reply);
    CHECK(reply[7] == MD7_OK && sink_calls == 2);
    n = sink_msg(7, MD7_SINK_TO_SD, 5000, data, sizeof(data), crc, msg);
    md7_sysex_handle(&session, &DEV, msg, n, reply);
    CHECK(reply[7] == MD7_ERR_OUT_OF_ORDER && sink_calls == 2);

    /* A bad CRC writes nothing. */
    n = sink_msg(8, MD7_SINK_TO_SD, 0, data, sizeof(data), crc ^ 1, msg);
    md7_sysex_handle(&session, &DEV, msg, n, reply);
    CHECK(reply[7] == MD7_ERR_BAD_CRC && sink_calls == 2);

    /* One byte over the chunk limit is refused. */
    uint8_t big[MD7_SYSEX_MAX_CHUNK + 1] = { 0 };
    n = sink_msg(9, 0, 0, big, sizeof(big), md7_crc32(big, sizeof(big)), msg);
    md7_sysex_handle(&session, &DEV, msg, n, reply);
    CHECK(reply[7] == MD7_ERR_BAD_FORMAT);
}

static void test_spike_source(void)
{
    uint8_t req[] = { 0xF0, 0x7D, 0x4D, 0x37, 0x01, 0x0A, MD7_CMD_SPIKE_SOURCE,
                      0x10, 0x00, 0x00, 0x00, 0x00,       /* offset 16 */
                      0x00, 0x03,                         /* 384 bytes */
                      0xF7 };
    md7_sysex_session_reset(&session);
    size_t rn = md7_sysex_handle(&session, &DEV, req, sizeof(req), reply);
    CHECK(rn == 460 && rn <= MD7_SYSEX_MAX_MSG);
    CHECK(reply[7] == MD7_OK && reply[8] == 0x10);
    size_t n = (size_t)(reply[13] | (reply[14] << 7));
    CHECK(n == MD7_SYSEX_MAX_CHUNK);
    uint8_t data[MD7_SYSEX_MAX_CHUNK];
    size_t got = 0;
    CHECK(md7_unpack(reply + 15, md7_packed_len(n), data, sizeof(data), &got) && got == n);
    bool pattern = true;
    for (size_t i = 0; i < n; i++) pattern &= data[i] == (uint8_t)((16 + i) * 31u);
    CHECK(pattern);
    const uint8_t *c = reply + 15 + md7_packed_len(n);
    uint32_t crc = 0;
    for (int i = 4; i >= 0; i--) crc = (crc << 7) | c[i];
    CHECK(crc == md7_crc32(data, n));

    req[13] = 0x04;   /* 385 + 128: too long */
    req[5] = 0x0B;
    md7_sysex_handle(&session, &DEV, req, sizeof(req), reply);
    CHECK(reply[7] == MD7_ERR_BAD_FORMAT);
}

static void test_hostile(void)
{
    md7_sysex_session_reset(&session);
    /* Not ours, notices and replies get no answer. */
    expect_reply("F0 7E 7F 06 01 F7", "");
    expect_reply("F0 7D 4D 37 01 00 70 F7", "");
    expect_reply("F0 7D 4D 37 01 04 41 F7", "");
    /* Another protocol version. */
    expect_reply("F0 7D 4D 37 02 04 01 F7", "F0 7D 4D 37 01 04 41 0E F7");
    /* Truncated and overlong payloads. */
    expect_reply("F0 7D 4D 37 01 05 01 01 F7", "F0 7D 4D 37 01 05 41 02 F7");
    expect_reply("F0 7D 4D 37 01 06 02 00 F7", "F0 7D 4D 37 01 06 42 02 F7");
    expect_reply("F0 7D 4D 37 01 07 2C 00 F7", "F0 7D 4D 37 01 07 6C 02 F7");
    /* A blob whose length claims more than is there. */
    expect_reply("F0 7D 4D 37 01 08 2C 00 00 00 00 00 00 7F 02 00 01 F7",
                 "F0 7D 4D 37 01 08 6C 02 F7");
    /* Bit 7 inside the body. */
    expect_reply("F0 7D 4D 37 01 09 01 81 00 04 F7", "F0 7D 4D 37 01 09 41 02 F7");

    /* Unpack refuses a lone header byte, bit 7 and a short buffer. */
    uint8_t out[8];
    size_t n;
    const uint8_t lone[] = { 0x00 }, bit7[] = { 0x00, 0x80 }, extra[] = { 0x7F, 0x01 };
    CHECK(!md7_unpack(lone, 1, out, sizeof(out), &n));
    CHECK(!md7_unpack(bit7, 2, out, sizeof(out), &n));
    CHECK(!md7_unpack(extra, 2, out, sizeof(out), &n));   /* head bits past the group */
    const uint8_t full[] = { 0, 1, 2, 3, 4, 5, 6, 7 };
    CHECK(!md7_unpack(full, 8, out, 6, &n));

    /* Random messages never overrun (ASan) and always get 0 or a valid reply. */
    srand(11);
    uint8_t msg[MD7_SYSEX_MAX_MSG];
    for (int round = 0; round < 200000; round++) {
        size_t len = 8 + (size_t)(rand() % (MD7_SYSEX_MAX_MSG - 8));
        memcpy(msg, "\xF0\x7D\x4D\x37", 4);
        for (size_t i = 4; i < len - 1; i++) msg[i] = (uint8_t)(rand() & 0x7F);
        if (rand() % 2) msg[4] = 0x01;
        if (rand() % 2) msg[6] = (uint8_t)(rand() % 3 ? MD7_CMD_SPIKE_SINK : MD7_CMD_SPIKE_SOURCE);
        msg[len - 1] = 0xF7;
        size_t rn = md7_sysex_handle(&session, &DEV, msg, len, reply);
        if (rn) {
            CHECK(rn <= MD7_SYSEX_MAX_MSG && reply[0] == 0xF0 && reply[rn - 1] == 0xF7);
        }
    }
}

int main(void)
{
    test_vectors();
    test_spike_sink();
    test_spike_source();
    test_hostile();
    if (failures) {
        fprintf(stderr, "%d of %d checks failed\n", failures, checks);
        return 1;
    }
    printf("md7_sysex: %d checks passed\n", checks);
    return 0;
}
