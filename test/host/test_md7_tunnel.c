/*
 * Host tests for md7_tunnel.c, driven through md7_sysex_handle() as Board C
 * does: forwarding, replies, notices, the 200 ms NAK busy and the repeat rule.
 */
#include <stdio.h>
#include <string.h>

#include "md7_tunnel.h"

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

/* What the tunnel sent last, each way. */
static uint8_t a_data[256], host_msg[256];
static size_t a_len, host_len;
static int a_count, host_count, host_source;
static bool a_down;

static bool to_a(void *ctx, const uint8_t *data, size_t n)
{
    (void)ctx;
    if (a_down) return false;
    memcpy(a_data, data, n);
    a_len = n;
    a_count++;
    return true;
}

static void to_host(void *ctx, uint8_t source, const uint8_t *msg, size_t len)
{
    (void)ctx;
    memcpy(host_msg, msg, len);
    host_len = len;
    host_source = source;
    host_count++;
}

static md7_tunnel_t tunnel;
static md7_sysex_session_t session;
static uint8_t reply[MD7_SYSEX_MAX_MSG];
static uint32_t now;
static uint8_t source;

static void forward(void *ctx, md7_sysex_session_t *s, const uint8_t *body,
                    size_t n)
{
    (void)ctx;
    md7_tunnel_forward(&tunnel, source, s, body, n, now);
}

static const md7_sysex_device_t DEV = { .forward = forward };

static void reset(void)
{
    const md7_tunnel_io_t io = { .to_a = to_a, .to_host = to_host };
    md7_tunnel_init(&tunnel, &io);
    md7_sysex_session_reset(&session);
    a_count = host_count = 0;
    a_down = false;
    now = 1000;
    source = 0;
    tunnel.version_a[0] = 1;   /* known: no version questions in the way */
}

static size_t request(const uint8_t *msg, size_t len)
{
    return md7_sysex_handle(&session, &DEV, msg, len, reply);
}

#define SENT_A(...) do { const uint8_t w[] = { __VA_ARGS__ };                 \
    CHECK(a_len == sizeof(w) && memcmp(a_data, w, sizeof(w)) == 0); } while (0)
#define SENT_HOST(...) do { const uint8_t w[] = { __VA_ARGS__ };              \
    CHECK(host_len == sizeof(w) && memcmp(host_msg, w, sizeof(w)) == 0); } while (0)

/* The spec's PARAM_SET vector, page 0 id 1 = 100, seq 4. */
static const uint8_t SET[] = { 0xF0, 0x7D, 0x4D, 0x37, 0x01, 0x04, 0x11,
                               0x00, 0x01, 0x64, 0x40, 0xF7 };
static const uint8_t SET_RSP[] = { 0, 0x04, 0x51, 0x00, 0x00, 0x01, 0x64, 0x40 };
#define SET_REPLY 0xF0, 0x7D, 0x4D, 0x37, 0x01, 0x04, 0x51, 0x00, 0x00, 0x01, \
                  0x64, 0x40, 0xF7

static void test_reply(void)
{
    reset();
    CHECK(request(SET, sizeof(SET)) == 0);
    SENT_A(0, 0x04, 0x11, 0x00, 0x01, 0x64, 0x40);

    /* A repeat while A has not answered is not sent twice. */
    CHECK(request(SET, sizeof(SET)) == 0);
    CHECK(a_count == 1 && host_count == 0);

    md7_tunnel_from_a(&tunnel, SET_RSP, sizeof(SET_RSP));
    CHECK(host_count == 1 && host_source == 0);
    SENT_HOST(SET_REPLY);

    /* A repeat after it gets the same reply without asking A again. */
    size_t n = request(SET, sizeof(SET));
    CHECK(n == host_len && memcmp(reply, host_msg, n) == 0);
    CHECK(a_count == 1);

    /* A second copy of A's reply goes nowhere, nor does a timeout. */
    md7_tunnel_from_a(&tunnel, SET_RSP, sizeof(SET_RSP));
    now += 1000;
    CHECK(md7_tunnel_poll(&tunnel, now) == UINT32_MAX);
    CHECK(host_count == 1);
}

static void test_ble(void)
{
    reset();
    source = 1;
    request(SET, sizeof(SET));
    CHECK(a_data[0] == 1);
    md7_tunnel_from_a(&tunnel, SET_RSP, sizeof(SET_RSP));   /* source 0 */
    CHECK(host_count == 0);
    uint8_t rsp[sizeof(SET_RSP)];
    memcpy(rsp, SET_RSP, sizeof(rsp));
    rsp[0] = 1;
    md7_tunnel_from_a(&tunnel, rsp, sizeof(rsp));
    CHECK(host_count == 1 && host_source == 1);
}

static void test_busy(void)
{
    reset();
    request(SET, sizeof(SET));
    CHECK(md7_tunnel_poll(&tunnel, now + 199) == 1);
    CHECK(host_count == 0);
    md7_tunnel_poll(&tunnel, now + 200);
    CHECK(host_count == 1);
    SENT_HOST(0xF0, 0x7D, 0x4D, 0x37, 0x01, 0x04, 0x51, MD7_ERR_BUSY, 0xF7);

    /* The late reply is dropped. Busy is not remembered: a repeat goes to
     * Board A again, which answers it by its own repeat rule (spec §2). */
    md7_tunnel_from_a(&tunnel, SET_RSP, sizeof(SET_RSP));
    CHECK(host_count == 1);
    CHECK(request(SET, sizeof(SET)) == 0);
    CHECK(a_count == 2);
    md7_tunnel_from_a(&tunnel, SET_RSP, sizeof(SET_RSP));
    CHECK(host_count == 2);

    /* The deadline survives the millisecond counter wrapping. */
    reset();
    now = UINT32_MAX - 50;
    request(SET, sizeof(SET));
    md7_tunnel_poll(&tunnel, now + 100);
    CHECK(host_count == 0);
    md7_tunnel_poll(&tunnel, now + 200);
    CHECK(host_count == 1);
}

static void test_ping_in_between(void)
{
    reset();
    request(SET, sizeof(SET));
    const uint8_t ping[] = { 0xF0, 0x7D, 0x4D, 0x37, 0x01, 0x05, 0x02, 0xF7 };
    CHECK(request(ping, sizeof(ping)) == 9);
    md7_tunnel_from_a(&tunnel, SET_RSP, sizeof(SET_RSP));
    CHECK(host_count == 1);
    SENT_HOST(SET_REPLY);
    /* PING is still the last request answered: A's reply did not replace it. */
    CHECK(request(ping, sizeof(ping)) == 9 && reply[6] == 0x42);
}

static void test_not_sent(void)
{
    /* A fifth request while four wait is busy, and may be retried. */
    reset();
    uint8_t msg[sizeof(SET)];
    memcpy(msg, SET, sizeof(msg));
    for (int seq = 1; seq <= 4; seq++) {
        msg[5] = (uint8_t)seq;
        request(msg, sizeof(msg));
    }
    CHECK(a_count == 4 && host_count == 0);
    msg[5] = 5;
    request(msg, sizeof(msg));
    CHECK(a_count == 4 && host_count == 1 && host_msg[7] == MD7_ERR_BUSY);
    CHECK(request(msg, sizeof(msg)) == 0 && host_count == 2);

    /* The same if the UART send fails. */
    reset();
    a_down = true;
    request(SET, sizeof(SET));
    CHECK(host_count == 1 && host_msg[7] == MD7_ERR_BUSY);
    a_down = false;
    request(SET, sizeof(SET));
    CHECK(a_count == 1);

    /* A body too long for one UART frame: the longest fits, one more does not. */
    reset();
    uint8_t big[MD7_TUNNEL_MAX_BODY + 7] = { 0xF0, 0x7D, 0x4D, 0x37, 0x01, 0x09, 0x10 };
    big[sizeof(big) - 2] = 0xF7;
    request(big, sizeof(big) - 1);
    CHECK(a_count == 1 && a_len == 1 + MD7_TUNNEL_MAX_BODY && host_count == 0);
    big[sizeof(big) - 2] = 0;
    big[sizeof(big) - 1] = 0xF7;
    big[5] = 0x0A;
    request(big, sizeof(big));
    CHECK(a_count == 1 && host_count == 1 && host_msg[7] == MD7_ERR_BAD_FORMAT);
}

static void test_which_commands(void)
{
    reset();
    uint8_t msg[] = { 0xF0, 0x7D, 0x4D, 0x37, 0x01, 0x01, 0x00, 0xF7 };
    for (int cmd = 0; cmd < 0x40; cmd++) {
        md7_sysex_session_reset(&session);
        tunnel.pending[0].used = false;
        msg[6] = (uint8_t)cmd;
        int before = a_count;
        size_t n = request(msg, sizeof(msg));
        bool forwarded = a_count != before;
        CHECK(forwarded == (cmd >= 0x03 && cmd <= 0x1F));
        CHECK(forwarded ? n == 0 : n > 0);
        memset(&tunnel.pending, 0, sizeof(tunnel.pending));
    }
    /* Another protocol version and bit 7 are refused here, not passed on. */
    reset();
    const uint8_t v2[] = { 0xF0, 0x7D, 0x4D, 0x37, 0x02, 0x01, 0x10, 0xF7 };
    const uint8_t bit7[] = { 0xF0, 0x7D, 0x4D, 0x37, 0x01, 0x02, 0x10, 0x81, 0xF7 };
    CHECK(request(v2, sizeof(v2)) == 9 && reply[7] == MD7_ERR_BAD_VERSION);
    CHECK(request(bit7, sizeof(bit7)) == 9 && reply[7] == MD7_ERR_BAD_FORMAT);
    CHECK(a_count == 0);
}

static void test_from_a(void)
{
    /* The spec's PARAM_CHANGED vector: a notice goes to USB. */
    reset();
    const uint8_t changed[] = { 1, 0x00, 0x70, 0x00, 0x0D, 0x7F, 0x3F };
    md7_tunnel_from_a(&tunnel, changed, sizeof(changed));
    CHECK(host_count == 1 && host_source == 0);
    SENT_HOST(0xF0, 0x7D, 0x4D, 0x37, 0x01, 0x00, 0x70, 0x00, 0x0D, 0x7F, 0x3F, 0xF7);

    /* Nothing malformed reaches the host. */
    request(SET, sizeof(SET));
    const uint8_t f7[] = { 0, 0x04, 0x51, 0x00, 0xF7 };
    const uint8_t no_status[] = { 0, 0x04, 0x51 };
    const uint8_t wrong_cmd[] = { 0, 0x04, 0x50, 0x00 };
    const uint8_t wrong_seq[] = { 0, 0x05, 0x51, 0x00 };
    const uint8_t bad_notice[] = { 0, 0x00, 0x41 };
    const uint8_t short_one[] = { 0, 0x00 };
    uint8_t huge[1 + MD7_TUNNEL_MAX_BODY + 1] = { 0, 0x00, 0x70 };
    md7_tunnel_from_a(&tunnel, f7, sizeof(f7));
    md7_tunnel_from_a(&tunnel, no_status, sizeof(no_status));
    md7_tunnel_from_a(&tunnel, wrong_cmd, sizeof(wrong_cmd));
    md7_tunnel_from_a(&tunnel, wrong_seq, sizeof(wrong_seq));
    md7_tunnel_from_a(&tunnel, bad_notice, sizeof(bad_notice));
    md7_tunnel_from_a(&tunnel, short_one, sizeof(short_one));
    md7_tunnel_from_a(&tunnel, huge, sizeof(huge));
    CHECK(host_count == 1);
}

static void test_version(void)
{
    reset();
    tunnel.version_a[0] = 0x7F;
    CHECK(md7_tunnel_poll(&tunnel, now) == MD7_TUNNEL_ASK_MS);
    SENT_A(0, 0x01, 0x01);
    md7_tunnel_poll(&tunnel, now + 500);
    CHECK(a_count == 1);
    md7_tunnel_poll(&tunnel, now + MD7_TUNNEL_ASK_MS);
    CHECK(a_count == 2);

    /* Board A's capability bits come first, and stay here. */
    const uint8_t caps[] = { 0, 0x00, 0x01, 0x04, 0x00 };
    md7_tunnel_from_a(&tunnel, caps, sizeof(caps));
    CHECK(tunnel.caps_a == MD7_CAP_PARAMS && host_count == 0);
    md7_tunnel_from_a(&tunnel, caps, sizeof(caps) - 1);   /* short: ignored */
    CHECK(tunnel.caps_a == MD7_CAP_PARAMS);
    const uint8_t caps_pages[] = { 0, 0x00, 0x01, 0x24, 0x00 };
    md7_tunnel_from_a(&tunnel, caps_pages, sizeof(caps_pages));
    CHECK(tunnel.caps_a == (MD7_CAP_PARAMS | MD7_CAP_PAGES_2_3));

    const uint8_t version[] = { 0, 0x01, 0x41, 0x00, 1, 1, 0 };
    md7_tunnel_from_a(&tunnel, version, sizeof(version));
    CHECK(tunnel.version_a[0] == 1 && tunnel.version_a[1] == 1 &&
          tunnel.version_a[2] == 0);
    CHECK(host_count == 0);
    CHECK(md7_tunnel_poll(&tunnel, now + 10000) == UINT32_MAX);
    CHECK(a_count == 2);
}

int main(void)
{
    test_reply();
    test_ble();
    test_busy();
    test_ping_in_between();
    test_not_sent();
    test_which_commands();
    test_from_a();
    test_version();
    if (failures) {
        fprintf(stderr, "%d of %d checks failed\n", failures, checks);
        return 1;
    }
    printf("md7_tunnel: %d checks passed\n", checks);
    return 0;
}
