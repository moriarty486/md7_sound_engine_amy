/*
 * Host tests for PATCH_EDIT: main/patch_live.c through the dispatcher in
 * main/md7_sysex.c. Build and run with `make -C test/host`.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "md7_sysex.h"
#include "patch_live.h"

#define PROGMEM
#include "amy/patches.h"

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

#define PIECE 498     /* what fits a message: 512 - 7 - 6 - 1 */

static patch_live_t live;
static md7_sysex_session_t session;
static int played, dropped;
static uint16_t played_patch;
static char played_text[PATCH_TEXT_MAX + 1];

static void play(uint16_t patch, const char *text)
{
    played_patch = patch;
    if (!text) { dropped++; return; }
    played++;
    strcpy(played_text, text);
}

static md7_sysex_device_t dev = { .live = &live, .play_edit = play };
static uint8_t seq;

/* Sends one message as an exact-size copy, and returns the reply's status. */
static int raw(uint8_t s, const uint8_t *payload, size_t n)
{
    static const uint8_t head[] = { 0xF0, 0x7D, 0x4D, 0x37, 0x01 };
    uint8_t *msg = malloc(n + 8), reply[MD7_SYSEX_MAX_MSG];
    memcpy(msg, head, 5);
    msg[5] = s;
    msg[6] = MD7_CMD_PATCH_EDIT;
    if (n) memcpy(msg + 7, payload, n);
    msg[7 + n] = 0xF7;
    size_t got = md7_sysex_handle(&session, &dev, msg, n + 8, reply);
    free(msg);
    if (got != 9) return -1;
    CHECK(reply[5] == s && reply[6] == MD7_REPLY(MD7_CMD_PATCH_EDIT) && reply[8] == 0xF7);
    return reply[7];
}

static int piece(uint16_t patch, uint16_t total, uint16_t offset, const char *text, size_t n)
{
    uint8_t p[MD7_SYSEX_MAX_MSG] = {
        patch & 0x7F, patch >> 7, total & 0x7F, total >> 7, offset & 0x7F, offset >> 7,
    };
    if (n) memcpy(p + 6, text, n);
    seq = seq % 127 + 1;
    return raw(seq, p, 6 + n);
}

static int whole(uint16_t patch, const char *text)
{
    size_t total = strlen(text);
    int status = MD7_OK;
    for (size_t at = 0; at < total && status == MD7_OK; at += PIECE) {
        size_t n = total - at < PIECE ? total - at : PIECE;
        status = piece(patch, (uint16_t)total, (uint16_t)at, text + at, n);
    }
    return status;
}

static void reset(void)
{
    memset(&live, 0, sizeof(live));
    md7_sysex_session_reset(&session);
    dev.host = 0;
    played = dropped = 0;
}

static void test_every_patch(void)
{
    for (uint16_t n = 0; n < PATCH_TEXT_COUNT; n++) {
        reset();
        CHECK(whole(n, patch_commands[n]) == MD7_OK);
        CHECK(played == 1 && played_patch == n);
        CHECK(strcmp(played_text, patch_commands[n]) == 0);
        /* Not as the other kind of patch. */
        CHECK(whole(n ^ 128, patch_commands[n]) == MD7_ERR_BAD_FORMAT);
        CHECK(played == 1);
    }
}

static void test_pieces(void)
{
    const char *t = patch_commands[0];
    uint16_t len = (uint16_t)strlen(t);
    reset();
    CHECK(piece(0, len, 0, t, 100) == MD7_OK);
    CHECK(played == 0);
    CHECK(piece(0, len, 101, t + 101, 10) == MD7_ERR_OUT_OF_ORDER);     /* a gap */
    CHECK(piece(1, len, 100, t + 100, 10) == MD7_ERR_OUT_OF_ORDER);     /* another patch */
    CHECK(piece(0, len - 1, 100, t + 100, 10) == MD7_ERR_OUT_OF_ORDER); /* another total */
    dev.host = 1;
    CHECK(piece(0, len, 100, t + 100, 10) == MD7_ERR_OUT_OF_ORDER);     /* another host */
    dev.host = 0;
    CHECK(piece(0, len, 100, t + 100, len - 100) == MD7_OK);
    CHECK(played == 1);
    CHECK(piece(0, len, 100, t + 100, 10) == MD7_ERR_OUT_OF_ORDER);     /* it was whole */

    /* Starting again drops what came before. */
    reset();
    CHECK(piece(0, len, 0, t, 100) == MD7_OK);
    CHECK(whole(5, patch_commands[5]) == MD7_OK);
    CHECK(played == 1 && played_patch == 5);
}

static void test_resent(void)
{
    const char *t = patch_commands[0];
    uint16_t len = (uint16_t)strlen(t);
    reset();
    CHECK(piece(0, len, 0, t, 100) == MD7_OK);
    seq--;                                  /* the reply was lost */
    CHECK(piece(0, len, 0, t, 100) == MD7_OK);
    CHECK(piece(0, len, 100, t + 100, len - 100) == MD7_OK);
    seq--;
    CHECK(piece(0, len, 100, t + 100, len - 100) == MD7_OK);
    CHECK(played == 1);
}

static void test_drop(void)
{
    reset();
    CHECK(piece(7, 0, 0, NULL, 0) == MD7_OK);
    CHECK(dropped == 1 && played_patch == 7);
    CHECK(piece(7, 0, 1, NULL, 0) == MD7_ERR_BAD_FORMAT);
    CHECK(piece(7, 0, 0, "v", 1) == MD7_ERR_BAD_FORMAT);
    CHECK(dropped == 1);
}

static void test_hostile(void)
{
    reset();
    CHECK(piece(256, 10, 0, "v1w4a1,,0,", 10) == MD7_ERR_BAD_FORMAT);
    CHECK(piece(0, PATCH_TEXT_MAX + 1, 0, "v", 1) == MD7_ERR_BAD_FORMAT);
    CHECK(piece(0, 16383, 0, "v", 1) == MD7_ERR_BAD_FORMAT);
    CHECK(piece(0, 4, 0, "v1w4a1", 6) == MD7_ERR_BAD_FORMAT);           /* too much */
    CHECK(piece(0, 4, 16383, "v", 1) == MD7_ERR_BAD_FORMAT);
    CHECK(piece(0, 4, 0, NULL, 0) == MD7_ERR_BAD_FORMAT);
    CHECK(whole(0, "S65535Z") == MD7_ERR_BAD_FORMAT);                    /* AMY's reset */
    CHECK(whole(0, "v1L1Z") == MD7_ERR_BAD_FORMAT);                      /* feeds itself */
    CHECK(piece(0, 4, 0, "v1\0Z", 4) == MD7_ERR_BAD_FORMAT);
    static const uint8_t start[5];
    for (size_t n = 0; n <= sizeof(start); n++) {
        seq = seq % 127 + 1;
        CHECK(raw(seq, start, n) == MD7_ERR_BAD_FORMAT);
    }
    CHECK(played == 0 && dropped == 0);

    /* The largest text fills the buffer to its end and no further. */
    static char big[PATCH_TEXT_MAX + 1];
    memset(big, 'v', PATCH_TEXT_MAX);
    CHECK(whole(0, big) == MD7_ERR_BAD_FORMAT);

    /* Anything at all: no crash, and only checked text is played. */
    srand(1);
    for (int i = 0; i < 200000; i++) {
        uint8_t p[40];
        size_t n = (size_t)rand() % sizeof(p);
        for (size_t j = 0; j < n; j++) p[j] = (uint8_t)(rand() & 0x7F);
        if (n > 5) p[1] &= 1, p[3] = 0, p[5] = 0, p[4] &= 0x1F;
        dev.host = (uint8_t)(rand() & 1);
        seq = seq % 127 + 1;
        raw(seq, p, n);
        CHECK(live.have <= PATCH_TEXT_MAX);
    }
    CHECK(played == 0);
}

static void test_unsupported(void)
{
    reset();
    dev.live = NULL;
    CHECK(piece(0, 0, 0, NULL, 0) == MD7_ERR_UNKNOWN_CMD);
    dev.live = &live;
}

int main(void)
{
    test_every_patch();
    test_pieces();
    test_resent();
    test_drop();
    test_hostile();
    test_unsupported();
    printf("test_patch_live: %d checks, %d failures\n", checks, failures);
    return failures != 0;
}
