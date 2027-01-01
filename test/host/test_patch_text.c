/*
 * Host tests for main/patch_text.c. Build and run with `make -C test/host`.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "patch_text.h"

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

/* An exact-size copy, so reading past the end trips the sanitizer. */
static bool ok(uint16_t n, const char *text)
{
    size_t len = strlen(text);
    char *copy = malloc(len ? len : 1);
    memcpy(copy, text, len);
    bool result = patch_text_ok(n, copy, len);
    free(copy);
    return result;
}

static const char *table[PATCH_TEXT_COUNT];
static char *buf;
static int skipped;

static int index_file(const char *text, size_t len)
{
    free(buf);
    buf = malloc(len + 1);
    memcpy(buf, text, len);
    return patch_file_index(buf, len, table, &skipped);
}
#define INDEX(text) index_file(text, strlen(text))

static void test_factory(void)
{
    for (uint16_t n = 0; n < PATCH_TEXT_COUNT; n++) {
        if (!ok(n, patch_commands[n])) fprintf(stderr, "factory patch %u\n", n);
        CHECK(ok(n, patch_commands[n]));
        /* The other kind of patch has another number of oscillators. */
        CHECK(!ok((uint16_t)(n ^ 128), patch_commands[n]));
        CHECK(patch_oscs[n] == (n < 128 ? 6 : 8));
    }
    CHECK(!ok(256, patch_commands[256]));
}

static void test_refused(void)
{
    static const char *const juno[] = {
        "", "Z", "v0", "v0a1", "a1Z", "v0a1Z ", " v0a1Z", "v0a1Z\n",
        /* letters that do something else in AMY */
        "v0S8192Z", "S8192Z", "v0K1Z", "v0uv0w1Z", "zTfoo,9Z", "v0z1Z", "i1Z", "v0i1Z", "v0t5Z",
        "v0D1Z", "v0V1Z", "v0y1Z", "v0r0Z", "v0n60l1Z", "v0H1,2,3Z", "v0j120Z", "h1Z", "M1Z",
        "v0p1Z", "v0s1Z", "v0N1Z", "v0T1Z", "v0X1Z",
        /* oscillators out of range, or feeding themselves or each other */
        "v6a1Z", "v-1a1Z", "vZ", "v0.5a1Z", "v99999999999999a1Z", "v0c6Z", "v0c0Z", "v3c2Z",
        "v0L2Z", "v1L1Z", "v0L6Z", "v0a1v1a1Z",
        /* DX7 letters and waves */
        "v0w8Z", "v0o1Z", "v0O2,3,4,5,6,7Z", "v0I1Z", "v0P1Z", "v0b1Z", "v0w7Z", "v0w11Z",
        /* numbers */
        "v0aZ", "v0a.5Z", "v0a1.Z", "v0a--1Z", "v0a-Z", "v0a1e5Z", "v0a+1Z", "v0a1 Z", "v0a1.2.3Z",
        "v0a1234567Z", "v0a0000000000001Z", "v0a1.0000000000001Z", "v0anan Z", "v0G4.5Z",
        "v0a1,1,1,1,1,1,1,1,1,1Z", "v0R-1Z", "v0R101Z", "v0m-1Z",
        /* envelopes */
        "v0A1Z", "v0A0,1,5Z", "v0A0,,5,1Z", "v0A0.5,1Z", "v0A-1,1Z", "v0A0,1,0,1,0,1,0,1,0,1,0,1,0,1,0,1,0,1Z",
        /* the bus */
        "x1,2Z", "x31,0,0Z", "x1,,0Z", "k1,9999,0.5,0.5Z", "k1,,11Z", "x0,0,0v0a1Z", "v0x0,0,0Z",
    };
    for (size_t i = 0; i < sizeof(juno) / sizeof(juno[0]); i++) {
        if (ok(0, juno[i])) fprintf(stderr, "accepted: %s\n", juno[i]);
        CHECK(!ok(0, juno[i]));
    }
    static const char *const dx7[] = {
        "v8a1Z", "v0c2Z", "x0,0,0Z", "k0Z", "v0F440Z", "v2w8o1O2,3,4,5,6,7Z",
        "v0w8Z", "v0w8o1Z", "v0w8O2,3,4,5,6,7Z", "v0o1O2,3,4,5,6,7Z",     /* half an algorithm */
        "v0w8o0O2,3,4,5,6,7Z", "v0w8o33O2,3,4,5,6,7Z", "v0w8o1O0,3,4,5,6,7Z",
        "v0w8o1O2,3,4,5,6,8Z", "v0w8o1O2,3,4,5,6Z", "v0w8o1O2,,4,5,6,7Z", "v2P2Z", "v0b11Z",
    };
    for (size_t i = 0; i < sizeof(dx7) / sizeof(dx7[0]); i++) {
        if (ok(128, dx7[i])) fprintf(stderr, "accepted: %s\n", dx7[i]);
        CHECK(!ok(128, dx7[i]));
    }
    CHECK(ok(0, "v0a1Z"));
    CHECK(ok(0, "x-15,8,8k1,,0.83,0.5Z"));
    CHECK(ok(128, "v0w8o32O2,3,4,5,6,7Z"));
}

static void test_limits(void)
{
    char text[PATCH_TEXT_MAX + 64] = "";
    for (int i = 0; i < 24; i++) strcat(text, "v0a1Z");
    CHECK(ok(0, text));
    strcat(text, "v0a1Z");
    CHECK(!ok(0, text));

    /* A command must fit AMY's 256-byte buffers. */
    strcpy(text, "v0");
    while (strlen(text) < 252) strcat(text, "a1");
    strcat(text, "a1");
    CHECK(strlen(text) == 254);
    strcat(text, "Z");
    CHECK(ok(0, text));
    strcpy(text + 254, "a1Z");
    CHECK(!ok(0, text));

    text[0] = '\0';
    while (strlen(text) <= PATCH_TEXT_MAX) strcat(text, "v0a1,1,1,1,1,1,1,1,1a1,1,1,1,1,1,1,1,1a1,1,1,1Z");
    CHECK(!ok(0, text));
}

/* Any damage to a good patch is refused or leaves one that passes; it never
 * reads out of bounds. */
static void test_damaged(void)
{
    srand(1);
    for (int round = 0; round < 200000; round++) {
        uint16_t n = (uint16_t)(rand() % PATCH_TEXT_COUNT);
        size_t len = strlen(patch_commands[n]);
        char *copy = malloc(len);
        memcpy(copy, patch_commands[n], len);
        for (int i = rand() % 4; i >= 0; i--) copy[(size_t)rand() % len] = (char)(rand() % 256);
        size_t cut = (size_t)rand() % (len + 1);
        if (patch_text_ok(n, copy, len)) CHECK(!memchr(copy, 'S', len) && !memchr(copy, 'z', len));
        char *tail = malloc(cut ? cut : 1);
        memcpy(tail, copy, cut);
        patch_text_ok(n, tail, cut);
        free(tail);
        free(copy);
    }
}

static void test_file(void)
{
    CHECK(INDEX("MD7-PATCHES 1\n# hello\n\n0 v0a1Z\r\n128 v0a1Z\n007 v0a0.5Z") == 3);
    CHECK(skipped == 0);
    CHECK(table[0] && !strcmp(table[0], "v0a1Z"));
    CHECK(table[128] && !strcmp(table[128], "v0a1Z"));
    CHECK(table[7] && !strcmp(table[7], "v0a0.5Z"));
    CHECK(!table[1]);

    CHECK(INDEX("MD7-PATCHES 1") == 0);
    CHECK(INDEX("MD7-PATCHES 1\r\n") == 0);
    CHECK(INDEX("") == -1);
    CHECK(INDEX("MD7-PATCHES 2\n0 v0a1Z\n") == -1);
    CHECK(INDEX("MD7-PATCHES 10\n0 v0a1Z\n") == -1);
    CHECK(INDEX("0 v0a1Z\n") == -1);
    CHECK(!table[0]);

    /* A bad line costs only itself, and never replaces a good one. */
    CHECK(INDEX("MD7-PATCHES 1\n5 v0a1Z\n5 v0S1Z\n256 v0a1Z\n1000 v0a1Z\n-1 v0a1Z\n6\n6 \nv0a1Z\n"
                "6  v0a1Z\n9 v0a1Z\n") == 2);
    CHECK(skipped == 8);
    CHECK(table[5] && !strcmp(table[5], "v0a1Z"));
    CHECK(table[9] && !table[6]);
    CHECK(INDEX("MD7-PATCHES 1\n5 v0a1Z\n5 v0a0Z\n") == 1);
    CHECK(table[5] && !strcmp(table[5], "v0a0Z"));

    static const char nul[] = "MD7-PATCHES 1\n5 v0a1Z\0S1Z\n6 v0a1Z\n";
    CHECK(index_file(nul, sizeof(nul) - 1) == 1);
    CHECK(!table[5] && table[6]);

    /* Every factory patch in one file. */
    size_t size = 64;
    for (int n = 0; n < PATCH_TEXT_COUNT; n++) size += strlen(patch_commands[n]) + 8;
    CHECK(size < PATCH_FILE_MAX_BYTES);
    char *all = malloc(size);
    size_t at = (size_t)snprintf(all, size, "%s\n", PATCH_TEXT_HEADER);
    for (int n = 0; n < PATCH_TEXT_COUNT; n++) {
        at += (size_t)snprintf(all + at, size - at, "%d %s\n", n, patch_commands[n]);
    }
    CHECK(INDEX(all) == PATCH_TEXT_COUNT);
    for (int n = 0; n < PATCH_TEXT_COUNT; n++) {
        CHECK(table[n] && !strcmp(table[n], patch_commands[n]));
    }
    free(all);
    free(buf);
    buf = NULL;
}

int main(int argc, char **argv)
{
    /* With a file, says what the device would make of it. */
    if (argc > 1) {
        static char file[PATCH_FILE_MAX_BYTES + 1];
        FILE *f = fopen(argv[1], "rb");
        if (!f) return 1;
        size_t n = fread(file, 1, PATCH_FILE_MAX_BYTES, f);
        fclose(f);
        int count = patch_file_index(file, n, table, &skipped);
        printf("%d patches, %d skipped\n", count, skipped);
        return count < 0 || skipped ? 1 : 0;
    }
    test_factory();
    test_refused();
    test_limits();
    test_damaged();
    test_file();
    printf("test_patch_text: %d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
