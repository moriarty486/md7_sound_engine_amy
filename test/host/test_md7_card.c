/*
 * Host tests for md7_card.c, driven through md7_sysex_handle() against a
 * temporary directory: a byte vector for each card command, the write →
 * hash → read → rename → delete round trip, interrupted writes, and hostile
 * input. SHA-256 is implemented here (the device uses its hardware).
 */
#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include <utime.h>

#include "md7_card.h"
#include "md7_wire.h"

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

/* ── SHA-256 ──────────────────────────────────────────────────────────── */

typedef struct {
    uint32_t h[8];
    uint64_t n;
    uint8_t block[64];
} sha_t;

_Static_assert(sizeof(sha_t) <= sizeof(md7_sha256_t), "sha_t fits");

static uint32_t ror(uint32_t v, int n) { return (v >> n) | (v << (32 - n)); }

static void sha_block(sha_t *s)
{
    static const uint32_t k[64] = {
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1,
        0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
        0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786,
        0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
        0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147,
        0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
        0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
        0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
        0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a,
        0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
        0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2 };
    uint32_t w[64], v[8];
    for (int i = 0; i < 16; i++)
        w[i] = (uint32_t)s->block[i * 4] << 24 | (uint32_t)s->block[i * 4 + 1] << 16 |
               (uint32_t)s->block[i * 4 + 2] << 8 | s->block[i * 4 + 3];
    for (int i = 16; i < 64; i++)
        w[i] = w[i - 16] + (ror(w[i - 15], 7) ^ ror(w[i - 15], 18) ^ (w[i - 15] >> 3)) +
               w[i - 7] + (ror(w[i - 2], 17) ^ ror(w[i - 2], 19) ^ (w[i - 2] >> 10));
    memcpy(v, s->h, sizeof(v));
    for (int i = 0; i < 64; i++) {
        uint32_t t1 = v[7] + (ror(v[4], 6) ^ ror(v[4], 11) ^ ror(v[4], 25)) +
                      ((v[4] & v[5]) ^ (~v[4] & v[6])) + k[i] + w[i];
        uint32_t t2 = (ror(v[0], 2) ^ ror(v[0], 13) ^ ror(v[0], 22)) +
                      ((v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]));
        memmove(v + 1, v, 7 * sizeof(v[0]));
        v[4] += t1;
        v[0] = t1 + t2;
    }
    for (int i = 0; i < 8; i++) s->h[i] += v[i];
}

static void sha_start(md7_sha256_t *o)
{
    sha_t *s = (sha_t *)o;
    static const uint32_t h0[8] = { 0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
                                    0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19 };
    memcpy(s->h, h0, sizeof(h0));
    s->n = 0;
}

static void sha_update(md7_sha256_t *o, const uint8_t *data, size_t n)
{
    sha_t *s = (sha_t *)o;
    for (size_t i = 0; i < n; i++) {
        s->block[s->n++ % 64] = data[i];
        if (s->n % 64 == 0) sha_block(s);
    }
}

static void sha_finish(md7_sha256_t *o, uint8_t out[32])
{
    sha_t *s = (sha_t *)o;
    uint64_t bits = s->n * 8;
    uint8_t pad = 0x80;
    sha_update(o, &pad, 1);
    pad = 0;
    while (s->n % 64 != 56) sha_update(o, &pad, 1);
    for (int i = 7; i >= 0; i--) {
        pad = (uint8_t)(bits >> (8 * i));
        sha_update(o, &pad, 1);
    }
    for (int i = 0; i < 32; i++) out[i] = (uint8_t)(s->h[i / 4] >> (24 - 8 * (i % 4)));
}

/* ── A fake device over a temporary directory ─────────────────────────── */

static char root[64];
static bool card_in = true, device_busy;
static uint32_t free_kib = 1000000;
static int begins, ends;

static bool mounted(void *ctx) { (void)ctx; return card_in; }

static bool info(void *ctx, uint32_t *total, uint32_t *fr, uint32_t *serial,
                 char label[MD7_STR_MAX + 1])
{
    (void)ctx;
    *total = 1000000;
    *fr = free_kib;
    *serial = 0x12345678;
    strcpy(label, "MD7");
    return true;
}

static bool sync_begin(void *ctx)
{
    (void)ctx;
    if (device_busy) return false;
    begins++;
    return true;
}

static void sync_end(void *ctx) { (void)ctx; ends++; }

static md7_card_ops_t ops = {
    .root = root, .mounted = mounted, .info = info,
    .sha_start = sha_start, .sha_update = sha_update, .sha_finish = sha_finish,
    .sync_begin = sync_begin, .sync_end = sync_end,
};

static md7_card_t card;
static md7_sysex_session_t sessions[2];
static uint8_t reply[MD7_SYSEX_MAX_MSG];
static size_t reply_len;
static uint8_t seq;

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

static void handle(uint8_t host, const uint8_t *msg, size_t n)
{
    const md7_sysex_device_t dev = { .card = &card, .host = host };
    reply_len = md7_sysex_handle(&sessions[host], &dev, msg, n, reply);
}

/* Sends a request (hex) and checks the reply byte for byte. */
static void expect(int line, const char *request, const char *expected)
{
    uint8_t req[MD7_SYSEX_MAX_MSG], want[MD7_SYSEX_MAX_MSG];
    size_t rn = hex(request, req), wn = hex(expected, want);
    handle(0, req, rn);
    checks++;
    if (reply_len != wn || memcmp(reply, want, wn) != 0) {
        failures++;
        fprintf(stderr, "line %d: got", line);
        for (size_t i = 0; i < reply_len; i++) fprintf(stderr, " %02X", reply[i]);
        fprintf(stderr, "\n");
    }
}
#define EXPECT(req, want) expect(__LINE__, req, want)

/* Request builder: begin(cmd), put_*(&w, …), then send() returns the status. */
static uint8_t msg[MD7_SYSEX_MAX_MSG + 64];
static writer_t w;

static void begin(uint8_t cmd)
{
    seq = (uint8_t)(seq % 127 + 1);
    w = (writer_t){ msg, 0 };
    put_header(&w, seq, cmd);
}

static int send_as(uint8_t host)
{
    msg[w.at++] = 0xF7;
    handle(host, msg, w.at);
    return reply_len >= 9 ? reply[7] : -1;
}

static int send(void) { return send_as(0); }

/* The payload after the status. */
static reader_t payload(void)
{
    return (reader_t){ reply + 8, reply_len - 9, 0, false };
}

static int simple(uint8_t cmd) { begin(cmd); return send(); }

static int one_path(uint8_t cmd, const char *path)
{
    begin(cmd);
    put_str(&w, path);
    return send();
}

static int do_rename(const char *from, const char *to)
{
    begin(MD7_CMD_RENAME);
    put_str(&w, from);
    put_str(&w, to);
    return send();
}

static void digest(const void *data, size_t n, uint8_t out[32])
{
    md7_sha256_t s;
    sha_start(&s);
    sha_update(&s, data, n);
    sha_finish(&s, out);
}

static int write_begin(const char *path, uint32_t size, const uint8_t sha[32])
{
    begin(MD7_CMD_WRITE_BEGIN);
    put_str(&w, path);
    put_u35(&w, size);
    put_packed(&w, sha, 32);
    return send();
}

static int chunk(uint32_t offset, const void *data, size_t n, uint32_t crc)
{
    begin(MD7_CMD_WRITE_CHUNK);
    put_u35(&w, offset);
    put_blob(&w, data, n);
    put_u35(&w, crc);
    return send();
}

static int put_chunk(uint32_t offset, const void *data, size_t n)
{
    return chunk(offset, data, n, md7_crc32(data, n));
}

static int read_at(const char *path, uint32_t offset, uint16_t len, uint8_t *out,
                   size_t *got)
{
    begin(MD7_CMD_READ);
    put_str(&w, path);
    put_u35(&w, offset);
    put_u14(&w, len);
    int status = send();
    if (status == MD7_OK) {
        reader_t r = payload();
        CHECK(get_u35(&r) == offset);
        *got = get_blob(&r, out, MD7_SYSEX_MAX_CHUNK);
        CHECK(get_u35(&r) == md7_crc32(out, *got));
        CHECK(!r.bad && r.at == r.n);
    }
    return status;
}

/* ── Files in the temporary directory ─────────────────────────────────── */

static const char *at(const char *rel)
{
    static char p[4][256];
    static int i;
    i = (i + 1) % 4;
    snprintf(p[i], sizeof(p[i]), "%s/%s", root, rel);
    return p[i];
}

static bool exists(const char *rel) { return access(at(rel), F_OK) == 0; }

static void make_file(const char *rel, const void *data, size_t n)
{
    FILE *f = fopen(at(rel), "wb");
    CHECK(f && fwrite(data, 1, n, f) == n);
    if (f) fclose(f);
}

static bool file_is(const char *rel, const void *data, size_t n)
{
    static uint8_t buf[65536];
    FILE *f = fopen(at(rel), "rb");
    if (!f) return false;
    size_t got = fread(buf, 1, sizeof(buf), f);
    fclose(f);
    return got == n && memcmp(buf, data, n) == 0;
}

static void wipe(const char *dir)
{
    DIR *d = opendir(dir);
    if (!d) return;
    struct dirent *de;
    while ((de = readdir(d))) {
        if (!strcmp(de->d_name, ".") || !strcmp(de->d_name, "..")) continue;
        char p[512];
        snprintf(p, sizeof(p), "%s/%s", dir, de->d_name);
        if (remove(p) != 0) { wipe(p); remove(p); }
    }
    closedir(d);
}

/* An empty card and fresh connections. */
static void reset(void)
{
    wipe(root);
    card_in = true;
    device_busy = false;
    free_kib = 1000000;
    begins = ends = 0;
    seq = 0;
    md7_card_init(&card, &ops);
    md7_sysex_session_reset(&sessions[0]);
    md7_sysex_session_reset(&sessions[1]);
}

/* ── Tests ────────────────────────────────────────────────────────────── */

#define KICK "RIFF\x24\0\0\0WAVE"      /* the 12 bytes of the spec's vectors */
#define KICK_SHA                                                             \
    "50 61 60 7E 27 1F 58 6C 2D 76 4A 44 0B 25 39 4C 12 2C 6C 1C 45 69 34 " \
    "4B 51 5D 03 12 7F 5D 0C 60 08 48 5F 2C 15"
#define KICK_NAME "4B 49 43 4B 2E 57 41 56 00"               /* "KICK.WAV" */
#define SETS_K "53 45 54 53 2F 4B 2E 57 41 56 00"            /* "SETS/K.WAV" */

static void test_vectors(void)
{
    reset();
    EXPECT("F0 7D 4D 37 01 01 20 F7",
           "F0 7D 4D 37 01 01 60 00 01 40 04 3D 00 00 40 04 3D 00 00 "
           "78 2C 51 11 01 4D 44 37 00 F7");

    /* Changes need a sync. */
    EXPECT("F0 7D 4D 37 01 02 26 F7", "F0 7D 4D 37 01 02 66 05 F7");
    EXPECT("F0 7D 4D 37 01 03 2A F7", "F0 7D 4D 37 01 03 6A 00 F7");
    CHECK(begins == 1);

    /* Spec §9: WRITE_BEGIN and WRITE_CHUNK. */
    EXPECT("F0 7D 4D 37 01 06 24 " KICK_NAME " 0C 00 00 00 00 " KICK_SHA " F7",
           "F0 7D 4D 37 01 06 64 00 F7");
    CHECK(exists("KICK.WAV.part") && !exists("KICK.WAV"));
    EXPECT("F0 7D 4D 37 01 07 25 00 00 00 00 00 0C 00 00 52 49 46 46 24 00 00 "
           "00 00 57 41 56 45 71 36 57 42 08 F7",
           "F0 7D 4D 37 01 07 65 00 00 00 00 00 00 F7");
    EXPECT("F0 7D 4D 37 01 08 26 F7", "F0 7D 4D 37 01 08 66 00 F7");
    CHECK(file_is("KICK.WAV", KICK, 12) && !exists("KICK.WAV.part"));

    EXPECT("F0 7D 4D 37 01 09 22 " KICK_NAME " F7",
           "F0 7D 4D 37 01 09 62 00 " KICK_SHA " F7");
    EXPECT("F0 7D 4D 37 01 0A 23 " KICK_NAME " 00 00 00 00 00 0C 00 F7",
           "F0 7D 4D 37 01 0A 63 00 00 00 00 00 00 0C 00 00 52 49 46 46 24 00 00 "
           "00 00 57 41 56 45 71 36 57 42 08 F7");
    EXPECT("F0 7D 4D 37 01 0B 29 " KICK_NAME " " SETS_K " F7",
           "F0 7D 4D 37 01 0B 69 00 F7");
    CHECK(file_is("SETS/K.WAV", KICK, 12) && !exists("KICK.WAV"));
    EXPECT("F0 7D 4D 37 01 0C 28 " SETS_K " F7", "F0 7D 4D 37 01 0C 68 00 F7");
    CHECK(!exists("SETS/K.WAV"));

    EXPECT("F0 7D 4D 37 01 0D 27 F7", "F0 7D 4D 37 01 0D 67 00 F7");
    EXPECT("F0 7D 4D 37 01 0E 2B F7", "F0 7D 4D 37 01 0E 6B 00 F7");
    CHECK(ends == 1);
    EXPECT("F0 7D 4D 37 01 0F 2B F7", "F0 7D 4D 37 01 0F 6B 05 F7");
    CHECK(ends == 1);

    /* Spec §9: LIST "SETS" with one 300-byte file, date-time 0. */
    static const uint8_t zeros[300];
    make_file("SETS/A.JSON", zeros, sizeof(zeros));
    struct utimbuf epoch = { 0, 0 };
    CHECK(utime(at("SETS/A.JSON"), &epoch) == 0);
    EXPECT("F0 7D 4D 37 01 05 21 53 45 54 53 00 00 00 F7",
           "F0 7D 4D 37 01 05 61 00 01 00 01 00 2C 02 00 00 00 00 00 00 00 00 "
           "41 2E 4A 53 4F 4E 00 F7");

    uint8_t n[MD7_SYSEX_MAX_MSG], want[MD7_SYSEX_MAX_MSG];
    size_t wn = hex("F0 7D 4D 37 01 00 73 53 45 54 53 2F 41 00 F7", want);
    CHECK(md7_card_changed_notice("SETS/A", n) == wn && !memcmp(n, want, wn));
    wn = hex("F0 7D 4D 37 01 00 73 00 F7", want);
    CHECK(md7_card_changed_notice("", n) == wn && !memcmp(n, want, wn));
    CHECK(md7_card_changed_notice("caf\xC3\xA9.wav", n) == wn && !memcmp(n, want, wn));
    wn = hex("F0 7D 4D 37 01 00 74 02 F7", want);
    CHECK(md7_sync_state_notice(2, n) == wn && !memcmp(n, want, wn));
}

static void test_round_trip(void)
{
    static uint8_t data[2000], back[2000], out[MD7_SYSEX_MAX_CHUNK];
    for (size_t i = 0; i < sizeof(data); i++) data[i] = (uint8_t)(i * 31 + (i >> 8));
    uint8_t sha[32];
    digest(data, sizeof(data), sha);

    reset();
    CHECK(simple(MD7_CMD_SYNC_BEGIN) == MD7_OK);
    CHECK(write_begin("SETS/a.wav", sizeof(data), sha) == MD7_OK);
    CHECK(write_begin("b.wav", 1, sha) == MD7_ERR_BUSY);
    for (size_t o = 0; o < sizeof(data); o += MD7_SYSEX_MAX_CHUNK) {
        size_t n = sizeof(data) - o < MD7_SYSEX_MAX_CHUNK ? sizeof(data) - o : MD7_SYSEX_MAX_CHUNK;
        CHECK(put_chunk((uint32_t)o, data + o, n) == MD7_OK);
        /* The same bytes again (a repeat), and again with a new seq (a
         * retry): answered, not written twice. */
        handle(0, msg, w.at);
        CHECK(reply[7] == MD7_OK);
        CHECK(put_chunk((uint32_t)o, data + o, n) == MD7_OK);
    }
    CHECK(simple(MD7_CMD_WRITE_END) == MD7_OK);
    CHECK(file_is("SETS/a.wav", data, sizeof(data)));

    CHECK(one_path(MD7_CMD_HASH, "SETS/a.wav") == MD7_OK);
    reader_t r = payload();
    uint8_t got_sha[32];
    get_packed(&r, got_sha, 32);
    CHECK(!r.bad && r.at == r.n && !memcmp(got_sha, sha, 32));

    size_t total = 0, got = 0;
    do {
        CHECK(read_at("SETS/a.wav", (uint32_t)total, MD7_SYSEX_MAX_CHUNK, out, &got) == MD7_OK);
        memcpy(back + total, out, got);
        total += got;
    } while (got);
    CHECK(total == sizeof(data) && !memcmp(back, data, total));
    CHECK(read_at("SETS/a.wav", 100, 10, out, &got) == MD7_OK && got == 10 &&
          !memcmp(out, data + 100, 10));                    /* seeking back */
    CHECK(read_at("SETS/a.wav", sizeof(data) + 1, 1, out, &got) == MD7_ERR_BAD_FORMAT);
    CHECK(read_at("nope", 0, 1, out, &got) == MD7_ERR_NOT_FOUND);
    CHECK(read_at("SETS", 0, 1, out, &got) == MD7_ERR_NOT_FOUND);
    CHECK(read_at("SETS/a.wav", 0, MD7_SYSEX_MAX_CHUNK + 1, out, &got) == MD7_ERR_BAD_FORMAT);

    /* Writing over an existing file, then renaming over one (the manifest). */
    make_file("load_info.json", "old", 3);
    digest("new!", 4, sha);
    CHECK(write_begin("load_info.new", 4, sha) == MD7_OK);
    CHECK(put_chunk(0, "new!", 4) == MD7_OK);
    CHECK(simple(MD7_CMD_WRITE_END) == MD7_OK);
    CHECK(do_rename("load_info.new", "load_info.json") == MD7_OK);
    CHECK(file_is("load_info.json", "new!", 4) && !exists("load_info.new"));
    CHECK(do_rename("load_info.json", "load_info.json") == MD7_OK);
    CHECK(do_rename("load_info.json", "LOAD_INFO.JSON") == MD7_OK);
    CHECK(file_is("LOAD_INFO.JSON", "new!", 4));
    CHECK(do_rename("gone", "x") == MD7_ERR_NOT_FOUND);
    CHECK(do_rename("LOAD_INFO.JSON", "SETS") == MD7_ERR_INVALID_PATH);
    CHECK(one_path(MD7_CMD_DELETE, "LOAD_INFO.JSON") == MD7_OK);
    CHECK(one_path(MD7_CMD_DELETE, "LOAD_INFO.JSON") == MD7_ERR_NOT_FOUND);

    /* An empty file needs no chunk. */
    digest("", 0, sha);
    CHECK(write_begin("empty", 0, sha) == MD7_OK);
    CHECK(simple(MD7_CMD_WRITE_END) == MD7_OK && file_is("empty", "", 0));
    CHECK(simple(MD7_CMD_SYNC_END) == MD7_OK && begins == 1 && ends == 1);
}

static void test_list_paging(void)
{
    reset();
    for (int i = 0; i < 100; i++) {
        char name[64];
        snprintf(name, sizeof(name), "sample-with-a-long-name-%03d.wav", i);
        make_file(name, "x", 1);
    }
    CHECK(mkdir(at("SETS"), 0777) == 0);
    make_file("caf\xC3\xA9.wav", "x", 1);                 /* not a str: left out */

    static bool seen[101];
    memset(seen, 0, sizeof(seen));
    unsigned first = 0, total = 0, pages = 0;
    do {
        begin(MD7_CMD_LIST);
        put_str(&w, "");
        put_u14(&w, (uint16_t)first);
        CHECK(send() == MD7_OK && reply_len <= MD7_SYSEX_MAX_MSG);
        reader_t r = payload();
        total = get_u14(&r);
        unsigned count = get_u7(&r);
        for (unsigned i = 0; i < count; i++) {
            uint8_t kind = get_u7(&r);
            uint32_t size = get_u35(&r);
            uint32_t when = get_u35(&r);
            char name[MD7_STR_MAX + 1];
            get_str(&r, name);
            int idx = kind ? 100 : atoi(name + strlen("sample-with-a-long-name-"));
            CHECK(!seen[idx] && size == (kind ? 0u : 1u) && when != 0);
            seen[idx] = true;
        }
        CHECK(!r.bad && r.at == r.n && count > 0);
        first += count;
        pages++;
        if (!count) break;
    } while (first < total);
    CHECK(total == 101 && first == 101 && pages > 1);

    begin(MD7_CMD_LIST);
    put_str(&w, "");
    put_u14(&w, 500);
    CHECK(send() == MD7_OK && reply_len == 12);       /* total, then none */
    begin(MD7_CMD_LIST);
    put_str(&w, "missing");
    put_u14(&w, 0);
    CHECK(send() == MD7_ERR_NOT_FOUND);
    begin(MD7_CMD_LIST);
    put_str(&w, "sample-with-a-long-name-000.wav");
    put_u14(&w, 0);
    CHECK(send() == MD7_ERR_NOT_FOUND);
}

/* Starts a 6-byte write of "abcdef" to x.wav (holding "old") and sends half. */
static void half_write(void)
{
    uint8_t sha[32];
    digest("abcdef", 6, sha);
    reset();
    make_file("x.wav", "old", 3);
    CHECK(simple(MD7_CMD_SYNC_BEGIN) == MD7_OK);
    md7_card_heard(&card, 0, 1000);
    CHECK(write_begin("x.wav", 6, sha) == MD7_OK);
    CHECK(put_chunk(0, "abc", 3) == MD7_OK);
    CHECK(exists("x.wav.part"));
}

static bool untouched(void)
{
    return file_is("x.wav", "old", 3) && !exists("x.wav.part");
}

static void test_interrupted(void)
{
    half_write();                             /* the open part file is off limits */
    CHECK(one_path(MD7_CMD_DELETE, "x.wav.part") == MD7_ERR_BUSY);
    CHECK(do_rename("x.wav.part", "y") == MD7_ERR_BUSY && exists("x.wav.part"));
    CHECK(simple(MD7_CMD_WRITE_ABORT) == MD7_OK && untouched());
    CHECK(put_chunk(3, "def", 3) == MD7_ERR_OUT_OF_ORDER);
    CHECK(simple(MD7_CMD_WRITE_END) == MD7_ERR_OUT_OF_ORDER && untouched());

    half_write();
    CHECK(simple(MD7_CMD_SYNC_END) == MD7_OK && untouched() && ends == 1);

    half_write();                                    /* short of its size */
    CHECK(simple(MD7_CMD_WRITE_END) == MD7_ERR_HASH_MISMATCH && untouched());

    half_write();                                    /* the wrong contents */
    CHECK(put_chunk(3, "xyz", 3) == MD7_OK);
    CHECK(simple(MD7_CMD_WRITE_END) == MD7_ERR_HASH_MISMATCH && untouched());

    half_write();                                    /* the host goes quiet */
    CHECK(md7_card_tick(&card, 1000 + MD7_HOST_TIMEOUT_MS - 1) == -1);
    md7_card_heard(&card, 1, 9000);                  /* another host: no help */
    CHECK(md7_card_tick(&card, 1000 + MD7_HOST_TIMEOUT_MS) == 0);
    CHECK(untouched() && ends == 1);
    CHECK(put_chunk(3, "def", 3) == MD7_ERR_NOT_SYNCING);
    CHECK(md7_card_tick(&card, 99000) == -1 && ends == 1);

    half_write();                                    /* cancelled by a key */
    CHECK(md7_card_cancel(&card) == 0 && untouched() && ends == 1);
    CHECK(md7_card_cancel(&card) == -1);
    CHECK(put_chunk(3, "def", 3) == MD7_ERR_CANCELLED);
    CHECK(one_path(MD7_CMD_DELETE, "x.wav") == MD7_ERR_CANCELLED);
    CHECK(simple(MD7_CMD_SYNC_END) == MD7_ERR_CANCELLED);
    CHECK(simple(MD7_CMD_SYNC_END) == MD7_ERR_NOT_SYNCING && ends == 1);
    CHECK(simple(MD7_CMD_SYNC_BEGIN) == MD7_OK && begins == 2);

    half_write();                                    /* starting over */
    CHECK(simple(MD7_CMD_SYNC_BEGIN) == MD7_OK && begins == 1 && untouched());

    /* A power cut leaves parts behind; the next sync removes them. */
    reset();
    make_file("a.wav.part", "x", 1);
    CHECK(mkdir(at("SETS"), 0777) == 0);
    make_file("SETS/b.PART", "x", 1);
    make_file("keep.wav", "x", 1);
    CHECK(simple(MD7_CMD_SYNC_BEGIN) == MD7_OK);
    CHECK(!exists("a.wav.part") && !exists("SETS/b.PART") && exists("keep.wav"));
}

static void test_hostile(void)
{
    static const char *const bad_paths[] = {
        "/etc/passwd", "../x", "a/../x", "SETS/..", "..", "a\\b", "C:x", "SETS/C:x",
        "a//b", "SETS/", "./x", "a/./b", "x.", "x ", "SETS./x", "a*", "a?", "a|b",
        "a<b", "a>b", "a\"b", "",
    };
    static const char *const read_only[] = {
        "other/x", "SETS/deeper/x", "SETS2/x", "SETS", "sets",
    };
    uint8_t sha[32], out[MD7_SYSEX_MAX_CHUNK];
    size_t got;
    digest("a", 1, sha);

    reset();
    make_file("keep", "x", 1);
    CHECK(mkdir(at("other"), 0777) == 0);
    make_file("other/x", "x", 1);
    CHECK(simple(MD7_CMD_SYNC_BEGIN) == MD7_OK);
    for (size_t i = 0; i < sizeof(bad_paths) / sizeof(*bad_paths); i++) {
        const char *p = bad_paths[i];
        CHECK(write_begin(p, 1, sha) == MD7_ERR_INVALID_PATH);
        CHECK(one_path(MD7_CMD_DELETE, p) == MD7_ERR_INVALID_PATH);
        CHECK(do_rename("keep", p) == MD7_ERR_INVALID_PATH);
        CHECK(do_rename(p, "keep2") == MD7_ERR_INVALID_PATH);
        CHECK(one_path(MD7_CMD_HASH, p) == MD7_ERR_INVALID_PATH);
        CHECK(read_at(p, 0, 1, out, &got) == MD7_ERR_INVALID_PATH);
    }
    for (size_t i = 0; i < sizeof(read_only) / sizeof(*read_only); i++) {
        CHECK(write_begin(read_only[i], 1, sha) == MD7_ERR_INVALID_PATH);
        CHECK(one_path(MD7_CMD_DELETE, read_only[i]) == MD7_ERR_INVALID_PATH);
        CHECK(do_rename("keep", read_only[i]) == MD7_ERR_INVALID_PATH);
    }
    CHECK(do_rename("other/x", "y") == MD7_ERR_INVALID_PATH);
    CHECK(one_path(MD7_CMD_HASH, "other/x") == MD7_OK);       /* reading is fine */
    CHECK(write_begin("a.part", 1, sha) == MD7_ERR_INVALID_PATH);
    CHECK(do_rename("keep", "a.PART") == MD7_ERR_INVALID_PATH);
    CHECK(one_path(MD7_CMD_DELETE, "other") == MD7_ERR_INVALID_PATH);
    CHECK(exists("keep") && exists("other/x") && !exists("keep2"));

    /* Strings: 64 characters, no terminator, control and non-ASCII bytes. */
    char name[80];
    memset(name, 'a', sizeof(name));
    name[MD7_STR_MAX + 1] = '\0';
    CHECK(one_path(MD7_CMD_HASH, name) == MD7_ERR_BAD_FORMAT);
    name[MD7_STR_MAX] = '\0';
    CHECK(one_path(MD7_CMD_HASH, name) == MD7_ERR_NOT_FOUND);
    begin(MD7_CMD_HASH);
    put_u7(&w, 'a');
    CHECK(send() == MD7_ERR_BAD_FORMAT);
    CHECK(one_path(MD7_CMD_HASH, "a\x01") == MD7_ERR_BAD_FORMAT);
    CHECK(one_path(MD7_CMD_HASH, "a\x7F") == MD7_ERR_BAD_FORMAT);
    begin(MD7_CMD_HASH);
    put_str(&w, "keep");
    put_u7(&w, 0);                                           /* trailing byte */
    CHECK(send() == MD7_ERR_BAD_FORMAT);

    /* Sizes. */
    free_kib = 1024 + 1;
    CHECK(write_begin("big", 1025, sha) == MD7_ERR_NO_SPACE);
    CHECK(write_begin("big", 0xFFFFFFFFu, sha) == MD7_ERR_NO_SPACE);
    CHECK(write_begin("fits", 1024, sha) == MD7_OK);
    CHECK(simple(MD7_CMD_WRITE_ABORT) == MD7_OK);
    free_kib = 1000000;

    /* Chunks. */
    CHECK(write_begin("c", 4, sha) == MD7_OK);
    CHECK(chunk(0, "ab", 2, md7_crc32((const uint8_t *)"ab", 2) ^ 1) == MD7_ERR_BAD_CRC);
    CHECK(put_chunk(2, "cd", 2) == MD7_ERR_OUT_OF_ORDER);
    CHECK(put_chunk(0, "abcde", 5) == MD7_ERR_BAD_FORMAT);        /* past size */
    CHECK(put_chunk(0, "", 0) == MD7_ERR_BAD_FORMAT);
    CHECK(put_chunk(0, "ab", 2) == MD7_OK);
    CHECK(put_chunk(0, "zz", 2) == MD7_ERR_OUT_OF_ORDER);   /* not the retry */
    CHECK(put_chunk(2, "cde", 3) == MD7_ERR_BAD_FORMAT);
    static const uint8_t big[MD7_SYSEX_MAX_CHUNK + 1];
    CHECK(put_chunk(2, big, sizeof(big)) == MD7_ERR_BAD_FORMAT);
    begin(MD7_CMD_WRITE_CHUNK);                             /* truncated blob */
    put_u35(&w, 2);
    put_u14(&w, 384);
    put_u7(&w, 0);
    put_u7(&w, 'c');
    CHECK(send() == MD7_ERR_BAD_FORMAT);
    begin(MD7_CMD_WRITE_BEGIN);                             /* truncated hash */
    put_str(&w, "d");
    put_u35(&w, 1);
    put_packed(&w, sha, 16);
    CHECK(send() == MD7_ERR_BAD_FORMAT);
    CHECK(simple(MD7_CMD_WRITE_ABORT) == MD7_OK && !exists("c.part"));

    /* A second connection. */
    begin(MD7_CMD_SYNC_BEGIN);
    CHECK(send_as(1) == MD7_ERR_BUSY);
    begin(MD7_CMD_SYNC_END);
    CHECK(send_as(1) == MD7_ERR_NOT_SYNCING);
    begin(MD7_CMD_DELETE);
    put_str(&w, "keep");
    CHECK(send_as(1) == MD7_ERR_NOT_SYNCING && exists("keep"));

    /* A device that is recording refuses to sync; no card. */
    reset();
    device_busy = true;
    CHECK(simple(MD7_CMD_SYNC_BEGIN) == MD7_ERR_BUSY);
    device_busy = false;
    card_in = false;
    CHECK(simple(MD7_CMD_SYNC_BEGIN) == MD7_ERR_NO_CARD && begins == 0);
    CHECK(one_path(MD7_CMD_HASH, "keep") == MD7_ERR_NO_CARD);
    CHECK(simple(MD7_CMD_CARD_INFO) == MD7_OK && reply[8] == 0);
}

/* Random requests in and out of a sync: nothing overruns (ASan), nothing
 * escapes the root, and every reply is well formed. */
static void test_fuzz(void)
{
    static const char *const names[] = {
        "a", "b", "SETS/a", "SETS", "x/..", "../up", "a.part", "",
    };
    reset();
    srand(7);
    for (int round = 0; round < 30000; round++) {
        uint8_t cmd = (uint8_t)(0x20 + rand() % 12);
        if (round % 40 == 0) simple(MD7_CMD_SYNC_BEGIN);
        if (cmd == MD7_CMD_SYNC_END && rand() % 8) cmd = MD7_CMD_WRITE_CHUNK;
        begin(cmd);
        if (rand() % 2) {                                    /* noise */
            int n = rand() % (MD7_SYSEX_MAX_MSG - 8);
            for (int i = 0; i < n; i++) put_u7(&w, (uint8_t)rand());
        } else {                                             /* nearly right */
            put_str(&w, names[rand() % 8]);
            int n = rand() % 50;
            for (int i = 0; i < n; i++) put_u7(&w, (uint8_t)(rand() % 3));
        }
        send_as((uint8_t)(rand() % 10 == 0));
        CHECK(reply_len >= 9 && reply_len <= MD7_SYSEX_MAX_MSG &&
              reply[reply_len - 1] == 0xF7);
    }
    CHECK(access(at("../up"), F_OK) != 0);
}

int main(void)
{
    setenv("TZ", "UTC", 1);
    snprintf(root, sizeof(root), "/tmp/md7_card_XXXXXX");
    if (!mkdtemp(root)) { perror("mkdtemp"); return 1; }

    uint8_t abc[32];
    digest("abc", 3, abc);
    CHECK(abc[0] == 0xBA && abc[1] == 0x78 && abc[31] == 0xAD);

    test_vectors();
    test_round_trip();
    test_list_paging();
    test_interrupted();
    test_hostile();
    test_fuzz();

    md7_card_cancel(&card);
    wipe(root);
    rmdir(root);
    if (failures) {
        fprintf(stderr, "%d of %d checks failed\n", failures, checks);
        return 1;
    }
    printf("md7_card: %d checks passed\n", checks);
    return 0;
}
