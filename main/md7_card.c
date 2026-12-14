/*
 * md7_card.c — see md7_card.h.
 */
#include "md7_card.h"
#include "md7_wire.h"

#include <dirent.h>
#include <errno.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#define FULL_PATH_MAX  256
#define PART_SUFFIX    ".part"
#define SETS_DIR       "SETS"

/* ── Paths (§6.4) ─────────────────────────────────────────────────────── */

/* A relative path under the card root that FAT will take as written: no
 * component it would trim ("x." and "x " both become "x") or refuse. */
static bool path_ok(const char *p)
{
    if (!p[0] || p[0] == '/' || strstr(p, "..") || strpbrk(p, "\\:*?\"<>|"))
        return false;
    for (const char *s = p;;) {
        size_t n = strcspn(s, "/");
        if (n == 0 || s[n - 1] == '.' || s[n - 1] == ' ') return false;
        if (!s[n]) return true;
        s += n + 1;
    }
}

static bool ends_with_part(const char *p)
{
    size_t n = strlen(p), s = sizeof(PART_SUFFIX) - 1;
    return n >= s && strcasecmp(p + n - s, PART_SUFFIX) == 0;
}

static bool in_sets(const char *p)
{
    return strncasecmp(p, SETS_DIR "/", sizeof(SETS_DIR)) == 0;
}

/* Writes are allowed to files directly in the root or in SETS/. */
static bool writable(const char *p)
{
    if (!path_ok(p)) return false;
    if (in_sets(p)) return !strchr(p + sizeof(SETS_DIR), '/');
    return !strchr(p, '/') && strcasecmp(p, SETS_DIR) != 0;
}

static void full_path(const md7_card_t *c, const char *rel, const char *suffix,
                      char out[FULL_PATH_MAX])
{
    snprintf(out, FULL_PATH_MAX, "%s%s%s%s", c->ops->root, rel[0] ? "/" : "",
             rel, suffix);
}

/* FAT has no mkdir command here: SETS/ appears with its first file. */
static void make_parent(const md7_card_t *c, const char *rel)
{
    if (!in_sets(rel)) return;
    char dir[FULL_PATH_MAX];
    full_path(c, SETS_DIR, "", dir);
    mkdir(dir, 0777);
}

/* Replaces `to` with `from`. FatFs refuses to rename over a file. */
static bool replace_file(const char *from, const char *to, bool same_name)
{
    struct stat st;
    if (!same_name && stat(to, &st) == 0 && S_ISREG(st.st_mode) && remove(to) != 0)
        return false;
    return rename(from, to) == 0;
}

/* ── State ────────────────────────────────────────────────────────────── */

void md7_card_init(md7_card_t *c, const md7_card_ops_t *ops)
{
    memset(c, 0, sizeof(*c));
    c->ops = ops;
}

static void close_read(md7_card_t *c)
{
    if (c->rfile) fclose(c->rfile);
    c->rfile = NULL;
    c->rpath[0] = '\0';
}

/* Abandons the open write, leaving the card as it was. */
static void drop_write(md7_card_t *c)
{
    if (!c->wfile) return;
    fclose(c->wfile);
    c->wfile = NULL;
    char part[FULL_PATH_MAX];
    full_path(c, c->wpath, PART_SUFFIX, part);
    remove(part);
}

/* Parts left by a power cut or a reset. */
static void remove_stale_parts(const md7_card_t *c, const char *rel)
{
    char dir[FULL_PATH_MAX];
    full_path(c, rel, "", dir);
    DIR *d = opendir(dir);
    if (!d) return;
    struct dirent *de;
    while ((de = readdir(d))) {
        if (!ends_with_part(de->d_name)) continue;
        char file[FULL_PATH_MAX];
        if (snprintf(file, sizeof(file), "%s/%s", dir, de->d_name) >= (int)sizeof(file))
            continue;
        struct stat st;
        if (stat(file, &st) == 0 && S_ISREG(st.st_mode)) remove(file);
    }
    closedir(d);
}

static void end_sync(md7_card_t *c)
{
    if (!c->owner) return;
    drop_write(c);
    close_read(c);
    c->owner = 0;
    c->ops->sync_end(c->ops->ctx);
}

void md7_card_heard(md7_card_t *c, uint8_t host, uint32_t now_ms)
{
    if (c->owner == host + 1) c->owner_heard_ms = now_ms;
    if (c->read_touched) {
        c->read_used_ms = now_ms;
        c->read_touched = false;
    }
}

int md7_card_tick(md7_card_t *c, uint32_t now_ms)
{
    if (c->rfile && !c->read_touched && now_ms - c->read_used_ms >= MD7_HOST_TIMEOUT_MS)
        close_read(c);
    if (!c->owner || now_ms - c->owner_heard_ms < MD7_HOST_TIMEOUT_MS) return -1;
    int host = c->owner - 1;
    end_sync(c);
    return host;
}

int md7_card_cancel(md7_card_t *c)
{
    if (!c->owner) return -1;
    int host = c->owner - 1;
    c->cancelled = c->owner;
    end_sync(c);
    return host;
}

/* ── Reading ──────────────────────────────────────────────────────────── */

/* Keeps only what a str can carry. */
static void ascii_only(char *s)
{
    for (; *s; s++) if ((uint8_t)*s < 0x20 || (uint8_t)*s > 0x7E) *s = '?';
}

static uint8_t card_info(md7_card_t *c, writer_t *w)
{
    uint32_t total = 0, free_kib = 0, serial = 0;
    char label[MD7_STR_MAX + 1] = "";
    bool mounted = c->ops->mounted(c->ops->ctx);
    if (mounted && !c->ops->info(c->ops->ctx, &total, &free_kib, &serial, label))
        return MD7_ERR_IO;
    label[MD7_STR_MAX] = '\0';
    ascii_only(label);
    put_u7(w, mounted);
    put_u35(w, total);
    put_u35(w, free_kib);
    put_u35(w, serial);
    put_str(w, label);
    return MD7_OK;
}

/* FAT date (high half) and time, from the file's local modification time. */
static uint32_t fat_time(time_t t)
{
    struct tm tm;
    if (!localtime_r(&t, &tm) || tm.tm_year < 80 || tm.tm_year > 80 + 127) return 0;
    return ((uint32_t)(tm.tm_year - 80) << 25) | ((uint32_t)(tm.tm_mon + 1) << 21) |
           ((uint32_t)tm.tm_mday << 16) | ((uint32_t)tm.tm_hour << 11) |
           ((uint32_t)tm.tm_min << 5) | ((uint32_t)tm.tm_sec / 2);
}

/* A name the protocol's str can carry. */
static bool listable(const char *name)
{
    if (strcmp(name, ".") == 0 || strcmp(name, "..") == 0) return false;
    size_t n = 0;
    for (; name[n]; n++) {
        if (n >= MD7_STR_MAX || (uint8_t)name[n] < 0x20 || (uint8_t)name[n] > 0x7E)
            return false;
    }
    return n > 0;
}

static uint8_t list_dir(md7_card_t *c, const char *rel, uint16_t first, writer_t *w)
{
    if (rel[0] && !path_ok(rel)) return MD7_ERR_INVALID_PATH;
    char dir[FULL_PATH_MAX];
    full_path(c, rel, "", dir);
    DIR *d = opendir(dir);
    if (!d) return (errno == ENOENT || errno == ENOTDIR) ? MD7_ERR_NOT_FOUND : MD7_ERR_IO;

    size_t head = w->at;           /* u14 total, u7 count: filled in below */
    w->at += 3;
    unsigned total = 0, count = 0;
    bool full = false;
    struct dirent *de;
    while (total < 0x3FFF && (de = readdir(d))) {
        const char *name = de->d_name;
        if (!listable(name)) continue;
        /* Only entries that go in this page are looked up: on FatFs each
         * stat scans the folder again. */
        if (total < first || full) { total++; continue; }
        char file[FULL_PATH_MAX];
        if (snprintf(file, sizeof(file), "%s/%s", dir, name) >= (int)sizeof(file))
            continue;
        struct stat st;
        if (stat(file, &st) != 0) continue;
        total++;
        size_t need = 1 + 5 + 5 + strlen(name) + 1;
        if (w->at + need + 1 > MD7_SYSEX_MAX_MSG || count == 127) {   /* +1: F7 */
            full = true;
            continue;
        }
        bool is_dir = S_ISDIR(st.st_mode);
        uint64_t size = is_dir ? 0 : (uint64_t)st.st_size;
        put_u7(w, is_dir);
        put_u35(w, size > UINT32_MAX ? UINT32_MAX : (uint32_t)size);
        put_u35(w, fat_time(st.st_mtime));
        put_str(w, name);
        count++;
    }
    closedir(d);

    writer_t h = { w->p, head };
    put_u14(&h, (uint16_t)total);
    put_u7(&h, (uint8_t)count);
    return MD7_OK;
}

/* Opens a regular file under the card root. */
static uint8_t open_file(const md7_card_t *c, const char *rel, FILE **f, uint32_t *size)
{
    if (!path_ok(rel)) return MD7_ERR_INVALID_PATH;
    char file[FULL_PATH_MAX];
    full_path(c, rel, "", file);
    struct stat st;
    if (stat(file, &st) != 0 || !S_ISREG(st.st_mode)) return MD7_ERR_NOT_FOUND;
    *f = fopen(file, "rb");
    if (!*f) return MD7_ERR_IO;
    setvbuf(*f, NULL, _IOFBF, 4096);
    if (size) *size = (uint64_t)st.st_size > UINT32_MAX ? UINT32_MAX : (uint32_t)st.st_size;
    return MD7_OK;
}

static uint8_t hash_file(md7_card_t *c, const char *rel, writer_t *w)
{
    static uint8_t buf[4096];
    static md7_sha256_t sha;
    FILE *f;
    uint8_t status = open_file(c, rel, &f, NULL);
    if (status != MD7_OK) return status;
    c->ops->sha_start(&sha);
    size_t n;
    while ((n = fread(buf, 1, sizeof(buf), f)) > 0) c->ops->sha_update(&sha, buf, n);
    bool failed = ferror(f);
    fclose(f);
    uint8_t digest[32];
    c->ops->sha_finish(&sha, digest);
    if (failed) return MD7_ERR_IO;
    put_packed(w, digest, sizeof(digest));
    return MD7_OK;
}

static uint8_t read_file(md7_card_t *c, const char *rel, uint32_t offset,
                         uint16_t len, writer_t *w)
{
    static uint8_t chunk[MD7_SYSEX_MAX_CHUNK];
    if (len > MD7_SYSEX_MAX_CHUNK) return MD7_ERR_BAD_FORMAT;

    /* Offset 0 is a new transfer: reopen, in case the file has changed. */
    if (!c->rfile || offset == 0 || strcmp(c->rpath, rel) != 0) {
        close_read(c);
        uint8_t status = open_file(c, rel, &c->rfile, &c->rsize);
        if (status != MD7_OK) return status;
        strcpy(c->rpath, rel);
        c->rpos = 0;
    }
    c->read_touched = true;
    if (offset > c->rsize) return MD7_ERR_BAD_FORMAT;

    size_t want = c->rsize - offset < len ? c->rsize - offset : len;
    if (offset != c->rpos && fseek(c->rfile, (long)offset, SEEK_SET) != 0) {
        close_read(c);
        return MD7_ERR_IO;
    }
    size_t got = fread(chunk, 1, want, c->rfile);
    if (got < want && ferror(c->rfile)) {
        close_read(c);
        return MD7_ERR_IO;
    }
    c->rpos = offset + (uint32_t)got;
    put_u35(w, offset);
    put_blob(w, chunk, got);
    put_u35(w, md7_crc32(chunk, got));
    return MD7_OK;
}

/* ── Changing the card ────────────────────────────────────────────────── */

static uint8_t write_begin(md7_card_t *c, const char *rel, uint32_t size,
                           const uint8_t sha[32])
{
    if (c->wfile) return MD7_ERR_BUSY;
    if (!writable(rel) || ends_with_part(rel)) return MD7_ERR_INVALID_PATH;

    char file[FULL_PATH_MAX];
    full_path(c, rel, "", file);
    struct stat st;
    if (stat(file, &st) == 0 && !S_ISREG(st.st_mode)) return MD7_ERR_INVALID_PATH;

    uint32_t total, free_kib, serial;
    char label[MD7_STR_MAX + 1];
    if (!c->ops->info(c->ops->ctx, &total, &free_kib, &serial, label)) return MD7_ERR_IO;
    if ((uint64_t)size + MD7_CARD_RESERVE > (uint64_t)free_kib * 1024) return MD7_ERR_NO_SPACE;

    make_parent(c, rel);
    full_path(c, rel, PART_SUFFIX, file);
    close_read(c);
    c->wfile = fopen(file, "wb");
    if (!c->wfile) return MD7_ERR_IO;
    setvbuf(c->wfile, NULL, _IOFBF, 8192);    /* chunks are under a sector */
    strcpy(c->wpath, rel);
    c->wsize = size;
    c->wdone = 0;
    c->has_last = false;
    memcpy(c->wsha_want, sha, 32);
    c->ops->sha_start(&c->wsha);
    return MD7_OK;
}

static uint8_t write_chunk(md7_card_t *c, uint32_t offset, const uint8_t *data,
                           size_t n, uint32_t crc, writer_t *w)
{
    if (!c->wfile) return MD7_ERR_OUT_OF_ORDER;
    if (md7_crc32(data, n) != crc) return MD7_ERR_BAD_CRC;
    if (c->has_last && offset == c->last_offset && crc == c->last_crc) {
        put_u35(w, offset);                       /* a retry: already written */
        return MD7_OK;
    }
    if (offset != c->wdone) return MD7_ERR_OUT_OF_ORDER;
    if (n == 0 || n > c->wsize - c->wdone) return MD7_ERR_BAD_FORMAT;
    if (fwrite(data, 1, n, c->wfile) != n) {
        drop_write(c);
        return MD7_ERR_IO;
    }
    c->ops->sha_update(&c->wsha, data, n);
    c->wdone += (uint32_t)n;
    c->last_offset = offset;
    c->last_crc = crc;
    c->has_last = true;
    put_u35(w, offset);
    return MD7_OK;
}

static uint8_t write_end(md7_card_t *c)
{
    if (!c->wfile) return MD7_ERR_OUT_OF_ORDER;
    close_read(c);                       /* it may be the file replaced below */
    bool closed = fclose(c->wfile) == 0;
    c->wfile = NULL;

    uint8_t digest[32];
    c->ops->sha_finish(&c->wsha, digest);

    char part[FULL_PATH_MAX], file[FULL_PATH_MAX];
    full_path(c, c->wpath, PART_SUFFIX, part);
    full_path(c, c->wpath, "", file);
    struct stat st;
    uint8_t status = MD7_OK;
    if (!closed || stat(part, &st) != 0) {
        status = MD7_ERR_IO;
    } else if (c->wdone != c->wsize || (uint64_t)st.st_size != c->wsize ||
               memcmp(digest, c->wsha_want, 32) != 0) {
        status = MD7_ERR_HASH_MISMATCH;
    } else if (!replace_file(part, file, false)) {
        status = MD7_ERR_IO;
    }
    if (status != MD7_OK) remove(part);
    return status;
}

static uint8_t delete_file(md7_card_t *c, const char *rel)
{
    if (!writable(rel)) return MD7_ERR_INVALID_PATH;
    if (c->wfile && ends_with_part(rel)) return MD7_ERR_BUSY;   /* it is open */
    char file[FULL_PATH_MAX];
    full_path(c, rel, "", file);
    struct stat st;
    if (stat(file, &st) != 0) return MD7_ERR_NOT_FOUND;
    if (!S_ISREG(st.st_mode)) return MD7_ERR_INVALID_PATH;
    close_read(c);
    return remove(file) == 0 ? MD7_OK : MD7_ERR_IO;
}

static uint8_t rename_file(md7_card_t *c, const char *from, const char *to)
{
    if (!writable(from) || !writable(to) || ends_with_part(to))
        return MD7_ERR_INVALID_PATH;
    if (c->wfile && ends_with_part(from)) return MD7_ERR_BUSY;
    char src[FULL_PATH_MAX], dst[FULL_PATH_MAX];
    full_path(c, from, "", src);
    full_path(c, to, "", dst);
    struct stat st;
    if (stat(src, &st) != 0) return MD7_ERR_NOT_FOUND;
    if (!S_ISREG(st.st_mode)) return MD7_ERR_INVALID_PATH;
    bool same = strcasecmp(from, to) == 0;        /* one file to FAT */
    if (!same && stat(dst, &st) == 0 && !S_ISREG(st.st_mode)) return MD7_ERR_INVALID_PATH;
    make_parent(c, to);
    close_read(c);
    return replace_file(src, dst, same) ? MD7_OK : MD7_ERR_IO;
}

static uint8_t sync_begin(md7_card_t *c, uint8_t host)
{
    if (!c->ops->mounted(c->ops->ctx)) return MD7_ERR_NO_CARD;
    if (c->owner && c->owner != host + 1) return MD7_ERR_BUSY;
    if (c->owner) {
        drop_write(c);                            /* the host is starting over */
    } else if (!c->ops->sync_begin(c->ops->ctx)) {
        return MD7_ERR_BUSY;
    }
    c->owner = host + 1;
    if (c->cancelled == host + 1) c->cancelled = 0;
    close_read(c);
    remove_stale_parts(c, "");
    remove_stale_parts(c, SETS_DIR);
    return MD7_OK;
}

/* May this host change the card now? */
static uint8_t check_sync(md7_card_t *c, uint8_t host)
{
    if (c->cancelled == host + 1) return MD7_ERR_CANCELLED;
    if (c->owner != host + 1) return MD7_ERR_NOT_SYNCING;
    if (!c->ops->mounted(c->ops->ctx)) return MD7_ERR_NO_CARD;
    return MD7_OK;
}

/* ── Dispatch ─────────────────────────────────────────────────────────── */

uint8_t md7_card_request(md7_card_t *c, uint8_t host, uint8_t cmd,
                         reader_t *r, writer_t *w)
{
    static uint8_t chunk[MD7_SYSEX_MAX_CHUNK];
    char path[MD7_STR_MAX + 1] = "", path2[MD7_STR_MAX + 1] = "";
    uint8_t sha[32] = { 0 };
    uint32_t num = 0, crc = 0;
    uint16_t len = 0;
    size_t n = 0;

    /* Parse the whole payload first: a bad one changes nothing. */
    switch (cmd) {
    case MD7_CMD_LIST:        get_str(r, path); len = get_u14(r); break;
    case MD7_CMD_HASH:
    case MD7_CMD_DELETE:      get_str(r, path); break;
    case MD7_CMD_READ:        get_str(r, path); num = get_u35(r); len = get_u14(r); break;
    case MD7_CMD_WRITE_BEGIN:
        get_str(r, path);
        num = get_u35(r);
        get_packed(r, sha, sizeof(sha));
        break;
    case MD7_CMD_WRITE_CHUNK:
        num = get_u35(r);
        n = get_blob(r, chunk, sizeof(chunk));
        crc = get_u35(r);
        break;
    case MD7_CMD_RENAME:      get_str(r, path); get_str(r, path2); break;
    case MD7_CMD_CARD_INFO:
    case MD7_CMD_WRITE_END:
    case MD7_CMD_WRITE_ABORT:
    case MD7_CMD_SYNC_BEGIN:
    case MD7_CMD_SYNC_END:    break;
    default:                  return MD7_ERR_UNKNOWN_CMD;
    }
    if (r->bad || r->at != r->n) return MD7_ERR_BAD_FORMAT;

    if (cmd == MD7_CMD_CARD_INFO) return card_info(c, w);
    if (cmd == MD7_CMD_SYNC_BEGIN) return sync_begin(c, host);

    if (cmd == MD7_CMD_LIST || cmd == MD7_CMD_HASH || cmd == MD7_CMD_READ) {
        if (!c->ops->mounted(c->ops->ctx)) return MD7_ERR_NO_CARD;
        if (cmd == MD7_CMD_LIST) return list_dir(c, path, len, w);
        if (cmd == MD7_CMD_HASH) return hash_file(c, path, w);
        return read_file(c, path, num, len, w);
    }

    uint8_t status = check_sync(c, host);
    if (cmd == MD7_CMD_SYNC_END) {
        if (status == MD7_ERR_CANCELLED) c->cancelled = 0;
        if (c->owner == host + 1) { end_sync(c); return MD7_OK; }
        return status;
    }
    if (status != MD7_OK) return status;

    switch (cmd) {
    case MD7_CMD_WRITE_BEGIN: return write_begin(c, path, num, sha);
    case MD7_CMD_WRITE_CHUNK: return write_chunk(c, num, chunk, n, crc, w);
    case MD7_CMD_WRITE_END:   return write_end(c);
    case MD7_CMD_WRITE_ABORT: drop_write(c); return MD7_OK;
    case MD7_CMD_DELETE:      return delete_file(c, path);
    default:                  return rename_file(c, path, path2);
    }
}

/* ── Notices ──────────────────────────────────────────────────────────── */

size_t md7_card_changed_notice(const char *path, uint8_t *out)
{
    writer_t w = { out, 0 };
    put_header(&w, 0, MD7_NOTICE_CARD_CHANGED);
    /* A name a str can't carry goes out as "" (several files changed). */
    bool ok = strlen(path) <= MD7_STR_MAX;
    for (const char *s = path; ok && *s; s++)
        ok = (uint8_t)*s >= 0x20 && (uint8_t)*s <= 0x7E;
    put_str(&w, ok ? path : "");
    out[w.at++] = 0xF7;
    return w.at;
}

size_t md7_sync_state_notice(uint8_t state, uint8_t *out)
{
    writer_t w = { out, 0 };
    put_header(&w, 0, MD7_NOTICE_SYNC_STATE);
    put_u7(&w, state);
    out[w.at++] = 0xF7;
    return w.at;
}
