/* patch_text.c — see patch_text.h. */
#include "patch_text.h"

#include <string.h>

#define JUNO_OSCS        6
#define DX7_OSCS         8
#define LFO_OSC          1     /* in both kinds of patch */
#define MAX_COMMANDS     24
#define MAX_COMMAND_LEN  255   /* AMY's MAX_PARAM_LEN is 256 with its NUL */
#define MAX_VALUES       16
#define MAX_DIGITS       12

typedef struct {
    int   count;               /* values in the list, empty ones included */
    float v[MAX_VALUES];
    bool  set[MAX_VALUES];     /* false where the list leaves one out */
    bool  whole[MAX_VALUES];   /* written without a decimal point */
} list_t;

static bool is_digit(char c) { return c >= '0' && c <= '9'; }

/* Reads "1,,-0.5" up to the next letter.  Returns the characters used, or -1
 * for anything but plain decimal numbers and commas. */
static int read_list(const char *s, size_t len, list_t *l)
{
    size_t p = 0;
    l->count = 0;
    for (;;) {
        if (l->count == MAX_VALUES) return -1;
        int i = l->count++;
        l->set[i] = false;
        l->whole[i] = true;
        l->v[i] = 0;
        bool negative = p < len && s[p] == '-';
        if (negative) p++;
        size_t digits = p;
        float value = 0;
        while (p < len && is_digit(s[p])) value = value * 10 + (float)(s[p++] - '0');
        size_t n = p - digits;
        if (n > MAX_DIGITS || (negative && n == 0)) return -1;
        if (p < len && s[p] == '.') {
            size_t places = ++p;
            float scale = 0.1f;
            while (p < len && is_digit(s[p])) {
                value += scale * (float)(s[p++] - '0');
                scale *= 0.1f;
            }
            if (n == 0 || p == places || p - places > MAX_DIGITS) return -1;
            l->whole[i] = false;
        }
        l->set[i] = n > 0;
        l->v[i] = negative ? -value : value;
        if (p == len || s[p] != ',') return (int)p;
        p++;
    }
}

/* Between min and max values, each in lo..hi; only the first must be given. */
static bool in_range(const list_t *l, int min, int max, float lo, float hi)
{
    if (l->count < min || l->count > max || !l->set[0]) return false;
    for (int i = 0; i < l->count; i++) {
        if (l->set[i] && !(l->v[i] >= lo && l->v[i] <= hi)) return false;
    }
    return true;
}

static bool one_int(const list_t *l, int lo, int hi)
{
    return in_range(l, 1, 1, (float)lo, (float)hi) && l->whole[0];
}

static bool all_set(const list_t *l)
{
    for (int i = 0; i < l->count; i++) if (!l->set[i]) return false;
    return true;
}

static bool envelope_ok(const list_t *l)
{
    if (!in_range(l, 2, MAX_VALUES, 0, 1e6f) || l->count % 2 || !all_set(l)) return false;
    for (int i = 0; i < l->count; i += 2) if (!l->whole[i]) return false;
    return true;
}

/* One letter and its values, in a command for oscillator osc. */
static bool param_ok(char c, const list_t *l, int osc, bool dx7)
{
    switch (c) {
    case 'a': case 'f': return in_range(l, 1, 9, -1e6f, 1e6f);
    case 'A': return envelope_ok(l);
    /* Only the LFO modulates, and nothing modulates it, so this can't loop. */
    case 'L': return osc != LFO_OSC && one_int(l, LFO_OSC, LFO_OSC);
    case 'w':
        if (one_int(l, 0, 5)) return true;
        return dx7 ? osc == 0 && one_int(l, 8, 8) : one_int(l, 20, 20);
    }
    if (dx7) {
        switch (c) {
        case 'b': return in_range(l, 1, 1, 0, 10);
        case 'I': return in_range(l, 1, 1, 0, 1000);
        case 'o': return osc == 0 && one_int(l, 1, 32);
        case 'P': return in_range(l, 1, 1, 0, 1);
        case 'O':    /* the six operators, after the algorithm and the LFO */
            if (osc != 0 || !in_range(l, 6, 6, 2, DX7_OSCS - 1) || !all_set(l)) return false;
            for (int i = 0; i < 6; i++) if (!l->whole[i]) return false;
            return true;
        }
    } else {
        switch (c) {
        case 'B': return envelope_ok(l);
        case 'c': return one_int(l, osc + 1, JUNO_OSCS - 1);   /* upwards only: no loops */
        case 'd': case 'F': return in_range(l, 1, 9, -1e6f, 1e6f);
        case 'G': return one_int(l, 0, 4);
        case 'm': return one_int(l, 0, 10000);
        case 'R': return in_range(l, 1, 1, 0, 100);
        }
    }
    return false;
}

/* EQ and chorus, which belong to the bus and not to an oscillator. */
static bool bus_param_ok(char c, const list_t *l)
{
    if (c == 'x') return in_range(l, 3, 3, -30, 30) && all_set(l);
    /* The second value would resize the delay line, so it must be left out. */
    if (c == 'k') return in_range(l, 1, 4, 0, 10) && (l->count < 2 || !l->set[1]);
    return false;
}

/* One command without its Z. */
static bool command_ok(const char *s, size_t len, bool dx7)
{
    if (len == 0 || len >= MAX_COMMAND_LEN) return false;
    bool bus = s[0] != 'v';
    if (bus && dx7) return false;
    int osc = 0;
    bool algo = false, has_o = false, has_O = false;
    for (size_t p = 0; p < len;) {
        char c = s[p++];
        list_t l;
        int used = read_list(s + p, len - p, &l);
        if (used < 0) return false;
        if (bus) {
            if (!bus_param_ok(c, &l)) return false;
        } else if (p == 1) {
            if (!one_int(&l, 0, (dx7 ? DX7_OSCS : JUNO_OSCS) - 1)) return false;
            osc = (int)l.v[0];
        } else {
            if (!param_ok(c, &l, osc, dx7)) return false;
            if (c == 'w' && l.v[0] == 8) algo = true;
            if (c == 'o') has_o = true;
            if (c == 'O') has_O = true;
        }
        p += (size_t)used;
    }
    /* An algorithm oscillator needs its operators before it is rendered. */
    return algo == has_o && algo == has_O;
}

bool patch_text_ok(uint16_t n, const char *text, size_t len)
{
    if (n >= PATCH_TEXT_COUNT || len == 0 || len > PATCH_TEXT_MAX) return false;
    int commands = 0;
    for (size_t start = 0; start < len;) {
        const char *end = memchr(text + start, 'Z', len - start);
        if (!end || ++commands > MAX_COMMANDS) return false;
        size_t size = (size_t)(end - (text + start));
        if (!command_ok(text + start, size, n >= 128)) return false;
        start += size + 1;
    }
    return true;
}

int patch_file_index(char *buf, size_t len, const char *table[PATCH_TEXT_COUNT],
                     int *skipped)
{
    memset(table, 0, sizeof(table[0]) * PATCH_TEXT_COUNT);
    *skipped = 0;
    int count = 0;
    bool first = true;
    for (size_t start = 0; first || start < len;) {
        char *line = buf + start;
        char *nl = memchr(line, '\n', len - start);
        size_t n = nl ? (size_t)(nl - line) : len - start;
        start += n + 1;
        if (n && line[n - 1] == '\r') n--;
        line[n] = '\0';
        if (first) {
            first = false;
            if (n != strlen(PATCH_TEXT_HEADER) || memcmp(line, PATCH_TEXT_HEADER, n)) return -1;
            continue;
        }
        if (n == 0 || line[0] == '#') continue;

        size_t p = 0;
        unsigned patch = 0;
        while (p < n && p < 3 && is_digit(line[p])) patch = patch * 10 + (unsigned)(line[p++] - '0');
        if (p == 0 || p >= n || line[p] != ' ' ||
            !patch_text_ok((uint16_t)patch, line + p + 1, n - p - 1)) {
            (*skipped)++;
            continue;
        }
        if (!table[patch]) count++;
        table[patch] = line + p + 1;
    }
    return count;
}
