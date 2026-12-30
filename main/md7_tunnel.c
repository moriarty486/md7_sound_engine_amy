/*
 * md7_tunnel.c — see md7_tunnel.h.
 */
#include "md7_tunnel.h"

#include <string.h>

static const uint8_t HEADER[5] = { 0xF0, 0x7D, 0x4D, 0x37, MD7_SYSEX_PROTO };

/* Wraps a body in header and F7 into msg. Returns the length. */
static size_t wrap(const uint8_t *body, size_t n, uint8_t *msg)
{
    memcpy(msg, HEADER, sizeof(HEADER));
    memcpy(msg + sizeof(HEADER), body, n);
    msg[sizeof(HEADER) + n] = 0xF7;
    return sizeof(HEADER) + n + 1;
}

/* A status-only reply from Board C itself; cached if session is given. */
static void nak(md7_tunnel_t *t, uint8_t source, md7_sysex_session_t *session,
                uint8_t seq, uint8_t cmd, uint8_t status)
{
    const uint8_t body[3] = { seq, MD7_REPLY(cmd), status };
    uint8_t msg[sizeof(HEADER) + sizeof(body) + 1];
    size_t len = wrap(body, sizeof(body), msg);
    if (session) {
        memcpy(session->last_reply, msg, len);
        session->last_reply_len = (uint16_t)len;
    }
    t->io.to_host(t->io.ctx, source, msg, len);
}

/* True while the session's last request is still the pending one, so its
 * reply may be cached for the repeat rule. */
static bool session_waits(const md7_tunnel_pending_t *p)
{
    const md7_sysex_session_t *s = p->session;
    return s->last_seq == p->seq && s->last_cmd == p->cmd &&
           s->last_req_crc == p->req_crc && s->last_reply_len == 0;
}

void md7_tunnel_init(md7_tunnel_t *t, const md7_tunnel_io_t *io)
{
    memset(t, 0, sizeof(*t));
    t->io = *io;
    memset(t->version_a, 0x7F, sizeof(t->version_a));
}

static bool screen_notice(uint8_t cmd)
{
    return cmd == MD7_NOTICE_SCREEN_STATE || cmd == MD7_NOTICE_SCREEN_TILE;
}

/* A notice body (seq 0, cmd 70-7F, payload) for the host that asked. */
static void notice(md7_tunnel_t *t, const uint8_t *body, size_t n)
{
    static uint8_t msg[sizeof(HEADER) + MD7_TUNNEL_LONG_MAX + 1];
    if (n < 2 || n > MD7_TUNNEL_LONG_MAX || body[0] != 0 || body[1] < 0x70) return;
    if (screen_notice(body[1]) && !t->screen_on) {
        /* No one is watching (a host that left, or Board C restarted under
         * a running stream): don't send it, and ask Board A to stop. */
        t->stop_due = true;
        return;
    }
    size_t len = wrap(body, n, msg);
    t->io.to_host(t->io.ctx, screen_notice(body[1]) ? t->screen_host : t->notice_host,
                  msg, len);
}

void md7_tunnel_forward(md7_tunnel_t *t, uint8_t source,
                        md7_sysex_session_t *session, const uint8_t *body,
                        size_t n, uint32_t now_ms)
{
    if (n < 2) return;
    uint8_t seq = body[0], cmd = body[1];
    if (source != MD7_TUNNEL_SRC_BLE && cmd != MD7_CMD_SCREEN_SUBSCRIBE) {
        t->notice_host = source;
    }
    if (cmd == MD7_CMD_SCREEN_SUBSCRIBE && source != MD7_TUNNEL_SRC_BLE && n == 3) {
        /* Board A answers; a refusal only means no stream comes. It has one
         * stream, so the last host to ask has it. */
        t->screen_host = source;
        t->screen_on = body[2] != 0;
        t->heard_ms = now_ms;
        if (t->screen_on) t->stop_due = false;
    }
    if (n > MD7_TUNNEL_MAX_BODY) {          /* no request of A's is this long */
        nak(t, source, NULL, seq, cmd, MD7_ERR_BAD_FORMAT);
        return;
    }
    md7_tunnel_pending_t *slot = NULL;
    for (int i = 0; i < MD7_TUNNEL_PENDING; i++) {
        md7_tunnel_pending_t *p = &t->pending[i];
        if (!p->used) {
            slot = p;
        } else if (p->source == source && p->seq == seq && p->cmd == cmd &&
                   p->req_crc == session->last_req_crc) {
            return;                         /* a repeat: the reply is coming */
        }
    }
    uint8_t data[1 + MD7_TUNNEL_MAX_BODY];
    data[0] = source;
    memcpy(data + 1, body, n);
    if (!slot || !t->io.to_a(t->io.ctx, data, n + 1)) {
        /* Not cached: Board A never saw it, so a retry may go through. */
        nak(t, source, NULL, seq, cmd, MD7_ERR_BUSY);
        return;
    }
    *slot = (md7_tunnel_pending_t){
        .used = true, .source = source, .seq = seq, .cmd = cmd,
        .req_crc = session->last_req_crc,
        .deadline_ms = now_ms + MD7_TUNNEL_TIMEOUT_MS, .session = session,
    };
}

void md7_tunnel_from_a(md7_tunnel_t *t, const uint8_t *data, size_t n)
{
    /* source, seq, cmd, … */
    if (n < 3 || n > 1 + MD7_TUNNEL_MAX_BODY) return;
    for (size_t i = 0; i < n; i++) {
        if (data[i] & 0x80) return;         /* would end or break the SysEx */
    }
    uint8_t source = data[0], seq = data[1], cmd = data[2];
    const uint8_t *body = data + 1;
    uint8_t msg[sizeof(HEADER) + MD7_TUNNEL_MAX_BODY + 1];

    if (seq == 0 && cmd == MD7_CMD_HELLO) {  /* MD7_HOST_CAPS: for us only */
        if (n == 5) t->caps_a = (uint16_t)(data[3] | (data[4] << 7));
        return;
    }
    if (seq == 0) {                                     /* a notice */
        notice(t, body, n - 1);
        return;
    }
    if (cmd < 0x40 || cmd >= 0x70 || n < 4) return;     /* replies have a status */

    if (cmd == MD7_REPLY(MD7_CMD_HELLO)) {  /* to our own question */
        if (n == 7 && data[3] == MD7_OK) memcpy(t->version_a, data + 4, 3);
        return;
    }
    for (int i = 0; i < MD7_TUNNEL_PENDING; i++) {
        md7_tunnel_pending_t *p = &t->pending[i];
        if (!p->used || p->source != source || p->seq != seq ||
            MD7_REPLY(p->cmd) != cmd) {
            continue;
        }
        size_t len = wrap(body, n - 1, msg);
        if (session_waits(p)) {
            memcpy(p->session->last_reply, msg, len);
            p->session->last_reply_len = (uint16_t)len;
        }
        p->used = false;
        t->io.to_host(t->io.ctx, source, msg, len);
        return;
    }
    /* No one waiting: the reply came after NAK busy. */
}

void md7_tunnel_part_from_a(md7_tunnel_t *t, const uint8_t *data, size_t n)
{
    if (!data || n < 2 || n > 1 + MD7_TUNNEL_MAX_BODY) return;
    for (size_t i = 0; i < n; i++) {
        if (data[i] & 0x80) return;         /* would end or break the SysEx */
    }
    uint8_t flags = data[0], counter = (uint8_t)((flags >> 2) & 0x1F);
    if (t->part_known && counter != t->part_next) t->long_open = false;  /* lost one */
    t->part_known = true;
    t->part_next = (uint8_t)((counter + 1) & 0x1F);
    if (flags & MD7_TUNNEL_PART_FIRST) {
        t->long_open = true;
        t->long_len = 0;
    } else if (!t->long_open) {
        return;                             /* the rest of a notice already lost */
    }
    size_t k = n - 1;
    if (k > MD7_TUNNEL_LONG_MAX - t->long_len) {
        t->long_open = false;
        return;
    }
    memcpy(t->long_body + t->long_len, data + 1, k);
    t->long_len += k;
    if (flags & MD7_TUNNEL_PART_LAST) {
        t->long_open = false;
        notice(t, t->long_body, t->long_len);
    }
}

void md7_tunnel_heard(md7_tunnel_t *t, uint8_t source, uint32_t now_ms)
{
    if (source == t->screen_host) t->heard_ms = now_ms;
}

uint32_t md7_tunnel_poll(md7_tunnel_t *t, uint32_t now_ms)
{
    uint32_t wait = UINT32_MAX;
    if (t->screen_on && (int32_t)(now_ms - t->heard_ms) >= MD7_TUNNEL_QUIET_MS) {
        t->screen_on = false;
        t->stop_due = true;
        t->next_stop_ms = now_ms;
    }
    if (t->stop_due && (int32_t)(now_ms - t->next_stop_ms) >= 0) {
        /* seq 0: Board C itself, wanting no reply (md7_protocol.h). */
        const uint8_t stop[4] = { 0, 0, MD7_CMD_SCREEN_SUBSCRIBE, 0 };
        if (t->io.to_a(t->io.ctx, stop, sizeof(stop))) {
            t->stop_due = false;
            t->next_stop_ms = now_ms + MD7_TUNNEL_STOP_MS;
        }
    }
    if (t->screen_on) {
        uint32_t left = (uint32_t)(t->heard_ms + MD7_TUNNEL_QUIET_MS - now_ms);
        if (left < wait) wait = left;
    }
    if (t->stop_due) {
        int32_t left = (int32_t)(t->next_stop_ms - now_ms);
        uint32_t l = left > 0 ? (uint32_t)left : 0;
        if (l < wait) wait = l;
    }
    for (int i = 0; i < MD7_TUNNEL_PENDING; i++) {
        md7_tunnel_pending_t *p = &t->pending[i];
        if (!p->used) continue;
        int32_t left = (int32_t)(p->deadline_ms - now_ms);
        if (left > 0) {
            if ((uint32_t)left < wait) wait = (uint32_t)left;
            continue;
        }
        p->used = false;
        /* Not remembered (spec §2): a resend is forwarded again, and Board A
         * answers it, acting only once, by its own repeat rule. */
        nak(t, p->source, NULL, p->seq, p->cmd, MD7_ERR_BUSY);
    }
    if (t->version_a[0] == 0x7F) {
        if (!t->asked || (int32_t)(now_ms - t->next_ask_ms) >= 0) {
            const uint8_t ask[3] = { 0, 1, MD7_CMD_HELLO };   /* source, seq, cmd */
            t->io.to_a(t->io.ctx, ask, sizeof(ask));
            t->asked = true;
            t->next_ask_ms = now_ms + MD7_TUNNEL_ASK_MS;
        }
        uint32_t left = t->next_ask_ms - now_ms;
        if (left < wait) wait = left;
    }
    return wait;
}
