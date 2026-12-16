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

void md7_tunnel_forward(md7_tunnel_t *t, uint8_t source,
                        md7_sysex_session_t *session, const uint8_t *body,
                        size_t n, uint32_t now_ms)
{
    if (n < 2) return;
    uint8_t seq = body[0], cmd = body[1];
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
        if (cmd < 0x70) return;
        size_t len = wrap(body, n - 1, msg);
        t->io.to_host(t->io.ctx, 0 /* USB */, msg, len);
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

uint32_t md7_tunnel_poll(md7_tunnel_t *t, uint32_t now_ms)
{
    uint32_t wait = UINT32_MAX;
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
