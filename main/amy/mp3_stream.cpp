#include "mp3_stream.h"
#include "micro_mp3/mp3_decoder.h"

#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <new>

#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#endif

namespace {

static micro_mp3::Mp3Decoder s_shared_decoder;
static bool s_shared_decoder_busy = false;

constexpr uint32_t kScanBufBytes = 4096;
/* Sliding compressed-data cache: a 128 KiB PSRAM window covers ~4 s of
 * 256 kbps audio (8 s at 128 kbps), so sequential decode and the frame-index
 * scan hit RAM instead of issuing a FatFs seek per 4 KiB read. */
constexpr uint32_t kCacheBytes = 128 * 1024;
constexpr uint32_t kInputBufBytes = 2048;
constexpr uint32_t kOffsetChunkFrames = 1024;
constexpr uint32_t kMaxPreRollFrames = 32;
constexpr uint32_t kPreRollReservoirBytes = 640;
/* ~2.9 hours at 44.1 kHz: the frame-offset index is ~1.2 MB of PSRAM. */
constexpr uint32_t kMaxIndexedFrames = 400000;
constexpr uint32_t kMaxFirstFrameScanBytes = 1024 * 1024;
/* Layer III's bit reservoir spans at most 511 bytes of earlier frames.  A
 * fresh decoder starting at an arbitrary frame also needs a couple of frames
 * for its filterbank history; pre-roll far enough back to cover both. */
constexpr uint32_t kDecoderDelaySamples = 529;

struct Mp3FrameHeader {
    uint32_t frame_len;
    uint32_t sample_rate;
    uint32_t samples_per_frame;
    uint8_t  channels;
    uint8_t  raw_version;
};

struct Mp3OffsetChunk {
    Mp3OffsetChunk *next;
    uint32_t offsets[kOffsetChunkFrames];
};

void *media_alloc(size_t bytes)
{
#ifdef ESP_PLATFORM
    void *p = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!p) p = heap_caps_malloc(bytes, MALLOC_CAP_8BIT);
    return p;
#else
    return malloc(bytes);
#endif
}

/* Small hot buffers: internal RAM first so the decoder is not reading its
 * input and writing PCM through the PSRAM cache on every frame. */
void *fast_alloc(size_t bytes)
{
#ifdef ESP_PLATFORM
    return heap_caps_malloc_prefer(bytes, 2,
                                   MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT,
                                   MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
#else
    return malloc(bytes);
#endif
}

void media_free(void *p)
{
    if (!p) return;
#ifdef ESP_PLATFORM
    heap_caps_free(p);
#else
    free(p);
#endif
}

uint32_t read_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

bool parse_frame_header(const uint8_t *b, Mp3FrameHeader *out)
{
    if (b[0] != 0xFF || (b[1] & 0xE0) != 0xE0) return false;
    const uint8_t vb = (b[1] >> 3) & 3;
    const uint8_t layer = (b[1] >> 1) & 3;
    const uint8_t bri = (b[2] >> 4) & 0x0F;
    const uint8_t sri = (b[2] >> 2) & 3;
    const uint8_t padding = (b[2] >> 1) & 1;
    if (vb == 1 || layer != 1 || bri == 0 || bri == 0x0F || sri == 3) {
        return false;
    }

    static const uint16_t kBitrateV1[16] = {
        0, 32, 40, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320, 0
    };
    static const uint16_t kBitrateV2[16] = {
        0, 8, 16, 24, 32, 40, 48, 56, 64, 80, 96, 112, 128, 144, 160, 0
    };
    static const uint32_t kSampleV1[4] = {44100, 48000, 32000, 0};
    static const uint32_t kSampleV2[4] = {22050, 24000, 16000, 0};
    static const uint32_t kSampleV25[4] = {11025, 12000, 8000, 0};

    uint32_t sample_rate;
    uint32_t bitrate_kbps;
    uint32_t spf;
    uint32_t coeff;
    if (vb == 3) {
        sample_rate = kSampleV1[sri];
        bitrate_kbps = kBitrateV1[bri];
        spf = 1152;
        coeff = 144;
    } else {
        sample_rate = (vb == 2) ? kSampleV2[sri] : kSampleV25[sri];
        bitrate_kbps = kBitrateV2[bri];
        spf = 576;
        coeff = 72;
    }
    if (sample_rate == 0 || bitrate_kbps == 0) return false;
    const uint32_t frame_len = coeff * bitrate_kbps * 1000u / sample_rate + padding;
    if (frame_len < 4 || frame_len > kInputBufBytes) return false;

    const uint8_t mode = (b[3] >> 6) & 3;
    out->frame_len = frame_len;
    out->sample_rate = sample_rate;
    out->samples_per_frame = spf;
    out->channels = (mode == 3) ? 1 : 2;
    out->raw_version = vb;
    return true;
}

bool same_format(const Mp3FrameHeader &a, const Mp3FrameHeader &b)
{
    return a.sample_rate == b.sample_rate &&
           a.samples_per_frame == b.samples_per_frame &&
           a.channels == b.channels &&
           a.raw_version == b.raw_version;
}

/* Mirrors micro-mp3's Xing/Info/VBRI parser so our sample-index mapping uses
 * the same encoder delay, padding and frame count as the decoder. */
bool parse_vbr_header(const uint8_t *frame, uint32_t frame_len, uint8_t raw_version,
                      uint8_t channels, bool *is_header, uint16_t *enc_delay,
                      uint16_t *enc_padding, uint32_t *frame_count)
{
    *is_header = false;
    *enc_delay = 0;
    *enc_padding = 0;
    *frame_count = 0;

    if (frame_len < 4) return false;
    if (frame_len >= 54 && std::memcmp(frame + 36, "VBRI", 4) == 0) {
        const uint32_t count = read_be32(frame + 50);
        *frame_count = (count > 0) ? count - 1 : 0;
        *is_header = true;
        return true;
    }

    const bool mono = channels == 1;
    size_t side_info_size;
    if (raw_version == 3) side_info_size = mono ? 17 : 32;
    else side_info_size = mono ? 9 : 17;
    const size_t crc_size = ((frame[1] & 0x01) == 0) ? 2 : 0;
    size_t magic_off = 4 + side_info_size;
    const uint8_t *magic = nullptr;
    for (int attempt = 0; attempt < 2; ++attempt) {
        if (frame_len < magic_off + 8) return false;
        const uint8_t *m = frame + magic_off;
        if ((m[0] == 'X' && m[1] == 'i' && m[2] == 'n' && m[3] == 'g') ||
            (m[0] == 'I' && m[1] == 'n' && m[2] == 'f' && m[3] == 'o')) {
            magic = m;
            break;
        }
        if (crc_size == 0) return false;
        magic_off += crc_size;
    }
    if (!magic) return false;

    const uint32_t flags = read_be32(magic + 4);
    size_t pos = magic_off + 8;
    if (flags & 0x0001) {
        if (pos + 4 <= frame_len) *frame_count = read_be32(frame + pos);
        pos += 4;
    }
    if (flags & 0x0002) pos += 4;
    if (flags & 0x0004) pos += 100;
    if (flags & 0x0008) pos += 4;
    if (pos + 24 <= frame_len) {
        const uint32_t v = ((uint32_t)frame[pos + 21] << 16) |
                           ((uint32_t)frame[pos + 22] << 8) |
                           (uint32_t)frame[pos + 23];
        *enc_delay = (uint16_t)(v >> 12);
        *enc_padding = (uint16_t)(v & 0x0FFF);
    }
    *is_header = true;
    return true;
}

}  // namespace

struct mp3_stream {
    uint32_t handle;
    mp3_stream_seek_fn seek_fn;
    mp3_stream_read_fn read_fn;
    micro_mp3::Mp3Decoder *decoder;
    bool decoder_shared;

    uint32_t sample_rate;
    uint32_t total_frames;
    uint32_t samples_per_frame;
    uint8_t channels;
    uint8_t raw_version;

    uint32_t start_skip;
    bool header_present;
    bool header_has_count;
    uint16_t enc_delay;
    uint16_t enc_padding;

    uint32_t known_frame_count;
    bool index_complete;
    uint32_t index_count;
    Mp3OffsetChunk *index_head;
    Mp3OffsetChunk *index_tail;

    uint32_t next_scan_off;
    uint32_t scan_buf_start;
    uint32_t scan_buf_len;

    uint8_t *scan_buf;
    uint8_t *in_buf;
    int16_t *pcm_buf;

    uint8_t *cache_buf;
    uint32_t cache_off;
    uint32_t cache_len;
    uint32_t cache_pos;

    mp3_stream()
        : handle(0), seek_fn(nullptr), read_fn(nullptr), decoder(nullptr),
          decoder_shared(false), sample_rate(0),
          total_frames(0), samples_per_frame(0), channels(0), raw_version(0),
          start_skip(0), header_present(false), header_has_count(false),
          enc_delay(0), enc_padding(0), known_frame_count(0),
          index_complete(false), index_count(0), index_head(nullptr),
          index_tail(nullptr), next_scan_off(0), scan_buf_start(0),
          scan_buf_len(0), scan_buf(nullptr), in_buf(nullptr), pcm_buf(nullptr),
          cache_buf(nullptr), cache_off(0), cache_len(0), cache_pos(0) {}
};

namespace {

void cache_seek(mp3_stream *s, uint32_t pos)
{
    s->cache_pos = pos;
}

bool cache_refill_full(mp3_stream *s, uint32_t pos)
{
    uint32_t start = 0;
    if (pos > kCacheBytes / 2) start = pos - kCacheBytes / 2;
    s->seek_fn(s->handle, start);
    uint32_t got = s->read_fn(s->handle, s->cache_buf, kCacheBytes);
    if (got > kCacheBytes) got = kCacheBytes;
    s->cache_off = start;
    s->cache_len = got;
    return pos >= start && pos < start + got;
}

bool cache_ensure(mp3_stream *s, uint32_t pos)
{
    if (s->cache_len > 0 && pos >= s->cache_off &&
        pos < s->cache_off + s->cache_len) {
        return true;
    }
    if (s->cache_len == kCacheBytes &&
        pos >= s->cache_off + kCacheBytes / 2 &&
        pos <= s->cache_off + kCacheBytes + kCacheBytes / 2) {
        const uint32_t shift = kCacheBytes / 2;
        const uint32_t keep = kCacheBytes - shift;
        const uint32_t old_end = s->cache_off + s->cache_len;
        std::memmove(s->cache_buf, s->cache_buf + shift, keep);
        s->seek_fn(s->handle, old_end);
        uint32_t got = s->read_fn(s->handle, s->cache_buf + keep, shift);
        if (got > shift) got = shift;
        s->cache_off += shift;
        s->cache_len = keep + got;
        if (pos >= s->cache_off && pos < s->cache_off + s->cache_len) {
            return true;
        }
    }
    return cache_refill_full(s, pos);
}

uint32_t cache_read(mp3_stream *s, uint8_t *dst, uint32_t len)
{
    if (!s || !dst || !len || !s->seek_fn || !s->read_fn ||
        !s->cache_buf) {
        return 0;
    }
    uint32_t total = 0;
    while (len > 0) {
        if (!cache_ensure(s, s->cache_pos)) break;
        const uint32_t rel = s->cache_pos - s->cache_off;
        uint32_t avail = s->cache_len - rel;
        const uint32_t n = len < avail ? len : avail;
        std::memcpy(dst, s->cache_buf + rel, n);
        dst += n;
        len -= n;
        total += n;
        s->cache_pos += n;
    }
    return total;
}

uint32_t read_at(mp3_stream *s, uint32_t pos, uint8_t *buf, uint32_t len)
{
    if (!s || !buf || !len || !s->seek_fn || !s->read_fn) return 0;
    cache_seek(s, pos);
    return cache_read(s, buf, len);
}

uint32_t skip_id3v2(mp3_stream *s, uint32_t pos)
{
    for (int i = 0; i < 4; ++i) {
        uint8_t h[10];
        if (read_at(s, pos, h, sizeof(h)) != sizeof(h)) break;
        if (std::memcmp(h, "ID3", 3) != 0) break;
        const uint32_t sz = ((uint32_t)(h[6] & 0x7F) << 21) |
                            ((uint32_t)(h[7] & 0x7F) << 14) |
                            ((uint32_t)(h[8] & 0x7F) << 7) |
                            (uint32_t)(h[9] & 0x7F);
        const uint32_t total = 10u + sz + ((h[5] & 0x10) ? 10u : 0u);
        if (total < 10u || total > 0x01000000u) break;
        pos += total;
    }
    return pos;
}

bool find_first_frame(mp3_stream *s, uint32_t start, uint32_t *off_out,
                      Mp3FrameHeader *hdr_out)
{
    uint32_t pos = start;
    uint32_t scanned = 0;
    while (scanned < kMaxFirstFrameScanBytes) {
        const uint32_t got = read_at(s, pos, s->scan_buf, kScanBufBytes);
        if (got < 4) return false;
        for (uint32_t i = 0; i + 4 <= got; ++i) {
            Mp3FrameHeader h;
            if (!parse_frame_header(s->scan_buf + i, &h)) continue;
            const uint32_t candidate = pos + i;
            const uint32_t next_off = candidate + h.frame_len;
            uint8_t next_raw[4];
            const uint8_t *next_ptr = nullptr;
            if (next_off >= pos && next_off + 4 <= pos + got) {
                next_ptr = s->scan_buf + (next_off - pos);
            } else if (read_at(s, next_off, next_raw, 4) == 4) {
                next_ptr = next_raw;
            } else {
                continue;
            }
            Mp3FrameHeader next_h;
            if (!parse_frame_header(next_ptr, &next_h) ||
                !same_format(h, next_h)) {
                continue;
            }
            *off_out = candidate;
            *hdr_out = h;
            return true;
        }
        if (got < kScanBufBytes) break;
        pos += got - 3;
        scanned += got;
    }
    return false;
}

bool push_offset(mp3_stream *s, uint32_t offset)
{
    if (s->index_count >= kMaxIndexedFrames) return false;
    if ((s->index_count % kOffsetChunkFrames) == 0) {
        Mp3OffsetChunk *chunk =
            (Mp3OffsetChunk *)media_alloc(sizeof(Mp3OffsetChunk));
        if (!chunk) return false;
        chunk->next = nullptr;
        if (s->index_tail) s->index_tail->next = chunk;
        else s->index_head = chunk;
        s->index_tail = chunk;
    }
    s->index_tail->offsets[s->index_count % kOffsetChunkFrames] = offset;
    ++s->index_count;
    return true;
}

bool get_offset(mp3_stream *s, uint32_t index, uint32_t *offset)
{
    if (!s || index >= s->index_count) return false;
    const uint32_t chunk_index = index / kOffsetChunkFrames;
    const uint32_t within = index % kOffsetChunkFrames;
    Mp3OffsetChunk *chunk = s->index_head;
    for (uint32_t i = 0; i < chunk_index && chunk != nullptr; ++i) {
        chunk = chunk->next;
    }
    if (!chunk) return false;
    *offset = chunk->offsets[within];
    return true;
}

uint32_t compute_total_frames(mp3_stream *s, uint32_t frame_count)
{
    const uint64_t decoded = (uint64_t)frame_count * s->samples_per_frame;
    if (s->header_present && s->header_has_count) {
        const uint64_t padding_delay =
            (uint64_t)s->enc_delay +
            (s->enc_padding > kDecoderDelaySamples ? s->enc_padding
                                                    : kDecoderDelaySamples);
        if (decoded <= padding_delay) return 0;
        return (uint32_t)(decoded - padding_delay);
    }
    const uint64_t trim = s->header_present ? s->start_skip : 0;
    if (decoded <= trim) return 0;
    return (uint32_t)(decoded - trim);
}

bool ensure_index(mp3_stream *s, uint32_t need,
                  const volatile uint32_t *cancel_gen = nullptr,
                  uint32_t cancel_expected = 0)
{
    if (s->known_frame_count && need > s->known_frame_count) {
        need = s->known_frame_count;
    }
    if (need > kMaxIndexedFrames) need = kMaxIndexedFrames;
    while (s->index_count < need && !s->index_complete) {
        if (cancel_gen != nullptr && *cancel_gen != cancel_expected) {
            return false;
        }
        if (s->next_scan_off < s->scan_buf_start ||
            s->next_scan_off + 4 > s->scan_buf_start + s->scan_buf_len) {
            const uint32_t got =
                read_at(s, s->next_scan_off, s->scan_buf, kScanBufBytes);
            if (got < 4) {
                s->index_complete = true;
                break;
            }
            s->scan_buf_start = s->next_scan_off;
            s->scan_buf_len = got;
        }
        const uint8_t *p = s->scan_buf +
            (s->next_scan_off - s->scan_buf_start);
        Mp3FrameHeader h;
        if (!parse_frame_header(p, &h) ||
            h.sample_rate != s->sample_rate ||
            h.samples_per_frame != s->samples_per_frame ||
            h.channels != s->channels ||
            h.raw_version != s->raw_version) {
            s->index_complete = true;
            break;
        }
        if (!push_offset(s, s->next_scan_off)) {
            s->index_complete = true;
            break;
        }
        s->next_scan_off += h.frame_len;
        if (s->known_frame_count > 0 &&
            s->index_count >= s->known_frame_count) {
            s->index_complete = true;
        }
    }
    return s->index_count >= need;
}

void destroy_stream(mp3_stream *s)
{
    if (!s) return;
    Mp3OffsetChunk *chunk = s->index_head;
    while (chunk) {
        Mp3OffsetChunk *next = chunk->next;
        media_free(chunk);
        chunk = next;
    }
    media_free(s->scan_buf);
    media_free(s->in_buf);
    media_free(s->pcm_buf);
    media_free(s->cache_buf);
    if (s->decoder) {
        s->decoder->reset();
        if (s->decoder_shared) s_shared_decoder_busy = false;
        else delete s->decoder;
    }
    delete s;
}

}  // namespace

extern "C" void mp3_stream_preinit(void)
{
    static bool done = false;
    if (done) return;
    done = true;
    uint8_t out[4] = {0};
    size_t consumed = 0, samples = 0;
    const micro_mp3::Mp3Result r = s_shared_decoder.decode(
        nullptr, 0, out, sizeof(out), consumed, samples);
    s_shared_decoder.reset();
    printf("[MP3] decoder preinit result=%d\n", (int)r);
}

extern "C" mp3_stream_t *mp3_stream_open(uint32_t handle,
                                         mp3_stream_seek_fn seek_fn,
                                         mp3_stream_read_fn read_fn,
                                         mp3_stream_info_t *info)
{
    if (!seek_fn || !read_fn || !info) return nullptr;
    mp3_stream *s = new (std::nothrow) mp3_stream();
    if (!s) return nullptr;
    s->handle = handle;
    s->seek_fn = seek_fn;
    s->read_fn = read_fn;
    if (!s_shared_decoder_busy) {
        s->decoder = &s_shared_decoder;
        s->decoder_shared = true;
        s_shared_decoder_busy = true;
        s_shared_decoder.reset();
    } else {
        s->decoder = new (std::nothrow) micro_mp3::Mp3Decoder();
        s->decoder_shared = false;
        if (!s->decoder) {
            destroy_stream(s);
            return nullptr;
        }
    }
    s->scan_buf = (uint8_t *)media_alloc(kScanBufBytes);
    s->in_buf = (uint8_t *)fast_alloc(kInputBufBytes);
    s->pcm_buf =
        (int16_t *)fast_alloc(micro_mp3::MP3_MIN_OUTPUT_BUFFER_BYTES);
    s->cache_buf = (uint8_t *)media_alloc(kCacheBytes);
    if (!s->scan_buf || !s->in_buf || !s->pcm_buf || !s->cache_buf) {
        destroy_stream(s);
        return nullptr;
    }
    s->cache_off = 0;
    s->cache_len = 0;
    s->cache_pos = 0;

    const uint32_t start = skip_id3v2(s, 0);
    uint32_t first_off = 0;
    Mp3FrameHeader h;
    if (!find_first_frame(s, start, &first_off, &h)) {
        destroy_stream(s);
        return nullptr;
    }
    s->sample_rate = h.sample_rate;
    s->samples_per_frame = h.samples_per_frame;
    s->channels = h.channels;
    s->raw_version = h.raw_version;

    if (h.frame_len > kInputBufBytes ||
        read_at(s, first_off, s->in_buf, h.frame_len) != h.frame_len) {
        destroy_stream(s);
        return nullptr;
    }
    bool is_header = false;
    uint16_t enc_delay = 0, enc_padding = 0;
    uint32_t frame_count = 0;
    parse_vbr_header(s->in_buf, h.frame_len, s->raw_version, s->channels,
                     &is_header, &enc_delay, &enc_padding, &frame_count);
    s->header_present = is_header;
    s->enc_delay = enc_delay;
    s->enc_padding = enc_padding;
    s->header_has_count = is_header && frame_count > 0;
    s->start_skip = is_header
        ? (uint32_t)enc_delay + kDecoderDelaySamples : 0;
    s->next_scan_off = is_header ? first_off + h.frame_len : first_off;
    s->scan_buf_len = 0;

    if (s->header_has_count) {
        if (frame_count > kMaxIndexedFrames) {
            destroy_stream(s);
            return nullptr;
        }
        s->known_frame_count = frame_count;
        s->total_frames = compute_total_frames(s, frame_count);
    } else {
        /* No Xing/VBRI frame count: walk the frame headers once so the track
         * length and seek index are known. */
        while (!s->index_complete && s->index_count < kMaxIndexedFrames) {
            if (!ensure_index(s, s->index_count + 1) && s->index_complete) {
                break;
            }
        }
        if (s->index_count >= kMaxIndexedFrames) s->index_complete = true;
        s->known_frame_count = s->index_count;
        s->total_frames = compute_total_frames(s, s->known_frame_count);
    }

    if (s->total_frames == 0) {
        destroy_stream(s);
        return nullptr;
    }
    info->sample_rate = s->sample_rate;
    info->total_frames = s->total_frames;
    info->samples_per_frame = s->samples_per_frame;
    info->channels = s->channels;
    return s;
}

static uint32_t read_frames_impl(mp3_stream_t *stream, uint32_t start_frame,
                                 int16_t *dest, uint32_t frames,
                                 const volatile uint32_t *cancel_gen,
                                 uint32_t cancel_expected)
{
    mp3_stream *s = stream;
    if (!s || !dest || frames == 0 || s->samples_per_frame == 0 ||
        s->total_frames == 0) {
        return 0;
    }
    auto canceled = [&]() -> bool {
        return cancel_gen != nullptr && *cancel_gen != cancel_expected;
    };
    if (start_frame >= s->total_frames) return 0;
    if (frames > s->total_frames - start_frame) {
        frames = s->total_frames - start_frame;
    }
    const uint32_t spf = s->samples_per_frame;
    const uint64_t raw_target = (uint64_t)start_frame + s->start_skip;
    const uint64_t raw_last =
        (uint64_t)(start_frame + frames - 1) + s->start_skip;
    const uint32_t target_frame = (uint32_t)(raw_target / spf);
    uint32_t end_frame = (uint32_t)(raw_last / spf);
    if (s->known_frame_count > 0 && end_frame >= s->known_frame_count) {
        end_frame = s->known_frame_count - 1;
    }

    if (!ensure_index(s, end_frame + 1, cancel_gen, cancel_expected)) {
        if (canceled() || s->index_count == 0 ||
            target_frame >= s->index_count) {
            return 0;
        }
        if (end_frame >= s->index_count) end_frame = s->index_count - 1;
    }
    if (target_frame >= s->index_count || canceled()) {
        return 0;
    }

    uint32_t first_frame = target_frame;
    uint32_t reservoir_bytes = 0;
    uint32_t pre_roll_frames = 0;
    while (first_frame > 0 &&
           (reservoir_bytes < kPreRollReservoirBytes || pre_roll_frames < 2) &&
           pre_roll_frames < kMaxPreRollFrames) {
        uint32_t after = 0, before = 0;
        if (!get_offset(s, first_frame, &after) ||
            !get_offset(s, first_frame - 1, &before)) {
            break;
        }
        reservoir_bytes += after - before;
        --first_frame;
        ++pre_roll_frames;
    }

    uint32_t start_offset = 0;
    if (!get_offset(s, first_frame, &start_offset)) return 0;
    uint64_t to_skip =
        raw_target - (uint64_t)first_frame * s->samples_per_frame;

    s->decoder->reset();
    cache_seek(s, start_offset);

    uint8_t *const in = s->in_buf;
    int16_t *const pcm = s->pcm_buf;
    uint32_t in_len = 0, in_pos = 0;
    bool eof = false;
    uint32_t frames_left = frames;
    uint32_t written = 0;
    uint32_t no_progress = 0;
    const uint32_t out_bytes = micro_mp3::MP3_MIN_OUTPUT_BUFFER_BYTES;
    const uint32_t max_iters = 64u + (frames / 64u) * 4u;

    for (uint32_t iter = 0; iter < max_iters && frames_left > 0; ++iter) {
        if (canceled()) {
            written = 0;
            break;
        }
        if (in_pos >= in_len && !eof) {
            uint32_t got = cache_read(s, in, kInputBufBytes);
            if (got > kInputBufBytes) got = kInputBufBytes;
            in_pos = 0;
            in_len = got;
            if (got == 0) eof = true;
        }
        if (in_pos >= in_len) {
            in_pos = 0;
            in_len = 0;
        }

        const size_t avail = (size_t)(in_len - in_pos);
        const uint8_t *in_ptr = avail ? in + in_pos : nullptr;
        size_t consumed = 0, samples = 0;
        const micro_mp3::Mp3Result result = s->decoder->decode(
            in_ptr, avail, (uint8_t *)pcm, out_bytes, consumed, samples);
        if (consumed > avail) consumed = avail;
        in_pos += (uint32_t)consumed;

        if (result == micro_mp3::MP3_STREAM_INFO_READY ||
            result == micro_mp3::MP3_STREAM_INFO_CHANGED) {
            if (s->decoder->get_sample_rate() != s->sample_rate ||
                s->decoder->get_channels() != s->channels) {
                break;
            }
            no_progress = 0;
            continue;
        }
        if (result == micro_mp3::MP3_DECODE_ERROR) {
            /* A dropped frame advances the decoder timeline by one frame.
             * Keep the pre-roll skip aligned to the original stream if this
             * happens before the target sample. */
            if (to_skip >= spf) to_skip -= spf;
            else if (to_skip > 0) to_skip = 0;
            no_progress = 0;
            continue;
        }
        if (result < 0) break;

        if (samples > 0) {
            no_progress = 0;
            size_t source_frame = 0;
            size_t count = samples;
            if (to_skip > 0) {
                if ((uint64_t)count <= to_skip) {
                    to_skip -= count;
                    continue;
                }
                source_frame = (size_t)to_skip;
                count -= source_frame;
                to_skip = 0;
            }
            const size_t copy = count < frames_left ? count : frames_left;
            std::memcpy(dest,
                        pcm + source_frame * (size_t)s->channels,
                        copy * (size_t)s->channels * sizeof(int16_t));
            dest += copy * (size_t)s->channels;
            frames_left -= (uint32_t)copy;
            written += (uint32_t)copy;
            continue;
        }

        if (consumed > 0) {
            no_progress = 0;
            continue;
        }
        if (avail == 0 && eof) break;
        if (avail > 0) {
            if (in_pos > 0) {
                std::memmove(in, in + in_pos, in_len - in_pos);
                in_len -= in_pos;
                in_pos = 0;
            }
            if (!eof && in_len < kInputBufBytes) {
                const uint32_t got = cache_read(
                    s, in + in_len, kInputBufBytes - in_len);
                if (got == 0) eof = true;
                else in_len += got > kInputBufBytes - in_len
                    ? kInputBufBytes - in_len : got;
            }
        }
        if (++no_progress > 4) break;
    }
    return written;
}

extern "C" uint32_t mp3_stream_read_frames(mp3_stream_t *stream,
                                           uint32_t start_frame,
                                           int16_t *dest, uint32_t frames)
{
    return read_frames_impl(stream, start_frame, dest, frames, nullptr, 0);
}

extern "C" uint32_t mp3_stream_read_frames_cancelable(
    mp3_stream_t *stream, uint32_t start_frame, int16_t *dest,
    uint32_t frames, const volatile uint32_t *gen_ptr, uint32_t gen_expected)
{
    return read_frames_impl(stream, start_frame, dest, frames,
                            gen_ptr, gen_expected);
}

extern "C" void mp3_stream_close(mp3_stream_t *stream)
{
    destroy_stream(stream);
}
