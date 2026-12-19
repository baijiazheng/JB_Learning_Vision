/* RM frame reader, CRC per RM2027 V1.0.0 Appendix 1.
 * C99, no allocation; feed from a single task. All byte reads are bounded. */
#ifndef REFEREE_STREAM_H
#define REFEREE_STREAM_H
#include <stdint.h>
#include <stddef.h>
#include <string.h>

/* Parser capacity. Common link payload limit is enforced in the decoder. */
#define REF_STREAM_MAX_FRAME 127u
#define REF_STREAM_SOF 0xA5u
#define REF_STREAM_OVERHEAD 9u

typedef struct {
    uint8_t buf[REF_STREAM_MAX_FRAME];
    size_t used;
    uint32_t valid, bad_header, bad_crc16, oversized, discarded, partial_reset;
} RefStream_t;

typedef void (*RefStream_OnFrame)(void *ctx, uint16_t cmd, uint8_t seq,
                                  const uint8_t *payload, uint16_t len);

static inline uint16_t RefStream_U16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}
static inline uint8_t RefStream_CRC8(const uint8_t *p, size_t n) {
    uint8_t crc = 0xffu;
    while (n--) {
        unsigned i;
        crc ^= *p++;
        for (i = 0; i < 8; ++i)
            crc = (uint8_t)((crc >> 1) ^ ((crc & 1u) ? 0x8cu : 0u));
    }
    return crc;
}
static inline uint16_t RefStream_CRC16(const uint8_t *p, size_t n) {
    uint16_t crc = 0xffffu;
    while (n--) {
        unsigned i;
        crc ^= *p++;
        for (i = 0; i < 8; ++i)
            crc = (uint16_t)((crc >> 1) ^ ((crc & 1u) ? 0x8408u : 0u));
    }
    return crc;
}
static inline void RefStream_Consume(RefStream_t *s, size_t n) {
    s->used -= n;
    if (s->used) memmove(s->buf, s->buf + n, s->used);
}
static inline void RefStream_ResetPartial(RefStream_t *s) {
    if (s->used) {
        s->discarded += (uint32_t)s->used;
        s->partial_reset++;
        s->used = 0;
    }
}
static inline void RefStream_Drain(RefStream_t *s, RefStream_OnFrame cb, void *ctx) {
    while (s->used) {
        size_t n = 0, total;
        uint16_t len;
        while (n < s->used && s->buf[n] != REF_STREAM_SOF) ++n;
        if (n) {
            s->discarded += (uint32_t)n;
            RefStream_Consume(s, n);
        }
        if (s->used < 5u) return;
        if (RefStream_CRC8(s->buf, 4u) != s->buf[4]) {
            s->bad_header++; s->discarded++;
            RefStream_Consume(s, 1u); continue;
        }
        len = RefStream_U16(s->buf + 1);
        total = (size_t)len + REF_STREAM_OVERHEAD;
        if (total > REF_STREAM_MAX_FRAME) {
            s->oversized++; s->discarded++;
            RefStream_Consume(s, 1u); continue;
        }
        if (s->used < total) return;
        if (RefStream_CRC16(s->buf, total - 2u) != RefStream_U16(s->buf + total - 2u)) {
            s->bad_crc16++; s->discarded++;
            RefStream_Consume(s, 1u); continue;
        }
        s->valid++;
        if (cb) cb(ctx, RefStream_U16(s->buf + 5), s->buf[3], s->buf + 7, len);
        RefStream_Consume(s, total);
    }
}
static inline void RefStream_Feed(RefStream_t *s, const uint8_t *p, size_t n,
                                  RefStream_OnFrame cb, void *ctx) {
    while (n) {
        size_t room = REF_STREAM_MAX_FRAME - s->used;
        size_t count;
        if (!room) { RefStream_ResetPartial(s); room = REF_STREAM_MAX_FRAME; }
        count = n < room ? n : room;
        memcpy(s->buf + s->used, p, count);
        s->used += count; p += count; n -= count;
        RefStream_Drain(s, cb, ctx);
    }
}
#endif
