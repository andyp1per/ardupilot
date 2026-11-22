/*
   Block codec of the compressed log download; see logz_codec.h.
 */
#include "logz_codec.h"

#include <string.h>

#ifndef LOGZ_MIN_MATCH
#define LOGZ_MIN_MATCH 3u
#endif
#define LOGZ_MAX_MATCH 258u
// A match of the minimum length further away than this costs more bits than
// the literals it replaces
#ifndef LOGZ_TOO_FAR
#define LOGZ_TOO_FAR 4096u
#endif

static uint16_t reverse_bits(uint16_t value, uint8_t bits)
{
    uint16_t result = 0;
    while (bits--) {
        result = (uint16_t)((result << 1) | (value & 1u));
        value >>= 1;
    }
    return result;
}

void logz_init(logz_work_t *w)
{
    uint16_t i;

    memset(w, 0, sizeof(*w));
    w->len[LOGZ_FMT_ID] = LOGZ_FMT_LEN;

    // Fixed Huffman codes of RFC 1951 section 3.2.6, sent starting from
    // their most significant bit: store them reversed
    for (i = 0; i < 144; i++) {
        w->literal_code[i] = reverse_bits((uint16_t)(0x30u + i), 8);
    }
    for (i = 144; i < 256; i++) {
        w->literal_code[i] = reverse_bits((uint16_t)(0x190u + (i - 144u)), 9);
    }
}

void logz_scan_formats(logz_work_t *w, const uint8_t *data, uint32_t n)
{
    uint32_t p = 0;

    while (p + 3 <= n) {
        if (data[p] == LOGZ_HEAD1 && data[p + 1] == LOGZ_HEAD2) {
            const uint8_t id = data[p + 2];
            const uint32_t len = w->len[id];
            if (len > 3 && p + len <= n) {
                if (id == LOGZ_FMT_ID) {
                    // FMT body: type, length, name[4], format[16], labels[64]
                    const uint8_t type = data[p + 3];
                    const uint8_t length = data[p + 4];
                    if (type != LOGZ_FMT_ID && length > 3) {
                        w->len[type] = length;
                    }
                }
                p += len;
                continue;
            }
        }
        p++;
    }
}

void logz_filter(logz_work_t *w, const uint8_t *in, uint32_t n, uint8_t *out)
{
    uint32_t p, s, pos;
    uint16_t id;

    memset(w->count, 0, sizeof(w->count));
    memset(w->seen, 0, sizeof(w->seen));
    memset(w->last, 0, sizeof(w->last));

    // Pass 1: count the messages per id; s becomes the length of the skeleton
    s = 0;
    for (p = 0; p < n;) {
        if (p + 3 <= n && in[p] == LOGZ_HEAD1 && in[p + 1] == LOGZ_HEAD2) {
            const uint32_t len = w->len[in[p + 2]];
            if (len > 3 && p + len <= n) {
                w->count[in[p + 2]]++;
                p += len;
                s += 3;
                continue;
            }
        }
        p++;
        s++;
    }

    // The sections follow the skeleton, in ascending id order
    pos = s;
    for (id = 0; id < 256; id++) {
        w->base[id] = (uint16_t)pos;
        if (w->count[id]) {
            pos += (uint32_t)w->count[id] * (w->len[id] - 3u);
        }
    }

    // Pass 2: write the skeleton and scatter the bodies into their sections
    s = 0;
    for (p = 0; p < n;) {
        if (p + 3 <= n && in[p] == LOGZ_HEAD1 && in[p + 1] == LOGZ_HEAD2) {
            const uint8_t mid = in[p + 2];
            const uint32_t len = w->len[mid];
            if (len > 3 && p + len <= n) {
                const uint32_t body_len = len - 3;
                const uint8_t *body = in + p + 3;
                const uint32_t stride = w->count[mid];
                uint8_t *dst = out + w->base[mid] + w->seen[mid];
                uint32_t k;

                out[s++] = LOGZ_HEAD1;
                out[s++] = LOGZ_HEAD2;
                out[s++] = mid;

                if (w->last[mid]) {
                    const uint8_t *previous = in + w->last[mid];
                    for (k = 0; k < body_len; k++, dst += stride) {
                        *dst = (uint8_t)(body[k] - previous[k]);
                    }
                } else {
                    for (k = 0; k < body_len; k++, dst += stride) {
                        *dst = body[k];
                    }
                }

                // p + 3 is never zero, so zero can mean "no previous message"
                w->last[mid] = (uint16_t)(p + 3);
                w->seen[mid]++;
                p += len;
                continue;
            }
        }
        out[s++] = in[p++];
    }
}

typedef struct {
    uint8_t *out;
    uint32_t pos;
    uint32_t max;
    uint32_t bits;
    uint8_t count;
    uint8_t overflow;
} logz_bit_writer_t;

static inline void put_bits(logz_bit_writer_t *bw, uint32_t value, uint8_t count)
{
    // At most 7 bits are pending and at most 13 are added
    bw->bits |= value << bw->count;
    bw->count = (uint8_t)(bw->count + count);
    while (bw->count >= 8) {
        if (bw->pos < bw->max) {
            bw->out[bw->pos++] = (uint8_t)bw->bits;
        } else {
            bw->overflow = 1;
        }
        bw->bits >>= 8;
        bw->count = (uint8_t)(bw->count - 8);
    }
}

static inline uint8_t floor_log2(uint32_t value)
{
    return (uint8_t)(31 - __builtin_clz(value));
}

static void put_match(logz_bit_writer_t *bw, uint32_t length, uint32_t distance)
{
    uint32_t l = length - 3;
    uint32_t d = distance - 1;
    uint32_t code;
    uint8_t extra;

    // Length: codes 257..285; 257..279 have 7 bits (0000000 + n), 280..287
    // have 8 bits (11000000 + n)
    if (l < 8) {
        code = 257 + l;
        extra = 0;
    } else if (length == LOGZ_MAX_MATCH) {
        code = 285;
        extra = 0;
    } else {
        const uint8_t n = floor_log2(l);
        extra = (uint8_t)(n - 2);
        code = 265u + 4u * (n - 3u) + ((l >> extra) & 3u);
    }
    if (code < 280) {
        put_bits(bw, reverse_bits((uint16_t)(code - 256u), 7), 7);
    } else {
        put_bits(bw, reverse_bits((uint16_t)(0xC0u + (code - 280u)), 8), 8);
    }
    if (extra) {
        put_bits(bw, l & ((1u << extra) - 1u), extra);
    }

    // Distance: 30 codes of 5 bits
    if (d < 4) {
        code = d;
        extra = 0;
    } else {
        const uint8_t n = floor_log2(d);
        extra = (uint8_t)(n - 1);
        code = 2u * n + ((d >> extra) & 1u);
    }
    put_bits(bw, reverse_bits((uint16_t)code, 5), 5);
    if (extra) {
        put_bits(bw, d & ((1u << extra) - 1u), extra);
    }
}

static inline uint32_t hash_of(const uint8_t *p)
{
    const uint32_t value = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
    return (value * 2654435761u) >> (32 - LOGZ_HASH_BITS);
}

// Length of the match between in[candidate..] and in[p..], at most max
static inline uint32_t match_length(const uint8_t *in, uint32_t candidate, uint32_t p, uint32_t max)
{
    uint32_t length = 0;
    while (length < max && in[candidate + length] == in[p + length]) {
        length++;
    }
    return length;
}

uint32_t logz_deflate(logz_work_t *w, const uint8_t *in, uint32_t n, uint8_t *out, uint32_t out_max)
{
    logz_bit_writer_t bw;
    uint32_t p = 0;

    bw.out = out;
    bw.pos = 0;
    bw.max = out_max;
    bw.bits = 0;
    bw.count = 0;
    bw.overflow = 0;

    memset(w->hash, 0, sizeof(w->hash));

    // BFINAL = 1, BTYPE = 01 (fixed Huffman codes)
    put_bits(&bw, 1, 1);
    put_bits(&bw, 1, 2);

    while (p < n && !bw.overflow) {
        uint32_t length = 0;
        uint32_t distance = 0;

        if (p + 3 <= n) {
            const uint32_t h = hash_of(in + p);
            const uint32_t candidate = w->hash[h];
            w->hash[h] = (uint16_t)(p + 1);
            if (candidate) {
                const uint32_t max = (n - p) < LOGZ_MAX_MATCH ? (n - p) : LOGZ_MAX_MATCH;
                length = match_length(in, candidate - 1, p, max);
                distance = p - (candidate - 1);
            }
        }

        if (length >= LOGZ_MIN_MATCH && !(length == LOGZ_MIN_MATCH && distance > LOGZ_TOO_FAR)) {
#ifndef LOGZ_NO_LAZY
            // Lazy matching: when the next position has a longer match, send
            // this byte as a literal and take that one instead
            if (length < 32 && p + 4 <= n) {
                const uint32_t h = hash_of(in + p + 1);
                const uint32_t candidate = w->hash[h];
                if (candidate) {
                    const uint32_t max = (n - p - 1) < LOGZ_MAX_MATCH ? (n - p - 1) : LOGZ_MAX_MATCH;
                    const uint32_t next = match_length(in, candidate - 1, p + 1, max);
                    if (next > length) {
                        put_bits(&bw, w->literal_code[in[p]], in[p] < 144 ? 8 : 9);
                        w->hash[h] = (uint16_t)(p + 2);
                        p++;
                        length = next;
                        distance = p - (candidate - 1);
                    }
                }
            }
#endif
            put_match(&bw, length, distance);
            // Remember the positions inside the match too
            {
                uint32_t i;
                for (i = 1; i < length && p + i + 3 <= n; i++) {
                    w->hash[hash_of(in + p + i)] = (uint16_t)(p + i + 1);
                }
            }
            p += length;
        } else {
            put_bits(&bw, w->literal_code[in[p]], in[p] < 144 ? 8 : 9);
            p++;
        }
    }

    // End of block (code 256: seven zero bits), then flush the last byte
    put_bits(&bw, 0, 7);
    put_bits(&bw, 0, 7);

    return bw.overflow ? 0 : bw.pos;
}

static void put_u16(uint8_t *out, uint32_t value)
{
    out[0] = (uint8_t)value;
    out[1] = (uint8_t)(value >> 8);
}

static void put_u32(uint8_t *out, uint32_t value)
{
    put_u16(out, value & 0xFFFFu);
    put_u16(out + 2, value >> 16);
}

uint32_t logz_put_stream_header(const logz_work_t *w, uint8_t *out, uint32_t log_size,
                                uint32_t start_offset, uint16_t list_entry, uint16_t file_number)
{
    uint32_t pos = LOGZ_STREAM_HEADER_SIZE;
    uint16_t types = 0;
    uint16_t id;

    for (id = 0; id < 256; id++) {
        if (w->len[id] > 3) {
            out[pos++] = (uint8_t)id;
            out[pos++] = w->len[id];
            types++;
        }
    }

    out[0] = 'A';
    out[1] = 'L';
    out[2] = 'Z';
    out[3] = '1';
    out[4] = LOGZ_VERSION;
    out[5] = 0;
    put_u16(out + 6, pos);
    put_u32(out + 8, log_size);
    put_u32(out + 12, start_offset);
    put_u32(out + 16, LOGZ_BLOCK_SIZE);
    put_u16(out + 20, list_entry);
    put_u16(out + 22, file_number);
    put_u16(out + 24, types);

    return pos;
}

uint32_t logz_encode_block(logz_work_t *w, uint8_t *raw, uint32_t n, uint8_t *scratch, uint32_t crc)
{
    uint8_t flags = LOGZ_FLAG_FILTERED;
    uint32_t payload;

    logz_filter(w, raw, n, scratch);

    // Only worth sending compressed when it is smaller than the block itself
    payload = n > 1 ? logz_deflate(w, scratch, n, raw + LOGZ_BLOCK_HEADER_SIZE, n - 1) : 0;
    if (payload) {
        flags |= LOGZ_FLAG_DEFLATED;
    } else {
        memcpy(raw + LOGZ_BLOCK_HEADER_SIZE, scratch, n);
        payload = n;
    }

    raw[0] = LOGZ_BLOCK_MARKER;
    raw[1] = flags;
    put_u16(raw + 2, n - 1);
    put_u16(raw + 4, payload - 1);
    put_u16(raw + 6, 0);
    put_u32(raw + 8, crc);

    return LOGZ_BLOCK_HEADER_SIZE + payload;
}

void logz_put_trailer(uint8_t *out, uint32_t raw_bytes, uint32_t crc, uint32_t compress_usec)
{
    out[0] = LOGZ_TRAILER_MARKER;
    out[1] = 0;
    put_u16(out + 2, 0);
    put_u32(out + 4, raw_bytes);
    put_u32(out + 8, crc);
    put_u32(out + 12, compress_usec);
}
