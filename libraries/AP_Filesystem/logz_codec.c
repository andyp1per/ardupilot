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

    // Fixed Huffman codes of RFC 1951 section 3.2.6, sent starting from
    // their most significant bit: store them reversed
    for (i = 0; i < 144; i++) {
        w->literal_code[i] = reverse_bits((uint16_t)(0x30u + i), 8);
    }
    for (i = 144; i < 256; i++) {
        w->literal_code[i] = reverse_bits((uint16_t)(0x190u + (i - 144u)), 9);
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

// Empty stored block, not the final one: three bits of block header, the
// rest of the byte, then LEN = 0 and NLEN = 0xFFFF. Ends on a byte boundary.
static void put_sync_flush(logz_bit_writer_t *bw)
{
    put_bits(bw, 0, 3);
    if (bw->count) {
        put_bits(bw, 0, (uint8_t)(8 - bw->count));
    }
    put_bits(bw, 0, 8);
    put_bits(bw, 0, 8);
    put_bits(bw, 0xFF, 8);
    put_bits(bw, 0xFF, 8);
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

// Compresses in[0..n) as one block with the fixed Huffman codes, not the
// final one, followed by an empty stored block, into out[0..out_max).
// Returns the length, or 0 when it does not fit in out_max bytes.
static uint32_t deflate_fixed(logz_work_t *w, const uint8_t *in, uint32_t n, uint8_t *out, uint32_t out_max)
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

    // BFINAL = 0, BTYPE = 01 (fixed Huffman codes)
    put_bits(&bw, 0, 1);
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

    // End of block (code 256: seven zero bits)
    put_bits(&bw, 0, 7);
    put_sync_flush(&bw);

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

uint32_t logz_encode_block(logz_work_t *w, const uint8_t *in, uint32_t n, uint8_t *out)
{
    // A compressed piece is only worth sending when shorter than a stored one
    const uint32_t len = deflate_fixed(w, in, n, out, n + 4);
    if (len) {
        return len;
    }

    // Stored block, not the final one: BFINAL = 0 and BTYPE = 00 in the
    // first three bits, the rest of the byte zero, LEN, NLEN, the bytes
    out[0] = 0;
    put_u16(out + 1, n);
    put_u16(out + 3, ~n & 0xFFFFu);
    memcpy(out + 5, in, n);
    return n + 5;
}

uint32_t logz_put_gzip_header(uint8_t *out, const char *name)
{
    const uint32_t name_len = name != NULL ? (uint32_t)strlen(name) : 0;
    uint32_t pos = 10;

    out[0] = 0x1F;
    out[1] = 0x8B;
    // compression method DEFLATE
    out[2] = 8;
    // flags: FNAME when there is a name
    out[3] = 0;
    // modification time unknown
    put_u32(out + 4, 0);
    // extra flags, operating system unknown
    out[8] = 0;
    out[9] = 255;

    if (name_len > 0 && name_len <= LOGZ_GZIP_NAME_MAX) {
        out[3] = 0x08;
        memcpy(out + pos, name, name_len + 1);
        pos += name_len + 1;
    }
    return pos;
}

void logz_put_gzip_trailer(uint8_t *out, uint32_t crc, uint32_t size)
{
    // Empty final block with the fixed codes: BFINAL = 1, BTYPE = 01, end
    // of block (seven zero bits), padded to a byte
    out[0] = 0x03;
    out[1] = 0x00;
    put_u32(out + 2, crc);
    put_u32(out + 6, size);
}
