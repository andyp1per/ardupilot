/*
   Block codec of the compressed log download; see logz_codec.h.
 */
#include "logz_codec.h"

#include <string.h>

#ifndef LOGZ_MIN_MATCH
#define LOGZ_MIN_MATCH 3u
#endif
#define LOGZ_MAX_MATCH 258u
// A match of the minimum length further away than this usually costs more
// bits than the literals it replaces
#ifndef LOGZ_TOO_FAR
#define LOGZ_TOO_FAR 4096u
#endif

// symbol 256 of the literal/length alphabet ends a block
#define LOGZ_END_OF_BLOCK 256u
// longest code of the literal/length and distance alphabets, and of the
// code length alphabet of the dynamic block header (RFC 1951 3.2.7)
#define LOGZ_MAX_CODE_BITS 15u
#define LOGZ_MAX_CODELEN_BITS 7u

// order in which the dynamic block header sends the code lengths of the
// code length alphabet
static const uint8_t codelen_order[LOGZ_CODELEN_CODES] = {
    16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15
};

static uint16_t reverse_bits(uint16_t value, uint8_t bits)
{
    uint16_t result = 0;
    while (bits--) {
        result = (uint16_t)((result << 1) | (value & 1u));
        value >>= 1;
    }
    return result;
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
    // At most 7 bits are pending and at most 15 are added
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

// One literal of LZ77: counted when bw is NULL, otherwise written
static inline void put_literal(logz_work_t *w, logz_bit_writer_t *bw, uint8_t c)
{
    if (bw == NULL) {
        w->ll_freq[c]++;
        return;
    }
    put_bits(bw, w->ll_code[c], w->ll_len[c]);
}

// One match of LZ77: counted when bw is NULL, otherwise written
static void put_match(logz_work_t *w, logz_bit_writer_t *bw, uint32_t length, uint32_t distance)
{
    const uint32_t l = length - 3;
    const uint32_t d = distance - 1;
    uint32_t length_code, distance_code;
    uint8_t length_extra, distance_extra;

    // Length: codes 257..285
    if (l < 8) {
        length_code = 257 + l;
        length_extra = 0;
    } else if (length == LOGZ_MAX_MATCH) {
        length_code = 285;
        length_extra = 0;
    } else {
        const uint8_t n = floor_log2(l);
        length_extra = (uint8_t)(n - 2);
        length_code = 265u + 4u * (n - 3u) + ((l >> length_extra) & 3u);
    }

    // Distance: codes 0..29
    if (d < 4) {
        distance_code = d;
        distance_extra = 0;
    } else {
        const uint8_t n = floor_log2(d);
        distance_extra = (uint8_t)(n - 1);
        distance_code = 2u * n + ((d >> distance_extra) & 1u);
    }

    if (bw == NULL) {
        w->ll_freq[length_code]++;
        w->d_freq[distance_code]++;
        w->extra_bits += length_extra + distance_extra;
        return;
    }
    put_bits(bw, w->ll_code[length_code], w->ll_len[length_code]);
    if (length_extra) {
        put_bits(bw, l & ((1u << length_extra) - 1u), length_extra);
    }
    put_bits(bw, w->d_code[distance_code], w->d_len[distance_code]);
    if (distance_extra) {
        put_bits(bw, d & ((1u << distance_extra) - 1u), distance_extra);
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

// LZ77 over in[0..n): counts the symbols in w (bw NULL) or writes them with
// the codes in w. It starts from an empty hash table, so both passes over
// the same bytes make the same choices.
static void lz77(logz_work_t *w, const uint8_t *in, uint32_t n, logz_bit_writer_t *bw)
{
    uint32_t p = 0;

    memset(w->hash, 0, sizeof(w->hash));

    while (p < n) {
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
                        put_literal(w, bw, in[p]);
                        w->hash[h] = (uint16_t)(p + 2);
                        p++;
                        length = next;
                        distance = p - (candidate - 1);
                    }
                }
            }
#endif
            put_match(w, bw, length, distance);
            // Remember the positions inside the match too
            {
                uint32_t i;
                for (i = 1; i < length && p + i + 3 <= n; i++) {
                    w->hash[hash_of(in + p + i)] = (uint16_t)(p + i + 1);
                }
            }
            p += length;
        } else {
            put_literal(w, bw, in[p]);
            p++;
        }
    }
}

/*
  Code lengths of a Huffman code for the symbols freq[0..n) that occur, at
  most max_bits long, into len[0..n). The code is always complete and has at
  least two codes, as zlib's encoder makes them: a symbol that occurs alone
  gets a partner that never occurs, and an alphabet that is not used at all
  gets two codes of one bit.

  The lengths of an optimal code come from the in-place algorithm of Moffat
  and Katajainen ("In-place calculation of minimum-redundancy codes", 1995)
  over the weights in ascending order. Lengths beyond max_bits are then cut
  to max_bits and the code made complete again (Kraft's sum) by moving codes
  down one level, as miniz does; the shortest codes go to the most frequent
  symbols.
 */
static void build_lengths(logz_work_t *w, const uint16_t *freq, uint16_t n, uint8_t max_bits, uint8_t *len)
{
    uint32_t *const a = w->sort_weight;
    uint16_t *const sym = w->sort_sym;
    uint16_t num_codes[LOGZ_MAX_CODE_BITS + 1];
    uint16_t used = 0;
    uint16_t i;

    memset(len, 0, n);

    // the symbols that occur, by ascending frequency (ties by symbol)
    for (i = 0; i < n; i++) {
        if (freq[i] == 0) {
            continue;
        }
        uint16_t j = used++;
        while (j > 0 && a[j - 1] > freq[i]) {
            a[j] = a[j - 1];
            sym[j] = sym[j - 1];
            j--;
        }
        a[j] = freq[i];
        sym[j] = i;
    }

    if (used < 2) {
        const uint16_t first = used ? sym[0] : 0;
        len[first] = 1;
        len[first == 0 ? 1 : 0] = 1;
        return;
    }

    // Moffat-Katajainen: a[i] becomes the code length of sym[i]
    {
        int32_t root = 0, leaf = 2, next, avbl, used_nodes, depth;

        a[0] += a[1];
        for (next = 1; next < used - 1; next++) {
            if (leaf >= used || a[root] < a[leaf]) {
                a[next] = a[root];
                a[root++] = (uint32_t)next;
            } else {
                a[next] = a[leaf++];
            }
            if (leaf >= used || (root < next && a[root] < a[leaf])) {
                a[next] += a[root];
                a[root++] = (uint32_t)next;
            } else {
                a[next] += a[leaf++];
            }
        }
        a[used - 2] = 0;
        for (next = used - 3; next >= 0; next--) {
            a[next] = a[a[next]] + 1;
        }
        avbl = 1;
        used_nodes = 0;
        depth = 0;
        root = used - 2;
        next = used - 1;
        while (avbl > 0) {
            while (root >= 0 && (int32_t)a[root] == depth) {
                used_nodes++;
                root--;
            }
            while (avbl > used_nodes) {
                a[next--] = (uint32_t)depth;
                avbl--;
            }
            avbl = 2 * used_nodes;
            depth++;
            used_nodes = 0;
        }
    }

    // number of codes per length, the longer ones cut to max_bits
    memset(num_codes, 0, sizeof(num_codes));
    for (i = 0; i < used; i++) {
        num_codes[a[i] < max_bits ? a[i] : max_bits]++;
    }
    {
        uint32_t total = 0;
        uint8_t bits;

        for (bits = 1; bits <= max_bits; bits++) {
            total += (uint32_t)num_codes[bits] << (max_bits - bits);
        }
        while (total > (1u << max_bits)) {
            num_codes[max_bits]--;
            for (bits = max_bits - 1; bits > 0; bits--) {
                if (num_codes[bits]) {
                    num_codes[bits]--;
                    num_codes[bits + 1] += 2;
                    break;
                }
            }
            total--;
        }

        // shortest codes to the most frequent symbols, at the end of sym[]
        i = used;
        for (bits = 1; bits <= max_bits; bits++) {
            uint16_t k;
            for (k = num_codes[bits]; k > 0; k--) {
                len[sym[--i]] = bits;
            }
        }
    }
}

// Canonical Huffman codes for the lengths len[0..n) (RFC 1951 3.2.2), bit
// reversed as they are sent starting from their most significant bit
static void make_codes(const uint8_t *len, uint16_t n, uint16_t *code)
{
    uint16_t count[LOGZ_MAX_CODE_BITS + 1];
    uint16_t next[LOGZ_MAX_CODE_BITS + 1];
    uint16_t value = 0;
    uint16_t i;

    memset(count, 0, sizeof(count));
    for (i = 0; i < n; i++) {
        count[len[i]]++;
    }
    count[0] = 0;
    for (i = 1; i <= LOGZ_MAX_CODE_BITS; i++) {
        value = (uint16_t)((value + count[i - 1]) << 1);
        next[i] = value;
    }
    for (i = 0; i < n; i++) {
        code[i] = len[i] ? reverse_bits(next[len[i]]++, len[i]) : 0;
    }
}

// The fixed Huffman codes of RFC 1951 3.2.6
static void set_fixed_codes(logz_work_t *w)
{
    uint16_t i;

    for (i = 0; i < LOGZ_LITLEN_CODES; i++) {
        w->ll_len[i] = i < 144 ? 8 : i < 256 ? 9 : i < 280 ? 7 : 8;
    }
    for (i = 0; i < LOGZ_DIST_CODES; i++) {
        w->d_len[i] = 5;
    }
    make_codes(w->ll_len, LOGZ_LITLEN_CODES, w->ll_code);
    make_codes(w->d_len, LOGZ_DIST_CODES, w->d_code);
}

static inline uint8_t length_at(const logz_work_t *w, uint16_t i)
{
    return i < w->hlit ? w->ll_len[i] : w->d_len[i - w->hlit];
}

static inline void add_rle(logz_work_t *w, uint8_t symbol, uint8_t extra)
{
    w->rle_sym[w->rle_count] = symbol;
    w->rle_extra[w->rle_count] = extra;
    w->rle_count++;
    w->cl_freq[symbol]++;
}

// Run-length codes the code lengths for the dynamic block header (RFC 1951
// 3.2.7) into rle_sym/rle_extra, counting the symbols in cl_freq. A run may
// go on from the literal/length codes into the distance codes.
static void rle_lengths(logz_work_t *w)
{
    const uint16_t total = (uint16_t)(w->hlit + w->hdist);
    uint16_t i = 0;

    w->rle_count = 0;
    memset(w->cl_freq, 0, sizeof(w->cl_freq));

    while (i < total) {
        const uint8_t value = length_at(w, i);
        uint16_t run = 1;

        while (i + run < total && length_at(w, i + run) == value) {
            run++;
        }
        i = (uint16_t)(i + run);

        if (value == 0) {
            // 18: 11-138 zeros, 17: 3-10 zeros
            while (run >= 11) {
                const uint16_t r = run < 138 ? run : 138;
                add_rle(w, 18, (uint8_t)(r - 11));
                run = (uint16_t)(run - r);
            }
            if (run >= 3) {
                add_rle(w, 17, (uint8_t)(run - 3));
                run = 0;
            }
        } else {
            // the length itself, then 16: 3-6 more of it
            add_rle(w, value, 0);
            run--;
            while (run >= 3) {
                const uint16_t r = run < 6 ? run : 6;
                add_rle(w, 16, (uint8_t)(r - 3));
                run = (uint16_t)(run - r);
            }
        }
        while (run > 0) {
            add_rle(w, value, 0);
            run--;
        }
    }
}

// number of extra bits after a symbol of the code length alphabet
static inline uint8_t rle_extra_bits(uint8_t symbol)
{
    return symbol == 16 ? 2 : symbol == 17 ? 3 : symbol == 18 ? 7 : 0;
}

// Bits of the symbols counted in w with the code lengths in w, extra bits
// included
static uint32_t data_bits(const logz_work_t *w)
{
    uint32_t bits = w->extra_bits;
    uint16_t i;

    for (i = 0; i < LOGZ_LITLEN_CODES; i++) {
        bits += (uint32_t)w->ll_freq[i] * w->ll_len[i];
    }
    for (i = 0; i < LOGZ_DIST_CODES; i++) {
        bits += (uint32_t)w->d_freq[i] * w->d_len[i];
    }
    return bits;
}

// Makes the codes of a block with its own codes from the symbols counted in
// w, and returns the bits of its header after BFINAL and BTYPE
static uint32_t make_dynamic_codes(logz_work_t *w)
{
    uint32_t bits;
    uint16_t i;

    build_lengths(w, w->ll_freq, LOGZ_LITLEN_CODES, LOGZ_MAX_CODE_BITS, w->ll_len);
    build_lengths(w, w->d_freq, LOGZ_DIST_CODES, LOGZ_MAX_CODE_BITS, w->d_len);

    // at least 257 literal/length codes and one distance code are sent
    w->hlit = LOGZ_LITLEN_CODES;
    while (w->hlit > 257 && w->ll_len[w->hlit - 1] == 0) {
        w->hlit--;
    }
    w->hdist = LOGZ_DIST_CODES;
    while (w->hdist > 1 && w->d_len[w->hdist - 1] == 0) {
        w->hdist--;
    }

    rle_lengths(w);
    build_lengths(w, w->cl_freq, LOGZ_CODELEN_CODES, LOGZ_MAX_CODELEN_BITS, w->cl_len);
    w->hclen = LOGZ_CODELEN_CODES;
    while (w->hclen > 4 && w->cl_len[codelen_order[w->hclen - 1]] == 0) {
        w->hclen--;
    }

    // HLIT, HDIST, HCLEN, the lengths of the code length codes, the
    // run-length coded lengths
    bits = 5 + 5 + 4 + 3u * w->hclen;
    for (i = 0; i < w->rle_count; i++) {
        bits += w->cl_len[w->rle_sym[i]] + rle_extra_bits(w->rle_sym[i]);
    }

    make_codes(w->ll_len, LOGZ_LITLEN_CODES, w->ll_code);
    make_codes(w->d_len, LOGZ_DIST_CODES, w->d_code);
    make_codes(w->cl_len, LOGZ_CODELEN_CODES, w->cl_code);
    return bits;
}

static void put_dynamic_header(logz_work_t *w, logz_bit_writer_t *bw)
{
    uint16_t i;

    put_bits(bw, (uint32_t)(w->hlit - 257u), 5);
    put_bits(bw, (uint32_t)(w->hdist - 1u), 5);
    put_bits(bw, (uint32_t)(w->hclen - 4u), 4);
    for (i = 0; i < w->hclen; i++) {
        put_bits(bw, w->cl_len[codelen_order[i]], 3);
    }
    for (i = 0; i < w->rle_count; i++) {
        const uint8_t symbol = w->rle_sym[i];
        put_bits(bw, w->cl_code[symbol], w->cl_len[symbol]);
        if (rle_extra_bits(symbol)) {
            put_bits(bw, w->rle_extra[i], rle_extra_bits(symbol));
        }
    }
}

// Length in bytes of a piece whose block takes bits after its three header
// bits: the block, then the empty stored block on a byte boundary
static inline uint32_t piece_bytes(uint32_t bits)
{
    return (3u + bits + 3u + 7u) / 8u + 4u;
}

// Stored block, not the final one: BFINAL = 0 and BTYPE = 00 in the first
// three bits, the rest of the byte zero, LEN, NLEN, the bytes
static uint32_t put_stored(const uint8_t *in, uint32_t n, uint8_t *out)
{
    out[0] = 0;
    out[1] = (uint8_t)n;
    out[2] = (uint8_t)(n >> 8);
    out[3] = (uint8_t)~n;
    out[4] = (uint8_t)(~n >> 8);
    memcpy(out + 5, in, n);
    return n + 5;
}

uint32_t logz_encode_block(logz_work_t *w, const uint8_t *in, uint32_t n, uint8_t *out)
{
    logz_bit_writer_t bw;
    uint32_t dynamic_bits, fixed_bits;
    uint8_t use_dynamic;

    // Pass 1: count the symbols of LZ77
    memset(w->ll_freq, 0, sizeof(w->ll_freq));
    memset(w->d_freq, 0, sizeof(w->d_freq));
    w->extra_bits = 0;
    lz77(w, in, n, NULL);
    w->ll_freq[LOGZ_END_OF_BLOCK] = 1;

    // Size of the block with the fixed codes and with its own codes
    set_fixed_codes(w);
    fixed_bits = data_bits(w);
    dynamic_bits = make_dynamic_codes(w);
    dynamic_bits += data_bits(w);

    // Send the shortest of the three. A stored block always fits.
    use_dynamic = dynamic_bits < fixed_bits;
    if (piece_bytes(use_dynamic ? dynamic_bits : fixed_bits) >= n + 5) {
        return put_stored(in, n, out);
    }
    if (!use_dynamic) {
        set_fixed_codes(w);
    }

    // Pass 2: write the block
    bw.out = out;
    bw.pos = 0;
    bw.max = LOGZ_PIECE_MAX;
    bw.bits = 0;
    bw.count = 0;
    bw.overflow = 0;

    // BFINAL = 0, BTYPE = 10 (own codes) or 01 (fixed codes)
    put_bits(&bw, 0, 1);
    put_bits(&bw, use_dynamic ? 2 : 1, 2);
    if (use_dynamic) {
        put_dynamic_header(w, &bw);
    }
    lz77(w, in, n, &bw);
    put_bits(&bw, w->ll_code[LOGZ_END_OF_BLOCK], w->ll_len[LOGZ_END_OF_BLOCK]);
    put_sync_flush(&bw);

    if (bw.overflow) {
        // cannot happen: the size was worked out from the same symbols
        return put_stored(in, n, out);
    }
    return bw.pos;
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
