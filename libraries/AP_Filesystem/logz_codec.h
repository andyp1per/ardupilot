/*
   Block codec of the compressed log download (@LOGZ, AP_Filesystem_LogZ).

   The download is a gzip file (RFC 1952) of the log, so any gzip reader
   unpacks it. Its DEFLATE stream (RFC 1951) holds one piece per block of
   the log (at most LOGZ_BLOCK_SIZE bytes), and every piece is encoded on
   its own. LZ77 runs over the block twice, with matches inside the block
   only: the first pass counts the symbols, from which the block gets its
   own Huffman codes, and the second writes them. When the fixed codes or a
   stored block come out shorter, the piece is sent that way instead. No
   piece is the final block, and each ends with an empty stored block so
   that it ends on a byte boundary (what zlib calls a sync flush). The gzip
   trailer starts with an empty final block. A piece therefore depends only
   on its block of the log, and the same block always gives the same bytes.

   No allocation, no library calls but memset, memcpy and strlen; all working
   memory is in logz_work_t (about 12 KB).
 */
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// raw bytes of the log per piece of the stream
#define LOGZ_BLOCK_SIZE 32768u
#define LOGZ_HASH_BITS 12

// Longest piece: a block that does not shrink is sent stored, after five
// bytes (block header padded to a byte, LEN and NLEN)
#define LOGZ_PIECE_MAX (LOGZ_BLOCK_SIZE + 5u)

// gzip header: ten bytes, then the file name and its terminating zero
#define LOGZ_GZIP_NAME_MAX 16u
#define LOGZ_GZIP_HEADER_MAX (10u + LOGZ_GZIP_NAME_MAX + 1u)
// gzip trailer: the empty final block (2 bytes), CRC-32 and length
#define LOGZ_GZIP_TRAILER_SIZE 10u

// sizes of the alphabets of DEFLATE: literals and lengths (286 and 287 are
// never used but have fixed codes), distances, code lengths
#define LOGZ_LITLEN_CODES 288u
#define LOGZ_DIST_CODES 30u
#define LOGZ_CODELEN_CODES 19u

typedef struct {
    // most recent position (plus one) per hash of three bytes
    uint16_t hash[1u << LOGZ_HASH_BITS];
    // how often each symbol occurs in the block, per alphabet
    uint16_t ll_freq[LOGZ_LITLEN_CODES];
    uint16_t d_freq[LOGZ_DIST_CODES];
    uint16_t cl_freq[LOGZ_CODELEN_CODES];
    // total of the extra bits after the length and distance codes
    uint32_t extra_bits;
    // code length and bit-reversed code of every symbol in the block
    uint8_t ll_len[LOGZ_LITLEN_CODES];
    uint8_t d_len[LOGZ_DIST_CODES];
    uint8_t cl_len[LOGZ_CODELEN_CODES];
    uint16_t ll_code[LOGZ_LITLEN_CODES];
    uint16_t d_code[LOGZ_DIST_CODES];
    uint16_t cl_code[LOGZ_CODELEN_CODES];
    // dynamic block header: numbers of codes sent per alphabet, and the
    // code lengths run-length coded (symbol of the code length alphabet and
    // the value of its extra bits)
    uint16_t hlit;
    uint16_t hdist;
    uint16_t hclen;
    uint16_t rle_count;
    uint8_t rle_sym[LOGZ_LITLEN_CODES + LOGZ_DIST_CODES];
    uint8_t rle_extra[LOGZ_LITLEN_CODES + LOGZ_DIST_CODES];
    // building a code: the symbols that occur by frequency, and their
    // weights, then code lengths
    uint16_t sort_sym[LOGZ_LITLEN_CODES];
    uint32_t sort_weight[LOGZ_LITLEN_CODES];
} logz_work_t;

// Nothing in logz_work_t is carried from one block to the next: it needs no
// setting up, and blocks can be encoded in any order.

// Encodes in[0..n), 0 < n <= LOGZ_BLOCK_SIZE, as one piece of the DEFLATE
// stream into out, which must have room for LOGZ_PIECE_MAX bytes and must
// not overlap in. Returns the length of the piece.
uint32_t logz_encode_block(logz_work_t *w, const uint8_t *in, uint32_t n, uint8_t *out);

// Writes the gzip header into out (LOGZ_GZIP_HEADER_MAX bytes) and returns
// its length. name is the original file name (at most LOGZ_GZIP_NAME_MAX
// characters, longer ones are left out), or NULL for none.
uint32_t logz_put_gzip_header(uint8_t *out, const char *name);

// Writes the gzip trailer into out (LOGZ_GZIP_TRAILER_SIZE bytes): crc is
// the CRC-32 (as zlib) of all the raw bytes and size their number.
void logz_put_gzip_trailer(uint8_t *out, uint32_t crc, uint32_t size);

#ifdef __cplusplus
}
#endif
