/*
   Block codec of the compressed log download (@LOGZ, AP_Filesystem_LogZ).

   The download is a gzip file (RFC 1952) of the log, so any gzip reader
   unpacks it. Its DEFLATE stream (RFC 1951) holds one piece per block of
   the log (at most LOGZ_BLOCK_SIZE bytes), and every piece is encoded on
   its own: LZ77 with matches inside the block only, then a block with the
   fixed Huffman codes, or a stored block when that is shorter. No piece is
   the final block, and each ends with an empty stored block so that it ends
   on a byte boundary (what zlib calls a sync flush). The gzip trailer
   starts with an empty final block. A piece therefore depends only on its
   block of the log, and the same block always gives the same bytes.

   No allocation, no library calls but memset, memcpy and strlen; all working
   memory is in logz_work_t (about 9 KB).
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

typedef struct {
    // bit-reversed fixed Huffman codes of the literals
    uint16_t literal_code[256];
    // most recent position (plus one) per hash of three bytes
    uint16_t hash[1u << LOGZ_HASH_BITS];
} logz_work_t;

// Prepares w; once, before the first block.
void logz_init(logz_work_t *w);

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
