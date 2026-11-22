/*
   Block codec of the compressed log download (@LOGZ, AP_Filesystem_LogZ).

   A block of a DataFlash log (at most LOGZ_BLOCK_SIZE bytes) is first
   regrouped ("columnar filter") and then compressed with LZ77 and the fixed
   Huffman codes of DEFLATE (RFC 1951), so the receiver can inflate it with
   any zlib. Every block stands on its own: no state is carried from one
   block to the next.

   Columnar filter. With a table of message lengths per message id (taken
   from the FMT messages at the start of the log, and sent to the receiver),
   walk the block: at p, if in[p] == 0xA3, in[p+1] == 0x95, the id in[p+2]
   has a known length and the whole message lies inside the block, it is a
   message, p += length; otherwise it is a loose byte, p += 1. The output has
   the same size as the input and consists of

     skeleton   in walk order: the three header bytes of every message and
                every loose byte
     sections   for every id present, in ascending id order: the bodies of
                its messages, each as the byte-wise difference (mod 256) to
                the previous message of that id in this block (the first one
                as it is), transposed: byte 0 of all its messages in order,
                then byte 1 of all, and so on

   The decisions of the walk depend only on bytes that the skeleton holds
   unchanged, so the receiver repeats them and inverts the filter exactly,
   whatever the table says. A wrong or incomplete table costs compression,
   never correctness.

   No allocation, no library calls except memset; all working memory is in
   logz_work_t (about 11 KB).
 */
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LOGZ_BLOCK_SIZE 32768u
#define LOGZ_HEAD1 0xA3
#define LOGZ_HEAD2 0x95
#define LOGZ_FMT_ID 0x80
#define LOGZ_FMT_LEN 89
#define LOGZ_HASH_BITS 12

typedef struct {
    // length of the whole message (header included) per message id, 0 = unknown
    uint8_t len[256];
    // number of messages per id in the block being filtered
    uint16_t count[256];
    uint16_t seen[256];
    uint16_t base[256];
    uint16_t last[256];
    // DEFLATE: bit-reversed fixed Huffman codes of the literals
    uint16_t literal_code[256];
    // DEFLATE: most recent position (plus one) per hash of three bytes
    uint16_t hash[1u << LOGZ_HASH_BITS];
} logz_work_t;

// Clears the length table (only FMT itself is known) and prepares the codes.
void logz_init(logz_work_t *w);

// Learns message lengths from the FMT messages in n bytes of a log. Can be
// called for several pieces; a piece may start in the middle of a message.
void logz_scan_formats(logz_work_t *w, const uint8_t *data, uint32_t n);

// Columnar filter of in[0..n) into out[0..n), n <= LOGZ_BLOCK_SIZE; in and
// out must not overlap. Afterwards w->count[id] != 0 for the ids used.
void logz_filter(logz_work_t *w, const uint8_t *in, uint32_t n, uint8_t *out);

// Compresses in[0..n) (n <= LOGZ_BLOCK_SIZE) as one final DEFLATE block with
// fixed Huffman codes into out[0..out_max). Returns the compressed length, or
// 0 when it does not fit in out_max bytes. in and out must not overlap.
uint32_t logz_deflate(logz_work_t *w, const uint8_t *in, uint32_t n, uint8_t *out, uint32_t out_max);

/*
   Stream framing (all integers little-endian). A stream is a header, the
   blocks of the log from the start offset to its end in order, and a trailer.

   Header, LOGZ_STREAM_HEADER_SIZE + 2 * types bytes:
      0  "ALZ1"
      4  u8   version (LOGZ_VERSION)
      5  u8   flags (0)
      6  u16  length of this header
      8  u32  size of the log
     12  u32  offset in the log of the first block
     16  u32  block size (raw bytes per block, the last one may be shorter)
     20  u16  log number as in LOG_ENTRY
     22  u16  number of the log file on the SD card
     24  u16  types: number of entries of the length table
     26  types x (u8 message id, u8 message length)

   Block, LOGZ_BLOCK_HEADER_SIZE + payload bytes:
      0  u8   LOGZ_BLOCK_MARKER
      1  u8   flags: LOGZ_FLAG_FILTERED, LOGZ_FLAG_DEFLATED
      2  u16  raw length - 1
      4  u16  payload length - 1
      6  u16  0
      8  u32  CRC-32 (as zlib) of the raw bytes of the block
     12  payload: the raw bytes, filtered if FILTERED, then deflated (raw
         DEFLATE stream, one final block) if DEFLATED

   Trailer, LOGZ_TRAILER_SIZE bytes:
      0  u8   LOGZ_TRAILER_MARKER
      1  u8   0
      2  u16  0
      4  u32  number of raw bytes in the blocks of this stream
      8  u32  CRC-32 (as zlib) of all those raw bytes
     12  u32  microseconds spent filtering and compressing
 */
#define LOGZ_VERSION 1
#define LOGZ_STREAM_HEADER_SIZE 26u
#define LOGZ_STREAM_HEADER_MAX (LOGZ_STREAM_HEADER_SIZE + 2u * 256u)
#define LOGZ_BLOCK_HEADER_SIZE 12u
#define LOGZ_TRAILER_SIZE 16u
#define LOGZ_BLOCK_MARKER 0xB1
#define LOGZ_TRAILER_MARKER 0xE0
#define LOGZ_FLAG_FILTERED 0x01
#define LOGZ_FLAG_DEFLATED 0x02
// Largest block on the wire: a block that does not shrink is sent filtered
#define LOGZ_BLOCK_WIRE_MAX (LOGZ_BLOCK_HEADER_SIZE + LOGZ_BLOCK_SIZE)

// Writes the stream header into out (LOGZ_STREAM_HEADER_MAX bytes) and
// returns its length.
uint32_t logz_put_stream_header(const logz_work_t *w, uint8_t *out, uint32_t log_size,
                                uint32_t start_offset, uint16_t list_entry, uint16_t file_number);

// Encodes one block. raw[0..n) holds the raw bytes on entry and the encoded
// block (header and payload) on return; it must have room for
// LOGZ_BLOCK_WIRE_MAX bytes. scratch must have room for n bytes. crc is the
// CRC-32 of the raw bytes. Returns the length of the encoded block.
uint32_t logz_encode_block(logz_work_t *w, uint8_t *raw, uint32_t n, uint8_t *scratch, uint32_t crc);

// Writes the trailer into out (LOGZ_TRAILER_SIZE bytes).
void logz_put_trailer(uint8_t *out, uint32_t raw_bytes, uint32_t crc, uint32_t compress_usec);

#ifdef __cplusplus
}
#endif
