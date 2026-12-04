/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/*
  Compressed log download; see AP_Filesystem_LogZ.h and logz_codec.h.

  The stream is a gzip header, one piece of DEFLATE stream per
  LOGZ_BLOCK_SIZE bytes of the log and the gzip trailer. The reader (MAVFTP)
  mostly reads it front to back, but it also seeks back to fetch packets that
  were lost on the way. Every piece is encoded on its own and the encoding is
  deterministic, so a piece that is asked for again is simply made again from
  the same bytes of the log; only the place of every piece in the stream is
  remembered (4 bytes per block).
 */

#include "AP_Filesystem_LogZ.h"

#if AP_FILESYSTEM_LOGZ_ENABLED

#include "AP_Filesystem.h"
#include "logz_codec.h"

#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Math/AP_Math.h>
#include <AP_Math/crc.h>

#include <errno.h>
#include <stdlib.h>

extern const AP_HAL::HAL& hal;

// The place of every block in the stream takes four bytes: logs of more
// blocks than this (256 MB) are not offered, the reader takes the normal
// log download for them
#define LOGZ_MAX_BLOCKS 8192U

// name and content of the file that says "this file system exists, and its
// streams are gzip files"
#define LOGZ_VERSION_NAME "version"
static const char logz_version_text[] = "GZ1\n";
#define LOGZ_VERSION_SIZE (sizeof(logz_version_text) - 1)

struct AP_Filesystem_LogZ::Stream {
    // the log file itself
    int fd;
    // size of the log when the stream was opened; later bytes are not sent
    uint32_t log_size;
    // offset in the log of the first block
    uint32_t start_offset;
    // read position in the stream
    uint32_t pos;

    // number of blocks of the stream
    uint32_t num_blocks;
    // number of blocks made at least once: place[0..generated] is valid
    uint32_t generated;
    // offset in the stream of every block, and of the trailer at [num_blocks]
    uint32_t *place;

    // the block whose piece is in piece[], num_blocks when none
    uint32_t current;
    uint32_t current_len;

    // number and CRC-32 of the raw bytes of the blocks made so far, for the
    // gzip trailer
    uint32_t raw_bytes;
    uint32_t crc;

    uint32_t header_len;
    uint8_t header[LOGZ_GZIP_HEADER_MAX];
    uint8_t trailer[LOGZ_GZIP_TRAILER_SIZE];
    // the block read from the card (LOGZ_BLOCK_SIZE bytes) and its piece
    // of the stream (LOGZ_PIECE_MAX bytes): separate allocations so no
    // single large piece of heap is needed
    uint8_t *raw;
    uint8_t *piece;
    logz_work_t work;
};

struct AP_Filesystem_LogZ::DirReader {
    // log number of the next entry
    uint32_t next_entry;
    // the entry readdir() returned last
    struct dirent de;
};

// the block buffer is read into from the SD card
#define LOGZ_RAW_MEM_TYPE AP_HAL::Util::MEM_DMA_SAFE

void AP_Filesystem_LogZ::free_stream(Stream *s)
{
    if (s == nullptr) {
        return;
    }
    if (s->fd != -1) {
        AP::FS().close(s->fd);
    }
    if (s->raw != nullptr) {
        hal.util->free_type(s->raw, LOGZ_BLOCK_SIZE, LOGZ_RAW_MEM_TYPE);
    }
    free(s->piece);
    free(s->place);
    free(s);
}

// CRC-32 as zlib computes it, on top of crc_crc32()
static uint32_t crc32_zlib(uint32_t crc, const uint8_t *buf, uint32_t size)
{
    return ~crc_crc32(~crc, buf, size);
}

// reads exactly count bytes at offset of the log file
static bool read_at(int fd, uint32_t offset, uint8_t *buf, uint32_t count)
{
    if (AP::FS().lseek(fd, offset, SEEK_SET) != (int32_t)offset) {
        return false;
    }
    while (count > 0) {
        const int32_t n = AP::FS().read(fd, buf, count);
        if (n <= 0) {
            return false;
        }
        buf += n;
        count -= n;
    }
    return true;
}

bool AP_Filesystem_LogZ::parse_name(const char *fname, uint16_t &list_entry, uint32_t &start_offset)
{
    char *end = nullptr;

    if (fname[0] < '0' || fname[0] > '9') {
        return false;
    }
    const unsigned long number = strtoul(fname, &end, 10);
    if (number < 1 || number > UINT16_MAX) {
        return false;
    }
    list_entry = number;
    start_offset = 0;
    if (strcmp(end, ".gz") == 0) {
        // the name a listing of @LOGZ gives
        return true;
    }
    if (*end == '.') {
        const char *offset = end + 1;
        if (offset[0] < '0' || offset[0] > '9') {
            return false;
        }
        const unsigned long value = strtoul(offset, &end, 10);
        if (value > INT32_MAX) {
            return false;
        }
        start_offset = value;
    }
    return *end == 0;
}

int AP_Filesystem_LogZ::stat(const char *name, struct stat *stbuf)
{
    WITH_SEMAPHORE(sem);

    char path[48];
    uint16_t list_entry, file_number;
    uint32_t start_offset;
    bool being_written;

    if (strcmp(name, LOGZ_VERSION_NAME) == 0 && AP::logger().compressed_download_enabled()) {
        memset(stbuf, 0, sizeof(*stbuf));
        stbuf->st_size = LOGZ_VERSION_SIZE;
        return 0;
    }
    if (!AP::logger().compressed_download_enabled() || !parse_name(name, list_entry, start_offset)) {
        errno = ENOENT;
        return -1;
    }
    if (hal.util->get_soft_armed()) {
        // nothing of the SD card is looked at while armed
        errno = EBUSY;
        return -1;
    }
    if (!AP::logger().compressed_download_file(list_entry, path, sizeof(path), file_number, being_written)) {
        errno = ENOENT;
        return -1;
    }
    if (AP::FS().stat(path, stbuf) != 0) {
        return -1;
    }
    // The length of the stream is only known once it has been made. Report
    // the most it can be: the rest of the log stored, with the gzip header
    // and trailer. The reader goes on until the end of file.
    const uint32_t rest = (uint32_t)stbuf->st_size > start_offset ? stbuf->st_size - start_offset : 0;
    const uint32_t blocks = (rest + LOGZ_BLOCK_SIZE - 1) / LOGZ_BLOCK_SIZE;
    stbuf->st_size = rest + blocks * (LOGZ_PIECE_MAX - LOGZ_BLOCK_SIZE) + LOGZ_GZIP_HEADER_MAX + LOGZ_GZIP_TRAILER_SIZE;
    return 0;
}

int AP_Filesystem_LogZ::open(const char *fname, int flags, bool allow_absolute_paths)
{
    WITH_SEMAPHORE(sem);

    char path[48];
    uint16_t list_entry, file_number;
    uint32_t start_offset;
    struct stat st;
    bool being_written;

    if ((flags & O_ACCMODE) != O_RDONLY) {
        errno = EROFS;
        return -1;
    }
    if (strcmp(fname, LOGZ_VERSION_NAME) == 0 && AP::logger().compressed_download_enabled()) {
        if (version_open) {
            errno = EBUSY;
            return -1;
        }
        version_open = true;
        version_pos = 0;
        return VERSION_FD;
    }
    if (!AP::logger().compressed_download_enabled() || !parse_name(fname, list_entry, start_offset)) {
        errno = ENOENT;
        return -1;
    }
    if (stream != nullptr || hal.util->get_soft_armed()) {
        // one stream at a time, and like any log download only when
        // disarmed: nothing of the SD card is looked at while armed
        errno = EBUSY;
        return -1;
    }
    if (!AP::logger().compressed_download_file(list_entry, path, sizeof(path), file_number, being_written)) {
        errno = ENOENT;
        return -1;
    }

    if (being_written) {
        // The log that is asked for is the one being written: close it, as
        // a log download with LOG_REQUEST_DATA does, so that the file is
        // complete on the card. Any other log is read without touching the
        // logger.
        AP::logger().StopLogging();
        if (hal.util->get_soft_armed()) {
            errno = EBUSY;
            return -1;
        }
    }

    if (AP::FS().stat(path, &st) != 0) {
        errno = ENOENT;
        return -1;
    }
    const uint32_t log_size = st.st_size;
    if (start_offset > log_size) {
        errno = EINVAL;
        return -1;
    }
    if ((log_size - start_offset + LOGZ_BLOCK_SIZE - 1) / LOGZ_BLOCK_SIZE > LOGZ_MAX_BLOCKS) {
        errno = EFBIG;
        return -1;
    }

    Stream *s = (Stream *)calloc(1, sizeof(Stream));
    if (s == nullptr) {
        errno = ENOMEM;
        return -1;
    }
    s->fd = -1;
    s->num_blocks = (log_size - start_offset + LOGZ_BLOCK_SIZE - 1) / LOGZ_BLOCK_SIZE;
    s->place = (uint32_t *)calloc(s->num_blocks + 1, sizeof(uint32_t));
    s->piece = (uint8_t *)malloc(LOGZ_PIECE_MAX);
    s->raw = (uint8_t *)hal.util->malloc_type(LOGZ_BLOCK_SIZE, LOGZ_RAW_MEM_TYPE);
    if (s->place == nullptr || s->piece == nullptr || s->raw == nullptr) {
        free_stream(s);
        errno = ENOMEM;
        return -1;
    }
    s->fd = AP::FS().open(path, O_RDONLY);
    if (s->fd == -1) {
        const int saved_errno = errno;
        free_stream(s);
        errno = saved_errno;
        return -1;
    }
    s->log_size = log_size;
    s->start_offset = start_offset;
    s->current = s->num_blocks;

    // The gzip header names the log file, so that gunzip -N or an archive
    // program unpacks it under the name it has on the card. A stream that
    // starts later in the log holds only part of that file: no name.
    char name[LOGZ_GZIP_NAME_MAX + 1];
    hal.util->snprintf(name, sizeof(name), "%08u.BIN", (unsigned)file_number);
    s->header_len = logz_put_gzip_header(s->header, start_offset == 0 ? name : nullptr);
    s->place[0] = s->header_len;
    if (s->num_blocks == 0) {
        logz_put_gzip_trailer(s->trailer, 0, 0);
    }

    stream = s;
    return STREAM_FD;
}

int AP_Filesystem_LogZ::close(int fd)
{
    WITH_SEMAPHORE(sem);

    if (fd == VERSION_FD && version_open) {
        version_open = false;
        return 0;
    }
    if (fd != STREAM_FD || stream == nullptr) {
        errno = EBADF;
        return -1;
    }
    Stream *s = stream;
    stream = nullptr;
    free_stream(s);
    return 0;
}

void *AP_Filesystem_LogZ::opendir(const char *pathname)
{
    if (strlen(pathname) > 0) {
        // no sub directories
        errno = ENOENT;
        return nullptr;
    }
    if (!AP::logger().compressed_download_enabled()) {
        errno = ENOENT;
        return nullptr;
    }
    if (hal.util->get_soft_armed()) {
        // nothing of the SD card is looked at while armed
        errno = EBUSY;
        return nullptr;
    }
    DirReader *d = NEW_NOTHROW DirReader;
    if (d == nullptr) {
        errno = ENOMEM;
        return nullptr;
    }
    d->next_entry = 1;
    return d;
}

struct dirent *AP_Filesystem_LogZ::readdir(void *dirp)
{
    DirReader *d = (DirReader *)dirp;
    char path[48];
    uint16_t file_number;
    bool being_written;

    // One entry per log as numbered in LOG_ENTRY; the lookup fails past the
    // last one. The listing stats every entry for its size and leaves out a
    // log whose file is missing.
    if (hal.util->get_soft_armed() || d->next_entry > UINT16_MAX ||
        !AP::logger().compressed_download_file(d->next_entry, path, sizeof(path), file_number, being_written)) {
        return nullptr;
    }
    hal.util->snprintf(d->de.d_name, sizeof(d->de.d_name), "%u.gz", (unsigned)d->next_entry);
#if AP_FILESYSTEM_HAVE_DIRENT_DTYPE
    d->de.d_type = DT_REG;
#endif
    d->next_entry++;
    return &d->de;
}

int AP_Filesystem_LogZ::closedir(void *dirp)
{
    if (dirp == nullptr) {
        errno = EINVAL;
        return -1;
    }
    delete (DirReader *)dirp;
    return 0;
}

bool AP_Filesystem_LogZ::is_stream(int fd)
{
    WITH_SEMAPHORE(sem);
    return fd == STREAM_FD && stream != nullptr;
}

// called with sem held
bool AP_Filesystem_LogZ::load_block(uint32_t block)
{
    Stream &s = *stream;
    const uint32_t offset = s.start_offset + block * LOGZ_BLOCK_SIZE;
    const uint32_t count = MIN(LOGZ_BLOCK_SIZE, s.log_size - offset);

    s.current = s.num_blocks;
    if (!read_at(s.fd, offset, s.raw, count)) {
        return false;
    }

    s.current_len = logz_encode_block(&s.work, s.raw, count, s.piece);
    s.current = block;

    if (block == s.generated) {
        s.crc = crc32_zlib(s.crc, s.raw, count);
        s.raw_bytes += count;
        s.place[block + 1] = s.place[block] + s.current_len;
        s.generated++;
        if (s.generated == s.num_blocks) {
            logz_put_gzip_trailer(s.trailer, s.crc, s.raw_bytes);
        }
    }
    return true;
}

int32_t AP_Filesystem_LogZ::read(int fd, void *buf, uint32_t count)
{
    WITH_SEMAPHORE(sem);

    if (fd == VERSION_FD && version_open) {
        const uint32_t n = MIN(count, LOGZ_VERSION_SIZE - version_pos);
        memcpy(buf, &logz_version_text[version_pos], n);
        version_pos += n;
        return n;
    }
    if (fd != STREAM_FD || stream == nullptr) {
        errno = EBADF;
        return -1;
    }
    if (hal.util->get_soft_armed()) {
        errno = EBUSY;
        return -1;
    }

    Stream &s = *stream;
    uint8_t *out = (uint8_t *)buf;
    uint32_t done = 0;

    while (done < count) {
        const uint8_t *src;
        uint32_t available;

        if (s.pos < s.header_len) {
            src = &s.header[s.pos];
            available = s.header_len - s.pos;
        } else if (s.generated == s.num_blocks && s.pos >= s.place[s.num_blocks]) {
            const uint32_t ofs = s.pos - s.place[s.num_blocks];
            if (ofs >= LOGZ_GZIP_TRAILER_SIZE) {
                // end of the stream
                break;
            }
            src = &s.trailer[ofs];
            available = LOGZ_GZIP_TRAILER_SIZE - ofs;
        } else {
            if (s.current >= s.num_blocks ||
                s.pos < s.place[s.current] ||
                s.pos >= s.place[s.current] + s.current_len) {
                // The block of this position: the next new one, or one made
                // before (binary search in the places)
                uint32_t block = s.generated;
                if (s.pos < s.place[s.generated]) {
                    uint32_t low = 0, high = s.generated;
                    while (high - low > 1) {
                        const uint32_t mid = (low + high) / 2;
                        if (s.place[mid] <= s.pos) {
                            low = mid;
                        } else {
                            high = mid;
                        }
                    }
                    block = low;
                }
                if (!load_block(block)) {
                    errno = EIO;
                    return -1;
                }
            }
            const uint32_t ofs = s.pos - s.place[s.current];
            src = &s.piece[ofs];
            available = s.current_len - ofs;
        }

        const uint32_t n = MIN(available, count - done);
        memcpy(&out[done], src, n);
        done += n;
        s.pos += n;
    }

    return done;
}

int32_t AP_Filesystem_LogZ::lseek(int fd, int32_t offset, int whence)
{
    WITH_SEMAPHORE(sem);

    if (fd == VERSION_FD && version_open) {
        if (whence == SEEK_CUR) {
            offset += version_pos;
        } else if (whence != SEEK_SET) {
            errno = EINVAL;
            return -1;
        }
        if (offset < 0 || (uint32_t)offset > LOGZ_VERSION_SIZE) {
            errno = EINVAL;
            return -1;
        }
        version_pos = offset;
        return offset;
    }
    if (fd != STREAM_FD || stream == nullptr) {
        errno = EBADF;
        return -1;
    }
    Stream &s = *stream;

    if (whence == SEEK_CUR) {
        offset += s.pos;
    } else if (whence != SEEK_SET) {
        errno = EINVAL;
        return -1;
    }

    // Any place in the part of the stream that was made before, and the end
    // of that part (the place of the next new block)
    uint32_t end = s.place[s.generated];
    if (s.generated == s.num_blocks) {
        end += LOGZ_GZIP_TRAILER_SIZE;
    }
    if (offset < 0 || (uint32_t)offset > end) {
        errno = EINVAL;
        return -1;
    }
    s.pos = offset;
    return offset;
}

#endif  // AP_FILESYSTEM_LOGZ_ENABLED
