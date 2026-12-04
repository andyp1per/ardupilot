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
  Compressed log download: the logs on the SD card as read-only virtual
  files that hold a compressed stream of the log, for download over MAVFTP.

    @LOGZ/<n>            log number n (as in LOG_ENTRY) from its start
    @LOGZ/<n>.<offset>   the same log from the given byte offset, to resume
    @LOGZ/version        "ALZ1\n": says that this file system exists (a
                         reader cannot tell a missing log from a firmware
                         without @LOGZ otherwise); needs no memory

  The stream is made while it is read, block by block (logz_codec.h); nothing
  is written to the SD card. Only one stream can be open at a time, only
  while disarmed, and only if LOG_ZFTP is 1. The memory it needs (about 82 KB
  in four pieces, the largest 33 KB) is allocated when the file is opened and
  freed when it is closed. MAVFTP closes it when the vehicle arms, when its
  reader has been silent for ten seconds and when any other client or session
  sends a request (GCS_FTP.cpp), so it never stands in the way of another
  MAVFTP user.

  stat() and the size in the reply to an open give the number of bytes of the
  log that the stream covers, not the length of the stream: that is only
  known once it has been made. A reader reads until the end of file.

  Compiled only for boards whose hwdef sets AP_FILESYSTEM_LOGZ_ENABLED; they
  need to log to files on an SD card and have a file system to read from.
 */
#pragma once

#include "AP_Filesystem_backend.h"

#include "AP_Filesystem_config.h"
#include <AP_HAL/Semaphores.h>
#include <AP_Logger/AP_Logger_config.h>

#if AP_FILESYSTEM_LOGZ_ENABLED && !(AP_FILESYSTEM_FILE_READING_ENABLED && HAL_LOGGING_FILESYSTEM_ENABLED)
#error "AP_FILESYSTEM_LOGZ_ENABLED needs file reading and logging to files"
#endif

#define AP_FILESYSTEM_LOGZ_PREFIX "@LOGZ"

#if AP_FILESYSTEM_LOGZ_ENABLED

class AP_Filesystem_LogZ : public AP_Filesystem_Backend
{
public:
    // functions that closely match the equivalent posix calls
    int open(const char *fname, int flags, bool allow_absolute_paths = false) override;
    int close(int fd) override;
    int32_t read(int fd, void *buf, uint32_t count) override;
    int32_t lseek(int fd, int32_t offset, int whence) override;
    int stat(const char *pathname, struct stat *stbuf) override;

    // true when fd is the open stream of a log (not the version file)
    bool is_stream(int fd);

private:
    struct Stream;

    // file descriptors: the one stream, and the version file
    static const int STREAM_FD = 0;
    static const int VERSION_FD = 1;

    // the one stream that can be open, nullptr when none is
    Stream *stream;

    // the version file: open or not, and the read position
    bool version_open;
    uint8_t version_pos;

    // guards the stream and the version file: MAVFTP and a Lua script can
    // open, read and close them from different threads
    HAL_Semaphore sem;

    // parses "<n>" or "<n>.<offset>"
    static bool parse_name(const char *fname, uint16_t &list_entry, uint32_t &start_offset);

    // loads and encodes block number block; true on success
    bool load_block(uint32_t block);

    // closes the log file of a stream and frees its memory
    static void free_stream(Stream *s);
};

#endif  // AP_FILESYSTEM_LOGZ_ENABLED
