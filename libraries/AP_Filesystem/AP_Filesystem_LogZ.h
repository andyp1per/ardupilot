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
  files that each hold a gzip file (RFC 1952) of a log, for download over
  MAVFTP. Any gzip reader unpacks them.

    @LOGZ/<n>.gz         log number n (as in LOG_ENTRY) from its start; the
                         gzip header carries the name of the log file
    @LOGZ/<n>            the same
    @LOGZ/<n>.<offset>   the same log from the given byte offset, to resume;
                         no file name, as it unpacks to part of the log
    @LOGZ/version        "GZ1\n": says that this file system exists and that
                         its files are gzip (a reader cannot tell a missing
                         log from a firmware without @LOGZ otherwise); needs
                         no memory

  The stream is made while it is read, block by block (logz_codec.h); nothing
  is written to the SD card. Only one stream can be open at a time, only
  while disarmed, and only if LOG_ZFTP is 1. The memory it needs (about 82 KB
  in four pieces, the largest 33 KB) is allocated when the file is opened and
  freed when it is closed. MAVFTP closes it when the vehicle arms, when its
  reader has been silent for ten seconds and when any other client or session
  sends a request (GCS_FTP.cpp), so it never stands in the way of another
  MAVFTP user.

  Listing @LOGZ gives every log as <n>.gz, so that the file browser of a
  ground station can download it. A listing reads nothing but the log list
  and, for the sizes, a stat() per log. Neither the listing nor @LOGZ in the
  root directory is there while armed.

  stat() and the size in the reply to an open give the most the stream can
  be: the bytes of the log it covers, plus the gzip overhead should none of
  them compress. Its real length is only known once it has been made, and a
  reader reads until the end of file. The size must never be less than the
  stream: Mission Planner's MAVFTP client drops every packet beyond it.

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
    void *opendir(const char *pathname) override;
    struct dirent *readdir(void *dirp) override;
    int closedir(void *dirp) override;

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

    // a listing of @LOGZ
    struct DirReader;

    // parses "<n>", "<n>.gz" or "<n>.<offset>"
    static bool parse_name(const char *fname, uint16_t &list_entry, uint32_t &start_offset);

    // loads and encodes block number block; true on success
    bool load_block(uint32_t block);

    // closes the log file of a stream and frees its memory
    static void free_stream(Stream *s);
};

#endif  // AP_FILESYSTEM_LOGZ_ENABLED
