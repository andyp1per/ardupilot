# Aerora patch package ("the Belgian fixes")

Thomas Blommaert (Aerora) sent the patches below on 2 December 2026 for
review. We reviewed them on 3 December and test-applied them to this
branch on 4 December. The GPS rollover pair went onto beta on 4 December
as `1527f822e9` and `d1702ee6a4`, and @LOGZ as `78fe9f737a`.
On 4 December @LOGZ became gzip files (`1f132568f3`, `1047e27158`).
SHOW_LINK_LED is still to take.

State when written: `lightdynamix-4.6-beta` at `00a72f845b`, the same
commit as `lightdynamix-4.6-pos-tune`.

## Where the material is

The package is not in any git remote. On the WSL machine it is at
`/mnt/d/support/lightdynamix/FastLog/lightdynamix-fc-patches-2026-12-02`:

- `README.md`: Thomas's overview, with a table of the patches.
- `PATCHES-dossier.md`: the full dossier. Its sections P0-P13 and A1-A9
  carry the test evidence and Thomas's open points.
- `1-fleet/`, `2-aerora/`: the same commits as patch files.
- `lightdynamix-review.bundle`: the 14 commits as branch
  `lightdynamix-review`.

On another machine, copy the bundle across and fetch it:

    git fetch /path/to/lightdynamix-review.bundle \
        lightdynamix-review:refs/review/lightdynamix-review

The series sits on Skybrush `CMCopter-4.6` at `7d80353099`, from
2026-01-08. This branch is on a newer Skybrush. Of the 14 commits, 9 are
our own commits from `lightdynamix-4.6-tuning`, and beta already has them
under other hashes. `39c2cdc438` restores the Pixel board folder, which
beta already has. That leaves four commits to take.

## The four commits to take

| Commit | What | Onto beta (00a72f845b) |
|---|---|---|
| `918d75a134` | AP_GPS: GPS week rollover, upstream `4a2021134c` | clean |
| `6d019a41dc` | AP_GPS: guards for that rollover check | clean |
| `95d6f65221` | AP_Filesystem: compressed log download (`@LOGZ`) | clean |
| `eb30f596fc` | AC_DroneShowManager: link test lights (`SHOW_LINK_LED`) | conflicts in 3 files |

    git cherry-pick -x 918d75a134 6d019a41dc 95d6f65221
    git cherry-pick -x eb30f596fc    # resolve as described below

These results come from a scratch worktree, which has been removed.
Nothing has been built or flown.

### GPS week rollover (918d75a134 + 6d019a41dc)

Take both commits or neither, and never build the first without the
second. On its own, `918d75a134` can raise the GPS week when no rollover
happened. GPS time then runs a week ahead, Skybrush's clamp (`4d02be356f`,
already on beta) latches that value, and the show ends in mid-air.

The second commit adds three guards:

1. NAV-SOL sets the week and the time of week together when NAV-PVT is
   present. Upstream master still updates only the week here, so this
   guard is a candidate for an upstream PR.
2. Only a step of less than 2000 ms across the end of the week counts as
   a rollover.
3. A rollover also needs a fix, and a step that matches `AP_HAL::millis()`
   to within 150 ms.

When a guard refuses, the driver behaves as it did before the backport.
The guards have been tested in SITL only, never on a real rollover. One
case stays open on every build: no fix from just before the rollover until
the first week message after it.

On beta, SITL started 60 s before week 2448 logs the GPS week stepping
once, from 2447 to 2448 at time of week 0. With the backport alone
(`1527f822e9`) it logs 2449 for one 200 ms update first: SITL's receiver
sends NAV-SOL before NAV-PVT, the case guard 1 closes. Never flash a build
of `1527f822e9` on its own.

### Compressed log download, @LOGZ (95d6f65221)

The DEFLATE encoder was checked by hand against RFC 1951 and is correct.
The stream runs only while disarmed, yields to every other MAVFTP user,
and uses about 82 KB of heap while open. `LOG_ZFTP` takes LOG_ index 60;
beta's LOG_ table uses 0-12.

Taken onto beta as `78fe9f737a`, unchanged. It costs 4.0 KB of flash on
the pixelmb (29.5 KB left). In SITL, `@LOGZ/version` returned `ALZ1`, and
`@LOGZ/1`, read while that log was still being written, came as 321 KB
for a 2.24 MB log in 3.9 s. A decoder written from `logz_codec.h` alone
gave back the SD card file byte for byte, with all 69 block CRCs and the
stream CRC correct.

Changed on beta after the pick, for Thomas to know:

- It is off unless a board turns it on (`7428d126fa`, `76f24005bd`,
  `2f89151cb6`, `0ac4d221f9`). LOG_ZFTP and the MAVFTP handling compile
  out with it, and MAVFTP on other boards is the code it was before. The
  pixel and Pro hwdefs turn it on, the Pyro and pixelmb through the pixel
  (`1316946901`); other boards save about 4 KB of flash.
- The backend takes a semaphore at every entry point (`13c1a14c31`), so
  MAVFTP and a Lua `io.open("@LOGZ/1")` can no longer race. A Lua script
  that opens a stream and never closes it still holds the 82 KB and blocks
  MAVFTP from @LOGZ until it does.
- The log lookup holds `_log_send_sem`, the lock the LOG_REQUEST download
  holds around the same calls (`f9a609ae82`). `StopLogging` is still
  called from the FTP thread; it takes the file backend's write lock as
  it does for the LOG_REQUEST download.

SITL after these changes: `@LOGZ/1` decoded to the SD card file byte for
byte again.

The format changed on 4 December: every @LOGZ file is now a gzip file
(RFC 1952) that any gzip reader unpacks, so Mission Planner and pymavlink
need no reader of their own (`1f132568f3`, `1047e27158`):

- The columnar filter is gone, since a gzip reader cannot undo it. Each
  32 KB block is still encoded on its own, now as a non-final DEFLATE
  block with its own Huffman codes (or fixed, or stored, whichever is
  shortest), ended on a byte boundary by an empty stored block.
- On ten fleet logs this costs 12-35% more bytes than ALZ1: 0.40-0.58 of
  the log against 0.34-0.49. The bench log on the pixelmb went from 0.332
  to 0.333.
- `@LOGZ/version` reads `GZ1`, so a reader that checks for `ALZ1` falls
  back to the normal download. The gzip header names the log file
  (`00000017.BIN`) when the stream starts at the beginning of the log.
- The size in the reply to an open is now the most the stream can be
  (the log stored, plus the gzip framing). Mission Planner's MAVFTP
  client drops packets beyond the size it was given, so the size must
  not be smaller than the stream, which it could be for a log that does
  not compress.
- On the pixelmb, `@LOGZ/1` over USB was byte for byte what the codec
  makes on a PC, and Python's gzip, gzip, .NET Framework's GZipStream
  and 7-Zip unpack that. Over USB it took 3.9 s to the end of the stream
  against 3.3 s for ALZ1, the two LZ77 passes per block; over the 2 Mbaud
  WiFi link the line, not the CPU, sets the pace.
- Flash on the pixelmb, against a build with @LOGZ off: 5.4 KB for gzip
  with per-block codes (28.1 KB left), 4.2 KB for ALZ1 at `7f08ec9223`,
  3.5 KB for gzip with fixed codes only.

Points to raise with Thomas:

- The streams are now gzip: does Aerora's reader still need ALZ1? If so,
  it reads `GZ1` from `@LOGZ/version` and falls back; it could unpack the
  gzip instead. As a standard format, @LOGZ could now go upstream.
- Opening a stream reports more than the stream's length, so a generic
  MAVFTP client expects more bytes than come (pymavlink warns and
  finishes).
- `@LOGZ` is now listed (`2d1f9149a3`): every log as `<n>.gz`, so Mission
  Planner's MAVFTP browser can download it with a click, and 7-Zip unpacks
  it under its name on the card. `<n>` alone still opens it.

### Link test lights, SHOW_LINK_LED (eb30f596fc)

Beta's newer Skybrush adds read-only SHOW_ parameters and a pixel-grid
light source. Both conflict with this commit:

- `AC_DroneShowManager.h`: keep both sides. Skybrush's
  `vibration_warning_threshold`, `drone_index_in_show`, `show_id_hi/lo`
  and `config_hash_hi/lo` go first, then `link_led_mode`.
- `AC_DroneShowManager_Parameters.cpp`: keep both. See "Parameter
  indexes" below for where SHOW_LINK_LED goes.
- `AC_DroneShowManager_Lights.cpp`, top of the file: keep Skybrush's
  `LightInputSource` methods and Thomas's `LINK_TEST_*` defines.
- `AC_DroneShowManager_Lights.cpp`, light precedence (three hunks): this
  is a real merge. In the authorized-on-the-ground branch, Skybrush sets
  `idle` and lets a GCS pixel grid override the idle colours. Thomas sets
  `shows_replaceable_status` and `shows_light_program` at the same
  places. Keep all three flags. The merge also has to decide whether the
  link test or the pixel grid wins when both are on. Thomas's own rule is
  that GCS light signals are never replaced, so the pixel grid should
  win. After the merge, re-run his SITL light checks.

Open points:

- Once set, the link test stays on through a real show until reboot
  (dossier open point 14). A field sequence of power on, link test,
  authorize and fly has no reboot in it. Clear the mode at show
  authorization, or at least flag it in Skybrush Live's preflight checks.
- Modes 2 and 3 assume MAVLink channel 1 is WiFi and channel 2 is the
  433 MHz radio. That holds on the Pixel. Since `b14f6e2bd2` the Pro has
  the radio on SERIAL3 (channel 1) and WiFi on SERIAL4 (channel 2), so
  modes 2 and 3 show each other's link on a Pro. Skybrush's per-link RTCM
  counters in the status packet are swapped on the Pro in the same way.
- Modes 1 and 5 need AB_RSSI and AB_BSSID from the WiFi module
  (component 240). The Pixel Pro bench module sent neither, so on it those
  modes show only "no data".

## Thomas's notes on our own code, and their state on beta

- AFS (his P9): fixed on beta. The Pixel uses
  `AP_COPTER_ADVANCED_FAILSAFE_ENABLED 1` (`c102feb1e2`). Pixelmb and Pro
  carry no AFS (`951966582e`, `d09c3fc7c7`). Thomas asked whether AFS is
  meant to be on, and still needs an answer.
- `MatekH743-bdshot/defaults.parm` (his P5): still on beta. `b48675ab08`
  rewrites the file with one drone's tuning (188 lines added). A Pixel
  build reads only its own folder's defaults, so the rewrite does nothing
  useful. Drop that part of the commit.
- RTCM de-dup per link (his P3, `7d506f0292` on beta) changes which RTCM
  messages reach the GPS; it does not only add logging. Once one link owns
  a repeated message, the other link's copy is dropped, even when the
  owner's copy was lost. A suggested fix: count the same CRC as a
  duplicate only within about 0.5 s, on any link. Not done.
- Board ID: a Pixel built from beta reports 5280 (`AP_HW_Dynamix_PIXEL`),
  but the fleet's bootloaders are 1013 (MatekH743). The Pixel folder also
  has no `defaults.parm`. Fleet drones need a bootloader change first, and
  a fresh board gets stock defaults.

## Found during our review, still on beta

- NAV-STATUS switches on and off. `AP_GPS_UBLOX.cpp:556-562` asks for
  NAV-STATUS whenever `UBLOX_RXM_RTCM_LOGGING` is compiled in. The
  NAV-STATUS handler at `:1614-1618` sets its rate to 0 whenever NAV-PVT
  is present. With GPS_AUTO_CONFIG 1 the driver keeps switching it back.
  Pro log2 has only 52 UBX3 records in about 9 minutes. Fix: base both
  decisions on the LogRTCMData option bit.
- `lightdynamix-motherboard/defaults.parm:80-84` (Pyro) set
  GPS_GNSS_MODE, GPS_RATE_MS, GPS_RATE_MS2 and GPS_TYPE. 4.6 renamed these
  to GPS1_GNSS_MODE, GPS1_RATE_MS, GPS2_RATE_MS and GPS1_TYPE, and
  `convert_parameters` migrates only stored values, so the lines did
  nothing and GNSS_MODE 111 never applied. Fixed on beta in `ab4a25e64b`.
  Every other name in the Pyro, pixelmb and Pro defaults exists in 4.6
  (checked against a pixelmb board on 2026-12-04).

## Parameter indexes

Thomas put SHOW_LINK_LED at index 60 to stay clear of two other users of
the SHOW_ table:

- Skybrush's SHOW_IDX, ID_HI, ID_LO, CFG_HASH_HI and CFG_HASH_LO, at
  42-46 on beta.
- The SHOW_HOLD_* landing-hold parameters on `lightdynamix-4.6`, at 42-48.

Those two sets overlap. Since the landing hold moved onto beta, its
parameters sit in a LightDynamix table of their own at SHOW_ index 63,
as indexes 1-7 inside it, and Skybrush's 47 and 48 carry markers saying
`lightdynamix-4.6` builds used them (ARCH-22). SHOW_LINK_LED can go in that
table as index 8 instead of 60, unless Aerora's drones have stored values
at 60 worth keeping. Ask Skybrush to leave 63 free in their table.

## Next steps

1. Done: the rollover pair and @LOGZ are on beta and build for pixel,
   pixelmb, Pyro and Pro.
2. Cherry-pick SHOW_LINK_LED, resolve it as described above, and settle
   the pixel-grid precedence and clearing at authorization.
3. Fix NAV-STATUS and drop the MatekH743-bdshot defaults rewrite. The Pyro
   GPS defaults are fixed (`ab4a25e64b`).
4. Reply to Thomas with:
   - the AFS answer;
   - the @LOGZ points;
   - the SHOW_LINK_LED points;
   - the swapped channels on the Pro.
5. Consider an upstream PR for rollover guard 1.
6. Once done, delete the review ref:
   `git update-ref -d refs/review/lightdynamix-review`.
