# Light Dynamix Pixel (pixelmb): hardware notes

Board target `lightdynamix-pixelmb`, APJ board ID 5282
(`AP_HW_Dynamix_PIXELMB`): the "New Pixel" built on the Light Dynamix
motherboard. These notes record what was measured in flight in December
2026, mostly on drone 187. The log names refer to the Light Dynamix
support archive (`PixelFastPosition/`). The fleet's tray-landing work is
in `../lightdynamix-motherboard/TrayLanding.md`.

## Hardware and board targets

- The include chain is pixelmb -> `lightdynamix-motherboard` (the Pyro
  target) -> `lightdynamix-pixel` -> `MatekH743-bdshot`. The flight
  controller hardware is the same as the Pyro's. pixelmb removes the
  Pyro's pyro trigger outputs on PA2/PA3/PD12/PD13 and keeps everything
  else, including the Pyro's IMU probe list (ICM42688, ICM42605, ICM20602,
  MPU6000, all `ROTATION_PITCH_180_YAW_270`) and OSD off.
- The boards fit one IMU, the ICM42688 on SPI1. The second IMU position
  on SPI4 is empty, so the other probes find nothing and `INS_ACC2_ID`
  stays 0. That is not a fault.
- Builds from `d68b4de574` on report the board as "Pixel" at boot and in
  logs. Earlier pixelmb builds reported "Pyro", the name of the target
  they include; board ID 5282 tells them apart from a real Pyro build.
- `define ADVANCED_FAILSAFE 1` in `hwdef.dat` has no effect on 4.6. The
  advanced failsafe is compiled in through `lightdynamix-pixel`'s
  `AP_COPTER_ADVANCED_FAILSAFE_ENABLED 1`.
- 2S battery, 5000 mAh, using the MatekH743 voltage and current sensing
  (`BATT_VOLT_MULT` 11, `BATT_AMP_PERVLT` 40).
- DShot600, 12-pole motors. NeoPixel on PWM13 (PA8, TIM1_CH1), hence
  `SHOW_LED0_CHAN` 13.
- External compass (`COMPASS_EXTERNAL` 1, `COMPASS_ORIENT` 18).

## Serial ports

MatekH743 order:

| SERIALn | UART | Use | MAVLink channel |
|---|---|---|---|
| 0 | USB | MAVLink2 | 0 |
| 1 | UART7 | WiFi, MAVLink2 921600 | 1 |
| 2 | USART1 | 433 MHz radio, MAVLink2 57600, `SERIAL2_OPTIONS` 1024 (no forwarding) | 2 |
| 3 | USART2 | GPS 230400 | |
| 4 | USART3 | GPS2 230400 (configured) | |
| 6 | UART4 | RC input (ELRS, 420000) | |
| 8 | OTG2 | MAVLink2 | |

Channel 1 is WiFi and channel 2 the radio, as Skybrush's status packet
assumes. The Pro has them the other way round.

## WiFi link and log download speed

The WiFi module is an ESP32-C6 running DroneBridge for ESP32, "1.0.0
DroneShow Edition (BETA)", on SERIAL1 (UART7). Its settings as found on
2026-12-04:

- MAVLink mode (`proto` 4), no RTS/CTS (`gpio_rts`/`gpio_cts` 0), 576-byte
  UDP packets or 50 ms (`trans_pack_size`, `serial_timeout`).
- It listens for UDP on 14745 and sends to every client that has sent it a
  packet; Mission Planner shows up as 192.168.2.2:14550.
- In access point mode it is at 192.168.2.1, with a web page and a JSON API
  there (`/api/settings`, `/api/system/stats`; a POST of the settings
  restarts the module). `read_bytes` in the stats counts the bytes it has
  read from the UART.
- In client mode it retries the configured access point every 2.4 s. After
  30 minutes of failures (`show_ap_fail_to` 1800000) it brought up its own
  network, named after its hostname (Astro1_191), not `ssid_ap`.

`BRD_SER1_RTSCTS` 2 (auto) settles to no flow control with this module
(`FlowCtrl=0` in `@SYS/uarts.txt`). Without flow control the conventional
log download (LOG_REQUEST_DATA) sends one LOG_DATA per call of the logger's
send loop; with flow control it sends 10, and over USB 250.

Measured on 2026-12-04 on a bench pixelmb (`bf0a109d`) with a 3.67 MB log
written disarmed, the PC 1 m from the module:

| Link | Log data | Notes |
|---|---|---|
| USB | 798 KB/s | whole log in 4.6 s, nothing lost |
| WiFi, 921600 | 68 KB/s | the UART limit: the FC sent 80 KB/s and the ESP read all of it; nothing lost |
| WiFi, 2 Mbaud | 122 KB/s | Mission Planner 118 KB/s; the FC sent 144 KB/s, its own limit at one LOG_DATA per call |

- At 921600 a LOG_DATA carries 90 bytes of log in about 104 on the wire,
  so about 79 KB/s of log data is the most the link can carry.
- At 2 Mbaud the ESP read 0.6% fewer bytes than the FC sent: its UART
  overflows now and then under a sustained full-rate stream. 1.3% of the
  LOG_DATA were lost, in runs of 3-50 packets, and have to be asked for
  again. Telemetry without a download lost nothing in 20 s, and the FC saw
  no receive errors on SERIAL1.
- The FC's `SERIAL1_BAUD` and DroneBridge's `baud` must match; a mismatch
  leaves the WiFi link dead. `defaults.parm` sets 921600, so going to
  2 Mbaud has to change the firmware default and every module together.
- With RTS/CTS wired between the ESP and UART7 (PE9 RTS, PE10 CTS) the FC
  would send 10 LOG_DATA per call and could run 3-4 Mbaud without loss;
  `SERIALn_BAUD` takes any rate above 2000 as given. Whether the
  motherboard routes RTS/CTS to the WiFi connector is still to be checked.
- The compressed download (@LOGZ) sends a gzip file of the log over MAVFTP:
  0.33 of the bench log, 0.40-0.58 of fleet flight logs. It is not held to
  one packet per call, so it runs at the rate of the link. Without any
  ground station change: `python -m pymavlink.mavftp --device COM35 get
  @LOGZ/1.gz`, or download `@LOGZ/1.gz` in a MAVFTP file browser, then
  unpack it with 7-Zip or gunzip.

## Moving a Pixel from the Pyro target

Drone 187 ran a Pyro build (APJ 5281) with the Pixel tune loaded as
parameters until 2026-12-03. On that target, every parameter the drone
has not stored falls back to the Pyro's defaults (hover 0.20 and the
Pyro rate tune), and pixelmb defaults never reach it. The hardware is the
same, so the move is:

1. Flash the pixelmb `.apj` with the board ID check overridden
   (`uploader.py --force`).
2. Confirm APJ 5282 in the boot banner or VER.
3. Send `MAV_CMD_FLASH_BOOTLOADER` to install
   `Tools/bootloaders/lightdynamix-pixelmb_bl.bin`.

Stored parameters carry over. Values that came from the old target's
defaults change: after 187's move, `SYSID_MYGCS` went from 254 to 255 and
`EK3_DRAG_MCOEF` from 0.18 to 0. With 255, the advanced failsafe and the
GCS failsafe ignore Skybrush's heartbeat, which comes from system 254.
Set it back on the drone. Check every Pixel's APJ; any on 5281 is in the
same state.

## Attitude, filter and motor tune

The fleet's tune, as in `defaults.parm`:

| | Roll | Pitch | Yaw |
|---|---|---|---|
| `ATC_RAT_*_P` / `I` | 0.134 / 0.134 | 0.186 / 0.186 | 0.51 / 0.051 |
| `ATC_RAT_*_D` | 0.0031 | 0.0041 | 0.0375 |
| `ATC_RAT_*_FLTD` / `FLTT` | 60 / 45.5 | 60 / 45.5 | 60 / 45.5 (`FLTE` 3.5) |
| `ATC_ANG_*_P` | 15 | 15 | 10 |
| `ATC_ACCEL_*_MAX` | 500000 | 500000 | 100000 |

- `ATC_INPUT_TC` 0.10. It shapes the position controller's thrust-vector
  input too, not only pilot input. At 0.15 the measured attitude lag was
  0.14 s, and at 0.10 it is 0.08-0.12 s (`TrayLanding.md` section 5).
- Drone 196 carries an older rate tune than the rest of the fleet
  (`TrayLanding.md`), so check what is loaded on each airframe.
- `INS_GYRO_FILTER` 100 Hz, `INS_ACCEL_FILTER` 20 Hz.
- Harmonic notch from ESC RPM (`INS_HNTCH_MODE` 3): reference 50 Hz,
  bandwidth 12.5 Hz, harmonics 1-3 (`HMNCS` 7), options 22 (one notch per
  motor, updated at loop rate, triple notch).
- A second, fixed notch at 100 Hz, bandwidth 35 Hz (`INS_HNTC2`).
- The 84 Hz `FILT1` notch (Q 2, 20 dB) is applied to the PID error
  (`ATC_RAT_RLL/PIT_NEF` 1). The Pro moved its equivalent to the rate
  target because its harmonic notch already covered that line. Why the
  Pixel keeps it is not recorded on this branch.
- `SERVO_BLH_POLES` 12, `MOT_THST_EXPO` 0.62, `MOT_SPIN_MIN` 0.09,
  `MOT_SPIN_ARM` 0.08, `MOT_BAT_VOLT_MAX/MIN` 8.4/5.8 for 2S.

## Position and vertical tune

- Hover throttle 0.41-0.45 on 2S, a heavy airframe for its thrust.
- `PSC_ACCZ_P/I` 0.4/0.8, `PSC_JERK_Z` 20, `WPNAV_ACCEL_Z` 400,
  `WPNAV_SPEED_UP/DN` 400, `LAND_SPEED` 30, `LAND_ALT_LOW` 100
  (`4ea2f2e9dd`; drone 187 has 300 stored).
- `PSC_POSXY_P` 2, `PSC_VELXY_P/I/D` 4/3/0.5, from the tray-landing gain
  sweep (`TrayLanding.md` section 5).
- `PSC_ACCZ_FF` 0.46 = `MOT_THST_HOVER` x 1000/981. Without it the Z accel
  loop runs on P alone with a loop gain of 0.86 and delivers less than half
  of the commanded acceleration (log19). With it, 70-83% below 20 deg of
  tilt (log20). Update it if the hover throttle changes.
- `PSC_VELXY_FF` 0.28. Drag measured 0.28-0.32 1/s from lean angle against
  acceleration, linear up to 15 m/s with no v^2 term (log19, log20). The
  velocity integrator no longer carries drag.
- `PSC_VELXY_I` 3.
- `EK3_DRAG_MCOEF` 0.18 with `BCOEF_X/Y` 0 is the fleet fit (96 flights,
  six drones, in `TrayLanding.md`). Drone 187 measures 0.25-0.35 by the
  same body-frame method (log19/20/22), and a September 2026 drift test on
  drones 180/187 gave 0.30, so 187 carries more drag than the fleet. With
  GPS this only affects the EKF wind estimate and dead reckoning.
- `ANGLE_MAX` 4500, `WPNAV_ACCEL` 1000, `PSC_JERK_XY` 60.
- Show landings hold at 25 cm until the horizontal error settles
  (`SHOW_HOLD_ALT` 0.25, `ERR` 0.03, `TMIN`/`TMAX` 2/7, `AERR` 0.08,
  `TOUT` 10; `TrayLanding.md` section 7). It was flown in the September
  2026 tray sweeps only; the fleet does not fly it yet.

## Position control limits

The show shaper's effective jerk is the smaller of `PSC_JERK_XY` and
`0.5 * sqrt(WPNAV_ACCEL * ATC_ACCEL_MAX * g)`. With
`ATC_ACCEL_R/P_MAX` 500000 that is `0.5 * sqrt(10 * 855.8)` = 46 m/s^3
at accel 10, so `PSC_JERK_XY` 60 gives 46. Without acceleration
feed-forward from the show, the shaped target trails the trajectory by
about `2 * (accel / jerk)^2`. That is 0.093 s^2 per m/s/s of trajectory
acceleration, and the same amount appears as overshoot when the
trajectory decelerates.

Same smooth test show in each run:

| Settings | Overshoot at stop: gentle / 7.5 m/s / 10 m/s |
|---|---|
| 60 deg, accel 20, jerk 40 (log20) | 0.5-0.7 / 1.9 / 3.1 m |
| 45 deg, accel 10, jerk 60 (log22) | 0.11-0.16 / 0.53 / 0.89 m |

- Thrust limits the Pixel. The position controller caps lean at
  `acos(throttle / 0.8)`, about 55 deg at hover throttle 0.45.
- In hard moves the motors reach 1950 PWM from 20-30 deg of tilt.
- Above 40 deg the Z loop has no authority left: about 0% of the commanded
  acceleration is delivered (log20).
- Height error at 30-50 deg of tilt was 10-14 cm rms at 45 deg (log22),
  against 20-33 cm with `ANGLE_MAX` 60 (log20).
- Linear transitions (log21) overshoot each stop by about 0.11 x speed^2:
  1.0, 2.4, 4.0 and 12 m at 3, 5, 6.6 and 10 m/s, settling in 1.2-4.8 s.
- Flown against the Pro on the same show, aligned on the show clock
  (log22 against ProFastPosition log5), the two drones differ by
  0.10-0.14 m on moves up to 4.5 m/s, 0.22 m at 7.5 m/s and 0.38 m at
  10 m/s.

## Show design limits

- Use smooth transitions.
- Keep trajectory acceleration to about 5 m/s/s and speed to about
  10 m/s. `WPNAV_SPEED` does not cap show speed: in show mode the shaper
  limits only its correction, and drones reached 16-19 m/s on a 14.9 m/s
  move.
- Start and end moves on a curve. Straight 0.2 s segments at move starts
  make the drone lean in two steps when the shaper is stiff (log19).
- Show takeoff calls `set_land_complete(false)`, so the Z integrator
  starts at `-MOT_THST_HOVER` and the takeoff climb lags about 30 cm.
