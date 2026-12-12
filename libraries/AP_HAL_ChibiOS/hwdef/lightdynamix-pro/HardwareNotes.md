# Light Dynamix Pixel Pro: hardware notes

Board target `lightdynamix-pro`, APJ board ID 5283 (`AP_HW_Dynamix_PRO`).
The flight controller is the Light Dynamix "Pixel Pro FC V2", a
standalone H743 design rather than a MatekH743 derivative. It flies on
the Pyro airframe with a 4S pack (`72b4ed015f`). These notes
record what was measured on the bench and in flight in December 2026.
The log names refer to the Light Dynamix support archive (`PixelPro/`,
`ProFastPosition/`).

## Hardware

- STM32H743, 2 MB flash, 24 MHz active oscillator on PH0 (HSE bypass).
- Two ICM-42688-P IMUs on SPI1 and SPI4, `ROTATION_PITCH_180`, fast and
  high-resolution sampling.
- DPS368 barometer on internal I2C1, driven by the DPS310 driver at 0x76.
- No compass on the board. The drones carry an external compass on the
  I2C2 compass connector (`COMPASS_EXTERNAL` 1, `COMPASS_ORIENT` 37).
- Logs go to the microSD card (SDMMC1). The W25Q128 SPI flash is fitted
  but unused, and its chip select is held high.
- Motors: four DShot600 outputs (PWM1-4 on TIM2/TIM1, bidirectional),
  12-pole motors (`SERVO_BLH_POLES` 12).
- NeoPixel outputs PWM5 and PWM6 on TIM3. The schematic labels PB0/PB1 as
  TIM1, which is wrong. Jumpers JP3/JP4 default to PWM6 driving both
  trigger-board LED outputs, hence `SHOW_LED0_CHAN` 6.
- Eight pyro trigger outputs, `Pyro_Trig_Sig1-8` on the schematic, on GPIO
  64, 62, 63 and 65-69 (PD10, PA8, PD7, PC13, PC4, PC5, PE12, PE15), each
  with a 47k pull-down. `DEFAULTGPIO OUTPUT LOW PULLDOWN`, in the bootloader
  too, holds unused pins low. See "Pyro" below for the channel order and the
  trigger boards' control lines (GPIO 70-73).
- RGB status LED, active high (GPIO 90-92).
- 4S battery. Voltage divider 200k/22k (`BATT_VOLT_MULT` 10.09). Current
  from an INA139 with a 0.5 mOhm shunt (`BATT_AMP_PERVLT` 37.3).

## Serial ports

`SERIAL_ORDER OTG1 EMPTY USART2 USART3 UART4 EMPTY USART6 UART7 UART8 OTG2`
(natural order since `b14f6e2bd2`, 2026-12-02):

| SERIALn | UART | Connector | Use | MAVLink channel |
|---|---|---|---|---|
| 0 | USB | | MAVLink2 | 0 |
| 2 | USART2 | XIAO ESP32-C6 footprint (not fitted, has RTS/CTS) | none | |
| 3 | USART3 | HM-TRP 433 MHz radio / Telemetry connector | MAVLink2 57600, `SERIAL3_OPTIONS` 1024 (no forwarding) | 1 |
| 4 | UART4 | WiFi connector | MAVLink2 921600 | 2 |
| 6 | USART6 | Spare UART 2 connector | RC input (ELRS) | |
| 7 | UART7 | onboard ZED-F9P | GPS 230400 | |
| 8 | UART8 | Spare UART 3 connector | none | |

- MAVLink channels are numbered in SERIALn order, so on the Pro channel 1
  is the radio and channel 2 is WiFi. On the Pixel it is the other way
  round. Skybrush's status packet reports RTCM counts for channels 1 and 2
  as TELEM1/TELEM2, so the two links appear swapped between the Pro and
  the Pixel. The comment above `SERIAL_ORDER` in `hwdef.dat` still
  describes the old, Pixel-matching order.
- The WiFi connector (J29/J30 mezzanine, J31 20-pin socket) carries UART4
  TX/RX only. There is no RTS/CTS, so flow control is impossible on that
  port and the MAVLink parameter download runs at 5 parameters per call.
  The connector also carries 5V, 3V3, battery voltage/current, WIFI_CTRL
  (to the PIC power controller, not the H743) and IO0-IO4 (not wired to
  the H743).
- The WiFi module is a transparent UART-to-UDP bridge with no MAVLink
  identity of its own. On the bench it sent nothing as component 240, so
  anything that expects RSSI/BSSID values from the module gets no data on
  the Pro. Its UDP ports cannot be read through the flight controller.

## Pyro

- Two trigger boards take four channels each: board 1 (J26/J27) gets
  `Pyro_Trig_Sig1-4`, board 2 (J24/J25) `Sig5-8`. On the drones, Skybrush
  channels 1-4 are board 2's Sig5-8 and channels 5-8 are board 1's Sig4-1,
  so `defaults.parm` sets `RELAY1-8_PIN` to 66, 67, 68, 69, 65, 63, 62, 64.
  The hwdef labels follow the FC schematic, where Relay n is Sig n.
- Both boards also take Parallel Load (PB2, `LS_RD1`), Clock Pulse (PA3,
  `LS_RD2`) and `Latch_reset` (PC3). Board 1 returns Data Serial1 (PC2,
  `LS_RD3`), and the boards' shift registers chain through SER-CHAIN. The FC
  has no pull resistors on these lines, so the trigger boards set their idle
  level. They have to stay inputs: up to 0590cdc63a PB2, PA3 and PC3 were
  driven low and no channel fired (LightDynamix, 11 Dec 2026). Which of the
  three blocks firing needs the trigger board schematic to tell;
  `Latch_reset` is the likely one. The hwdef lists them as inputs because
  `DEFAULTGPIO` would otherwise drive them low.
- `SHOW_PYRO_TYPE` 5 (relays) and `SHOW_PYRO_MINALT` 2 are the vendor's
  values.
- Drones need the board 5283 bootloader. The NxtPX4v2 bootloader some came
  with drives PC13 high at power-up, and PC13 is `Pyro_Trig_Sig4`
  (Skybrush channel 5).

## Bootloader

- Bootloads over USB and the WiFi UART (UART4), and flashes
  `ardupilot.abin` from the microSD card.
- The `.abin` holds the application only. To update the bootloader, run
  firmware whose ROMFS carries the new one and send
  `MAV_CMD_FLASH_BOOTLOADER` (param5 290876).
- `hwdef-bl.dat` lists `PC6/PC7 USART6 ... OUTPUT HIGH` so that an ELRS
  receiver boots correctly. Because those lines carry a peripheral label,
  the generator keeps them as USART6 alternate function with pull-ups
  rather than driven-high outputs (checked in the generated `hwdef.h`).
  Pulled up still meets "high or floating".

## Compass interference

- The compass field drops about 12.6 mGauss per amp of battery current
  (correlation -0.86): about 250 mGauss at climb current, half of what it
  reads at low current. No motor compensation is configured
  (`COMPASS_MOTCT` 0).
- Every show takeoff logs "ground mag anomaly, yaw re-aligned" followed by
  "in-flight yaw alignment complete", both during the high-current climb.
  On PixelPro log3 the heading was 24 deg off at the first move,
  measured against the GPS/IMU yaw estimator (XKY0). It was 5 deg off after
  8 s and 1 deg after 50 s. The first accelerations cross-coupled and
  produced a 22 cm position error.
- Fix: move the compass or reroute the power leads, then measure with
  compassmot and set `COMPASS_MOTCT`.

## Attitude, filter and motor tune

The tune started as the Pyro's (`72b4ed015f`) and was then replaced by an
AutoTune on the Pro (`b0b0b6003a`). The rate gains were flown without
ballast in log 61: damping 0.42-0.58 and 6-7% overshoot on 200-260 dps
roll and pitch demands.

| | Roll | Pitch | Yaw |
|---|---|---|---|
| `ATC_RAT_*_P` / `I` | 0.155 / 0.155 | 0.189 / 0.189 | 0.77 / 0.077 |
| `ATC_RAT_*_D` | 0.0042 | 0.0045 | 0.026 |
| `ATC_RAT_*_FLTD` / `FLTT` | 60 / 45.5 | 60 / 45.5 | 30 / 30 (`FLTE` 1.25) |
| `ATC_ANG_*_P` | 15 | 15 | 10 |
| `ATC_ACCEL_*_MAX` | 300000 | 300000 | 100000 |

- Angle P and the acceleration limits are rounded down from AutoTune's
  values (angle P 22-24 and 12, acceleration limits 329000-336000) to
  leave margin (`ddc2ca30a2`). `ATC_INPUT_TC` is 0.10.
- `INS_GYRO_FILTER` 120 Hz, `INS_ACCEL_FILTER` 20 Hz.
- Harmonic notch from ESC RPM (`INS_HNTCH_MODE` 3): reference 50 Hz,
  bandwidth 12.5 Hz, harmonics 1-4 (`HMNCS` 15), options 22 (one notch per
  motor, updated at loop rate, triple notch). The second harmonic notch
  is off.
- `SERVO_BLH_POLES` 12. The Pyro tune had 14, which would put the notch
  about 14% low; the gyro's motor lines sit at whole multiples of the RPM
  reported with 12 (`eff4089572`).
- The 84 Hz `FILT1` notch is applied to the rate target only
  (`ATC_RAT_RLL/PIT_NTF` 1, `NEF` 0). On the PID error it cost 5 deg of
  phase at 19 Hz in the roll and pitch loops, and the harmonic notch
  already covers that motor line (`cc848cd9ac`).
- `MOT_THST_EXPO` 0.62, `MOT_SPIN_MIN` 0.08, `MOT_SPIN_ARM` 0.07.
  `MOT_BAT_VOLT_MAX/MIN` 16.8/11.6: the 2S values pinned voltage
  compensation off on a 4S pack, so loop gain drifted as the pack drained
  (`e6453c8f8b`). Arming and battery failsafe thresholds are the Pixel's
  2S values doubled (`bbaea284e2`, `8354805e4f`).

## Position and vertical tune

- Hover throttle 0.18 on 4S, so there is a lot of thrust margin.
- Vertical gains, waypoint limits and current limit are the Pixel's
  position tune, as flown on this airframe in log 61 (`ecf90f941e`):
  `PSC_ACCZ_P/I` 0.4/0.8, `PSC_JERK_Z` 20, `WPNAV_ACCEL_Z` 400,
  `WPNAV_SPEED_UP/DN` 400. Horizontal gains are the fleet's from the
  tray-landing work: `PSC_POSXY_P` 2, `PSC_VELXY_P/I/D` 4/3/0.5.
- `PSC_ACCZ_FF` 0.19 = `MOT_THST_HOVER` x 1000/981. Without it the Z accel
  loop delivered 70-75% of the commanded acceleration with 90-105 ms lag
  (PixelPro log7/log8). With it, 94-98% and 50-65 ms (log2/log3). Update
  it if the hover throttle changes.
- `PSC_VELXY_FF` 0.25. Measured drag is 0.22-0.35 1/s from lean angle
  against acceleration (ProFastPosition log4). A body-frame fit gives
  0.27-0.28 1/s (log5). Drag fusion in the EKF is off on the Pro
  (`EK3_DRAG_*` 0).
- `ANGLE_MAX` 4500, `WPNAV_ACCEL` 1000, `PSC_JERK_XY` 40.

## Position control limits

The show shaper's effective jerk is the smaller of `PSC_JERK_XY` and
`0.5 * sqrt(WPNAV_ACCEL * ATC_ACCEL_MAX * g)`. On the Pro that is
`0.5 * sqrt(10 * 513.5)` = 35.8 m/s^3, so `PSC_JERK_XY` above 36 changes
nothing. Without acceleration feed-forward from the show, the shaped
target trails the trajectory by about `2 * (accel / jerk)^2`. That is
0.156 s^2 per m/s/s of trajectory acceleration, and the same amount
appears as overshoot when the trajectory decelerates.

Same smooth test show in each run:

| Settings | Overshoot at stop: gentle / 7.5 m/s / 10 m/s | Tilt | Current | Notes |
|---|---|---|---|---|
| 60 deg, accel 20 (log4) | 0.5-0.7 / 1.8 / 3.0 m | 61-62 deg | 36 A | lost 23 deg of yaw braking from 11 m/s |
| 45 deg, accel 10 (log2, log5) | 0.2 / 0.7 / 1.2-1.35 m | 47 deg | 27 A | clean |
| 60 deg, accel 10, 40 A (log3) | 0.2 / 0.7 / 1.3-1.4 m | 58 deg | 38 A | sank 0.9-1.1 m at 18.9 m/s |

- At 45 deg the current peaks at 26-27 A only briefly, and
  `MOT_BAT_CURR_MAX` 25 with its 5 s time constant never trims throttle.
- Ballooning: braking hard from above 10 m/s (accel 20, log4), the Pro
  climbs 0.2-0.3 m as it pitches back into the airflow. The Z loop cuts
  throttle to 0.00-0.02 for 0.8 s, the low motors sit at 1080 PWM, and
  the mixer has nothing left for yaw. At accel 10 this did not happen.
- In slow shows the vehicle stays within 2-3 cm rms of the controller's
  target (PixelPro log2/log3).

## Show design limits

- Use smooth transitions. Linear transitions overshoot each stop by about
  0.11 x speed^2 m (measured on a Pixel).
- Keep trajectory acceleration to about 5 m/s/s and speed to about
  10 m/s. `WPNAV_SPEED` does not cap show speed: in show mode the shaper
  limits only its correction (`input_pos_vel_accel_xy(...,
  limit_output=false)`), and drones reached 16-19 m/s on a 14.9 m/s move.
- Start and end moves on a curve. Straight 0.2 s segments at move starts
  make the drone lean in two steps when the shaper is stiff.
- Show takeoff calls `set_land_complete(false)`, so the Z integrator
  starts at `-MOT_THST_HOVER` and the takeoff climb lags about 30 cm.
