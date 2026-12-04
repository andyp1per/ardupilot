# Light Dynamix Pyro (lightdynamix-motherboard): hardware notes

Board target `lightdynamix-motherboard`, APJ board ID 5281
(`AP_HW_Dynamix_PYRO`). The boot banner and board name read "Pyro".

## Hardware

- The Light Dynamix motherboard, laid out as a Matek H743. The target
  includes `lightdynamix-pixel`, which includes `MatekH743-bdshot`.
- Differences from the MatekH743-bdshot definition:
  - The IMU list is replaced by four probes, all
    `ROTATION_PITCH_180_YAW_270`: ICM42688, ICM42605, ICM20602, MPU6000.
  - PA2, PA3, PD12 and PD13 are the pyro trigger outputs PINIO1-4
    (GPIO 54-57), held low at boot. On the MatekH743-bdshot they are
    PWM5-8.
  - OSD is off by default.
- `defaults.parm` carries the Pyro tune, which differs from the Pixel's
  (for example hover 0.20 against 0.41). The Pyro was not part of the
  December 2026 position-control tests.

## Pixels on this target

The New Pixel uses the same hardware through `lightdynamix-pixelmb`
(APJ 5282), which removes the pyro outputs and carries the Pixel tune.
A Pixel airframe should not run this target. Drone 187 did, with the
Pixel tune loaded as parameters, until 2026-12-03; the move to pixelmb is
described in `../lightdynamix-pixelmb/HardwareNotes.md`.

`TrayLanding.md` in this directory is the pixelmb fleet's tray-landing
analysis (drones 161-196). It is kept here for history.
