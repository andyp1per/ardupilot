# Light Dynamix Pixel (lightdynamix-pixel): hardware notes

Board target `lightdynamix-pixel`, APJ board ID 5280 on this branch
(`AP_HW_Dynamix_PIXEL`). The original Pixel uses a Matek H743 flight
controller with bidirectional DShot.

- The board definition includes `MatekH743-bdshot` and adds only the
  board ID and `AP_COPTER_ADVANCED_FAILSAFE_ENABLED 1`, which compiles in
  the advanced failsafe.
- The fleet's original Pixels identify as board 1013 (MatekH743) in their
  bootloaders, according to Light Dynamix's patch review of 2026-12-02. A
  5280 image will not load through those bootloaders without the board ID
  check overridden. This has not been checked on hardware here.
- There is no `defaults.parm` on this branch, so a build from this target
  starts from stock ArduPilot defaults. Skybrush's tree carried 142
  defaults for the Pixel at the older base.
- This target is also the base for `lightdynamix-motherboard` (Pyro) and
  `lightdynamix-pixelmb` (New Pixel) through `include`.
