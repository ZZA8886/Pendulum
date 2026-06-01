# ST-LINK Download and Debug Guide

This project is configured for IAR EWARM C-SPY with ST-LINK.

## Current Project Settings

The active IAR debug driver is already set in `EWARM/Pendulum.ewd`:

- Debug driver: `STLINK_ID`
- Flash loader: enabled
- Download verify: enabled
- Run to `main`: enabled
- CPU clock: `168.0 MHz`
- ST-LINK interface: SWD

If CubeMX or IAR regenerates the debug file, check these settings again in IAR:

1. Open `EWARM/Project.eww`.
2. Right click project `Pendulum` -> `Options...`.
3. `Debugger` -> `Setup` -> `Driver`: select `ST-LINK`.
4. `Debugger` -> `Download`: enable `Use flash loader` and `Verify download`.
5. `Debugger` -> `ST-LINK`: select `SWD`, not JTAG.

## Hardware Connection

Connect ST-LINK to STM32F407ZGT6 SWD pins:

| ST-LINK | STM32F407ZGT6 board |
| --- | --- |
| SWDIO | PA13 / SWDIO |
| SWCLK | PA14 / SWCLK |
| GND | GND |
| 3.3V / VTref | Board 3.3V reference |
| NRST | NRST, optional but recommended |

Notes:

- Keep `BOOT0 = 0` for normal flash boot.
- `3.3V / VTref` is normally a voltage reference for ST-LINK. Power the target board separately unless your ST-LINK and board are designed for ST-LINK power output.
- Keep USB and external power grounds common.

## Download Code in IAR

1. Open `EWARM/Project.eww`.
2. Select project configuration `Pendulum`.
3. Build: `Project` -> `Rebuild All`.
4. Connect ST-LINK and power the board.
5. Download and enter debug: `Project` -> `Download and Debug`, or press `Ctrl + D`.
6. C-SPY should download flash, reset the MCU, and stop at `main()`.
7. Press `F5` or `Go` to run.

## Debug Basics

Common C-SPY controls:

- `F5`: run / continue
- `Ctrl + F5`: stop debugging
- `F10`: step over
- `F11`: step into
- Breakpoint: click the left margin of a source line
- Watch variables: `View` -> `Watch`
- Peripheral registers: `View` -> `Registers`

For the PWM encoder module, useful watch variables/functions:

- `period_count`
- `high_level_count`
- `tim5_cap_update_count`
- `TIM5_Cap_GetAngle()`
- `TIM5_Cap_GetEncoderValue()`

## If ST-LINK Cannot Connect

Try these in order:

1. Check wiring: `GND`, `SWDIO`, `SWCLK`, `VTref/3.3V`.
2. Confirm the board is powered and `BOOT0 = 0`.
3. In IAR `Options` -> `Debugger` -> `ST-LINK`, lower SWD speed.
4. Connect `NRST`, then choose a reset mode like connect under reset if available.
5. Update ST-LINK firmware with STM32CubeProgrammer or ST-LINK Utility.
6. If flash protection was enabled accidentally, use STM32CubeProgrammer for full chip erase.

