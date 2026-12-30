# ED-7275 Equilateral Triangle Motion

[![build](https://github.com/loka0001/ed7275-triangle/actions/workflows/ci.yml/badge.svg)](https://github.com/loka0001/ed7275-triangle/actions/workflows/ci.yml)

Firmware for the ED-7275 three-wheel omni-directional mobile robot (ATmega128 with LM628/629 motion controllers) that drives the robot along an equilateral triangle path after a 3-second countdown.

![Diagram of the triangular path and the wheel targets for each side](docs/path.svg)

*Diagram drawn from the wheel target table in `main.c`, not a recording of the robot.*

## Why

A three-wheel omni robot can drive in any direction without turning. Tracing a closed triangle shows that the wheel targets are right: if they are, the robot ends where it started, facing the same way.

## Team Members

- Ahmed Nasr ALmemy
- Mohamed Ahmed Hassan Abo Younes
- Malek Sobhy Obieda
- Yousef Ahmed Abdulhaleem

## Overview

On power-up, the firmware runs a 3-second countdown on the 16x2 LCD and then executes three equal legs with a short pause at each corner. Pressing any panel key during the countdown, motion, or corner pause immediately stops the motors.

### Kinematics

With three omni wheels spaced 120 degrees apart, driving two wheels with equal and opposite encoder targets while holding the third wheel idle moves the robot in a straight line without yaw. Rotating the wheel roles cyclically changes the heading by 120 degrees per corner, forming a closed equilateral triangle:

| Side | M0 (counts) | M1 (counts) | M2 (counts) |
| --- | ---: | ---: | ---: |
| 1 | +1157 | -1157 | 0 |
| 2 | 0 | +1157 | -1157 |
| 3 | -1157 | 0 | +1157 |

Each leg is monitored through the LM628/629 encoders for tracking errors, unexpected motion on the idle wheel, stalled progress, and per-leg timeout.

## Building

Requires `avr-gcc` and `avr-objcopy` (Windows batch script expects `C:\avr-gcc\bin`).

### Windows

Run `build.cmd` to generate `build\triangle.hex`.

### Command Line (Linux / Windows)

```bash
avr-gcc -mmcu=atmega128 -std=gnu11 -Os -Wall -Wextra -o triangle.elf main.c
avr-objcopy -O ihex -R .eeprom triangle.elf triangle.hex
```

## Flashing (AVRDUDESS)

1. Connect the programmer (`avrisp2` on `usb`) and verify the MCU is detected as **ATmega128** (`1E9702`).
2. Select `triangle.hex` (Intel Hex) in the **Flash** section, choose **Write**, and click **Go**.
3. Leave EEPROM, fuses, and lock bits unchanged.
4. Keep the wheels off the ground during initial testing and power-cycle the robot if `RESET LOCK` appears after flashing.

## Testing

There is no automated hardware test. CI only checks that the firmware compiles for the ATmega128 with `-Wall -Wextra -Werror`. Motion has to be checked on the robot.

## Known issue

`F_CPU` is defined as 16 MHz, which sets the `_delay_ms` pauses, while `TIMER_HZ` assumes an 11.0592 MHz clock for the countdown and the motion time limit. Only one can match the board. Check the crystal and make the two agree before relying on the timings.
