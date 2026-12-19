# ED-7275 Equilateral Triangle Motion

Firmware for the ED-7275 three-wheel omni-directional mobile robot (ATmega128 with LM628/629 motion controllers) that drives the robot along an equilateral triangle path after a 3-second countdown.

## Team Members

- Ahmed Nasr Elmemy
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
