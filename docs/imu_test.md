# IMU bench test

First firmware: reads both IMUs at 1 kHz and streams them over the USB serial
port. No motor output exists in this build. Props off anyway, battery not needed.

## One-time setup

```bash
sudo apt install gcc-arm-none-eabi libnewlib-arm-none-eabi dfu-util
sudo cp scripts/50-stm32-dfu.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
scripts/fetch_deps.sh          # CMSIS + TinyUSB into third_party/ (already done once)
```

## Build

```bash
cmake -S . -B build
cmake --build build            # -> build/fw.bin
```

## Flash

```bash
cmake --build build --target flash
```

If our firmware is running, the flash script sends `DFU!` on the console, the
firmware jumps into the STM32 ROM bootloader, and dfu-util flashes. No button
needed. The board restarts into the new firmware as `/dev/ttyACM0`.

First flash, or if the firmware is broken: unplug USB, hold **BOOT**, plug in,
release, then run the same command. `lsusb` lists `0483:df11 ... DFU Mode`.

dfu-util always ends with `Error during download get_status`: the ROM resets
into the new firmware before answering. The script checks for
`File downloaded successfully` and prints `Flash OK`.

The ROM bootloader cannot be erased, so the BOOT button always works.

## Run

```bash
python3 -m serial.tools.miniterm /dev/ttyACM0 115200
```

(Exit with Ctrl+].) On connect it prints both IMUs' WHO_AM_I and OK/FAIL.

| Key | Output                                            |
|-----|---------------------------------------------------|
| b   | body axes (g, °/s, °C), 10 Hz, averaged over 100 ms |
| r   | raw chip-axis LSB values, 10 Hz                  |
| n   | mean / standard deviation over 1 s, plus read errors |
| p   | pause                                             |
| i   | re-initialise IMUs                                |
| h   | status and help                                   |
| d   | raw SPI register dump (debugging)                 |
| DFU! | typed exactly: jump to the ROM bootloader (used by the flash script) |

LEDs: blue blinks slowly when all is fine, fast if an IMU failed. The red status
LED (PE4) is driven as "both IMUs OK". A second red LED is the always-on 3.3 V
indicator.

## Checks

### 1. Detection

Both lines should say OK. WHO_AM_I `0x47` = ICM42688-P, `0x42` = ICM42605.

### 2. Noise and bias (key `n`, board flat and untouched)

| Value                | Expected                                     |
|----------------------|----------------------------------------------|
| read errors          | 0                                            |
| samples per second   | ~1000                                        |
| \|a\|                | 1.00 ± 0.03 g                                |
| accel std            | < 0.005 g                                    |
| gyro mean (bias)     | within ±1 °/s (fixed by gyro calibration later) |
| gyro std             | < 0.2 °/s                                    |

Tap the table: the std values should jump, then settle.

### 3. Axis directions (key `b`)

Body axes are FRD: x forward (arrow), y right, z down. The two IMUs should agree
with each other on every line.

| Hold the board…                         | Expected accel (g)  |
|-----------------------------------------|---------------------|
| flat, components up                     | (0, 0, −1)          |
| nose up 90° (arrow pointing at the sky) | x ≈ +1              |
| right side down 90°                     | y ≈ −1              |

| Rotate the board…                       | Expected gyro sign  |
|-----------------------------------------|---------------------|
| roll right (right side moving down)     | x positive          |
| pitch nose up                           | y positive          |
| yaw clockwise, seen from above          | z positive          |

If an IMU fails a line, note which line and the reading. The fix is one line in
`src/main.c` (the `map` of that IMU), not a wiring change.

## Results (2026-12-12, board flat on a desk)

Both chips report WHO_AM_I 0x47 (two ICM42688-P).

| Value             | IMU1 (SPI1)              | IMU2 (SPI4)              |
|-------------------|--------------------------|--------------------------|
| samples/s, errors | 1000, 0                  | 1000, 0                  |
| accel flat (body) | (−0.004, −0.007, −1.008) | (−0.006, +0.006, −1.017) |
| accel std         | ~0.001 g                 | ~0.001 g                 |
| gyro bias (°/s)   | −0.13, +0.37, −0.21      | +1.34, +0.15, −0.90      |
| gyro std (°/s)    | 0.04–0.11                | 0.06–0.07                |
| temperature       | 32 °C                    | 35 °C                    |

The IMU2 x bias is slightly above the ±1 °/s guide; the boot gyro calibration
removes it.

Gyro directions, checked by moving the board by hand and comparing each gyro
reversal with the accelerometer tilt:

- nose up → gyro y positive (accel x rising) ✓
- left side down → gyro x negative (accel y rising) ✓
- yaw: z follows from the same chip mapping; both IMUs agree (peaks −61 / −73 /
  −85 °/s on y / x / z for both).
