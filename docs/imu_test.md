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

1. Unplug USB. Hold the **BOOT** button, plug USB in, release.
   `lsusb` should list `0483:df11 STMicroelectronics STM Device in DFU Mode`.
2. `cmake --build build --target flash`
3. Unplug and replug USB (clean start). The board appears as `/dev/ttyACM0`.

This erases whatever firmware was on the board. The ROM bootloader stays, so the
board can always be reflashed this way.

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

LEDs: green on = both IMUs detected. Blue blinks slowly when all is fine, fast if
an IMU failed. (If the LEDs are active-low, green is on when an IMU failed: note
which.)

## Checks

### 1. Detection

Both lines should say OK: ICM42688P `0x47`, ICM42605 `0x42`.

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
