# Hardware setup

Reference for the custom flight-controller firmware. Pin data comes from
ArduPilot's `MatekH743` hwdef (shared by H743-WING/SLIM/MINI), see
`docs/specs/` for the board spec sheet and wiring images.

## Components

| Part            | Item                                                        |
|-----------------|-------------------------------------------------------------|
| Flight ctrl     | Matek H743-SLIM **V3**, STM32H743VIH6 (480 MHz, 8 MHz HSE)  |
| IMUs            | 2× ICM42688-P: SPI1 (primary) + SPI4 (backup). Matek also ships V3 with an ICM42605 on SPI4; the driver accepts both. |
| Baro            | DPS310 on I2C2 (addr 0x76)                                  |
| Receiver        | FlySky FS-iA10B, iBUS → RX6 pad, powered from 4V5 + GND     |
| ESCs            | 4× 30 A SimonK (standard PWM only, no DShot)                |
| Motors          | 4× 1000 kV                                                  |
| Props           | 10" (2× CW, 2× CCW)                                         |
| Battery         | 3S LiPo 11.1 V, 5500 mAh                                    |
| Power dist.     | PDB-XT60 (5 V and 12 V regulated outputs)                   |
| Storage         | microSD card on the board's card slot (SanDisk Ultra 32 GB, FAT32), flight log |

## MCU pin map (what this firmware uses)

### Motor outputs (SimonK PWM)

| Pad | Pin  | Timer options                          | Notes                         |
|-----|------|----------------------------------------|-------------------------------|
| S1  | PB0  | TIM3_CH3 (AF2) / TIM8_CH2N (AF3)       | ArduPilot uses TIM8_CH2N      |
| S2  | PB1  | TIM3_CH4 (AF2) / TIM8_CH3N (AF3)       | ArduPilot uses TIM8_CH3N      |
| S3  | PA0  | TIM5_CH1 (AF2)                         |                               |
| S4  | PA1  | TIM5_CH2 (AF2)                         |                               |

Plan: TIM3 CH3/CH4 for S1/S2 (plain outputs, no need for TIM8's complementary-
output and BDTR/MOE setup) + TIM5 CH1/CH2 for S3/S4. Both run at 1 MHz tick,
1000–2000 µs pulse, 400 Hz frame. ESC signal + GND only (ESC BEC red wire is not
connected).

### RC receiver

| Pad | Pin | Peripheral | Notes                                              |
|-----|-----|------------|----------------------------------------------------|
| RX6 | PC7 | USART6_RX  | iBUS: 115200 8N1, not inverted                     |
| TX6 | PC6 | USART6_TX  | unused                                             |

iBUS frame (sent every ~7 ms):

| Bytes  | Content                                                    |
|--------|------------------------------------------------------------|
| 0–1    | 0x20 0x40 (length 32, command 0x40)                        |
| 2–29   | 14 channels, uint16 little-endian, 1000–2000 µs            |
| 30–31  | checksum, uint16 LE = 0xFFFF − sum of bytes 0–29           |

The receiver's iBUS servo port goes to RX6. Its SENS port (telemetry) is unused.

Measured on the bench (2026-12-12): ~130 frames/s, no checksum errors.

| Input                         | Channel | Reading                 |
|-------------------------------|---------|-------------------------|
| right stick right             | CH1     | 1500 → 2000 (roll +)    |
| right stick up (away from you) | CH2    | 1500 → 2000: stick up = **nose down**, so pitch setpoint = −(CH2 − 1500) |
| left stick up                 | CH3     | 1000 → 1999 (throttle)  |
| left stick right              | CH4     | 1500 → ~1994 (yaw +)    |
| SwA                           | CH5     | 1000 / 2000             |
| SwC up / middle / down        | CH6     | 1000 / 1500 / 2000      |

**Link loss.** With no failsafe set on the transmitter, the FS-iA10B keeps
sending frames with the last stick values when the transmitter is switched off
(throttle held at 1584 for the whole test). Frame timing alone cannot detect
this. Fix:

1. Transmitter: Functions setup → End points: CH3 low end to 120%. Throttle stick
   fully down. Functions setup → Failsafe → CH3: On, save (≈ 880 µs). End point
   back to 100%. Also set CH1/CH2/CH4 failsafe to centre, and CH5 (SwA) and
   CH7 (SwB, altitude hold) to off.
2. Firmware: link is lost when no valid frame arrives for 100 ms **or**
   CH3 < 950 µs (normal minimum is ~1000).

Retest with the failsafe set: transmitter off → throttle 900 µs within ~3 s,
frames keep coming at 130/s, firmware reports LINK LOST; transmitter on →
normal values again. In that test CH5 went to 2000 during failsafe although
SwA rests at 1000, so the CH5 failsafe must be re-saved with SwA in its rest
position. The firmware ignores all channels while the link is lost anyway.

The 4V5 rail is also live on USB power, so the receiver works on the bench
without a battery.

Stick layout (Mode 2, FlySky default AETR channel order):

| Channel | Stick                  | Function | Spring-centred |
|---------|------------------------|----------|----------------|
| CH1     | right stick left/right | roll     | yes            |
| CH2     | right stick up/down    | pitch    | yes            |
| CH3     | left stick up/down     | throttle | no             |
| CH4     | left stick left/right  | yaw      | yes            |
| CH5     | SwA (2-pos)            | arm (planned) | –         |
| CH6     | SwC (3-pos)            | calibration, see [calibration.md](calibration.md) | – |
| CH7     | SwB                    | altitude hold, on above 1700 µs (disabled at present) | – |
| CH8     | SwD (assign it on the transmitter: Functions → Aux. channels) | height help in manual flight, on above 1700 µs ([control.md](control.md)) | – |
| CH9     | VrA (knob)             | not used | – |

Channel direction (e.g. reversed CH2) will be checked on the bench and fixed in
software.

### Sensors

| Device   | Bus  | SCK  | MISO | MOSI | CS   | Mounting rotation (ArduPilot)   |
|----------|------|------|------|------|------|---------------------------------|
| ICM42688-P | SPI1 | PA5  | PA6  | PD7  | PC15 | body = ( x, −y, −z) of chip   |
| ICM42688-P (or ICM42605) | SPI4 | PE12 | PE13 | PE14 | PC13 | body = (−y, −x, −z) of chip |
| DPS310   | I2C2 | SCL PB10, SDA PB11 | | | |                                    |

SPI mode 3, up to 24 MHz on both chips (currently 6.25 MHz setup / 12.5 MHz
reads). Both share the same register map family (WHO_AM_I: 42688-P = 0x47,
42605 = 0x42), so one driver covers both. The chip-to-body mappings above were
measured on the bench (flat, nose up) and differ from ArduPilot's hwdef
rotations (YAW_180 / YAW_270) by a 180° pitch. The hwdef defines no data-ready interrupt pins, so sensors are polled
from a timer at a fixed rate.

V1.0 (MPU6000 + ICM20602) and V1.5 (MPU6000 + ICM42605) use other chips; this
firmware targets V3 only.

### microSD card (flight log)

| Signal | Pin  | Notes                              |
|--------|------|------------------------------------|
| D0–D3  | PC8–PC11 | SDMMC1, 4-bit data, AF12       |
| CK     | PC12 | SDMMC1 clock, 25 MHz after identification (400 kHz while identifying) |
| CMD    | PD2  | SDMMC1 command, AF12               |

The card needs a FAT32 partition with an MBR table. Insert or remove it with the
board unpowered. Log format and how to read it: [flight_log.md](flight_log.md),
"SD card log".

### Misc

| Function          | Pin  | Notes                           |
|-------------------|------|---------------------------------|
| LED blue          | PE3  | status                          |
| LED red           | PE4  | status (ArduPilot calls it green) |
| Buzzer            | PA15 | TIM2_CH1                        |
| VBAT sense        | PC0  | ADC1, divider ×11               |
| Current sense     | PC1  | ADC1 (no sensor on this build)  |
| USB (OTG1)        | PA11/PA12 | debug console / DFU flashing |
| SWD               | PA13/PA14 | pads on board, if accessible |

## Power

```
3S LiPo ─XT60─> PDB ─┬─> 4× SimonK 30A ─> motors
                     ├─> 5V / 12V outputs
                     └─> VBAT + GND ─> FC (JST-SH 8-pin: Vbat/G/Curr/Rx8/S1–S4)
FC 4V5 ─> FS-iA10B
FC S1–S4 + GND ─> ESC signal + GND
```

- The FC runs from VBAT (6–36 V input; 3S is 9.9–12.6 V) through its onboard
  5 V BEC. The same voltage reaches the VBAT sense pin (PC0, ×11 divider), so
  the firmware can measure the battery directly for low-voltage warnings and
  cutoff.
- The Curr and Rx8 pins on the JST connector are unused (no current sensor).
- With USB only, the MCU and receiver are on but the ESCs are not. With the
  battery in, the ESCs are live. The firmware must therefore send no pulse (or
  1000 µs) on S1–S4 from reset until it is armed. SimonK ESCs do not arm
  without a valid low-throttle signal.

## Open questions

- All-up weight and motor size (e.g. 2212), to check thrust margin.
- Motor numbering vs frame position, and X vs + (later).
