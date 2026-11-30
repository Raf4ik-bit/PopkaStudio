# Waveshare ESP32-S3-Touch-LCD-1.46 — hardware and bring-up

Community board. The port (`lib/Halo/src/ports/s3_lcd146/`) was written from Waveshare's wiki
(docs.waveshare.com/ESP32-S3-Touch-LCD-1.46) and Espressif's SPD2010 drivers (esp_lcd_spd2010,
esp_lcd_touch_spd2010).

| Part | Chip | Wiring |
|---|---|---|
| Display | SPD2010, 412 × 412 TFT, QSPI | SD0 46, SD1 45, SD2 42, SD3 41, SCK 40, CS 21, TE 18; RST — expander EXIO2; backlight GPIO5 (PWM) |
| Touch | SPD2010 (same chip), I2C 0x53 | SDA 11, SCL 10, INT 4; RST — expander EXIO1 |
| IO expander | TCA9554, I2C 0x20 | EXIO1 touch RST, EXIO2 LCD RST, EXIO4 microSD D3 (held high), EXIO5/6 IMU INTs |
| Motion sensor | QMI8658, I2C 0x6B | accel + gyro (`halo_imu_*`), the chip's pedometer (Steps); its INTs go to the expander, so it cannot wake the board |
| Clock chip | PCF85063, I2C 0x51 | keeps the time while the board is off (battery or RTC cell); command `rtc` |
| Speaker | PCM5101 DAC, I2S0 | BCK 48, LRCK 38, DIN 47; volume in software |
| Microphone | MSM261 I2S MEMS, I2S1 | SCK 15, WS 2, SD 39 |
| microSD | SDMMC, 1-bit | CLK 14, CMD 17, D0 16 (the Music player reads `/music`) |
| Battery | — (charger only) | voltage on GPIO8 through 1:3; above 4.25 V counts as "no cell, on USB"; command `battery` |
| PWR button | — | GPIO6 (low pressed), GPIO7 keeps battery power on (`poweroff` lets go) |
| Free GPIOs | header | 43 (TXD), 44 (RXD): `gpio`, `gpio 43 1`, `gpio 43 0`, `gpio 43 in`. 19/20 are USB: not touched |

## What the port does differently from the round 1.75″ watch

- The panel's reset is on the TCA9554 expander, so the I2C bus starts before the display.
- The SPD2010's long vendor start-up sequence instead of the CO5300's few commands.
- A window takes whole groups of 4 columns (`HALO_COL_ALIGN 4`): the frame engine aligns every band so.
- Brightness is the backlight's PWM (GPIO5), not a panel command.
- If TE never arrives, a 60 Hz timer stands in for it (the log says so once).
- Sleep only "pretends" (backlight off, frames go on), as on the WT32-SC01 Plus.

## Bring-up commands (serial console, 115200)

- `lcd146` — the display's state: how bands are sent, whether TE comes.
- `lcd146 win` — send a window with every band (try this if the picture is torn or shifted in strips);
  `lcd146 cont` — back to "write continue".
- `touch turn N` — how the touch axes lie on the screen: 1 swap x/y, 2 mirror x, 4 mirror y (add them up).
- `rtc`, `battery`, `gpio`, `steps`, `pwr` / `pwr long`, `poweroff`.
- `sys`, `shot`, `bright N` — as on the other boards.

## Not tried on hardware yet

Everything above: the first runs on a real board are in the pull request that added it.
