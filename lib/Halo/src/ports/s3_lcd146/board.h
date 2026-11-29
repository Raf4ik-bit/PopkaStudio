// Waveshare ESP32-S3-Touch-LCD-1.46 (also -B): ESP32-S3R8 (8 MB PSRAM, 16 MB flash), a round 1.46″ 412 × 412 TFT
// (SPD2010, QSPI) with its touch in the same chip (I2C 0x53). The numbers every part of Halo needs to know about this
// board. Community board: written from Waveshare's docs and Espressif's SPD2010 drivers, its first runs on hardware are
// in its pull request.
#pragma once

#define HALO_W 412
#define HALO_H 412
#define HALO_ROWS 16                                // rows in a band
#define HALO_BANDS ((HALO_H + HALO_ROWS - 1) / HALO_ROWS)
#define HALO_HOT IRAM_ATTR __attribute__((noinline))  // hot drawing code — in internal memory
#define HALO_PX(c) __builtin_bswap16(c)             // a pixel in memory: the panel takes the high byte first
#define HALO_CPU_MHZ 240
#define HALO_TLS __thread
#define HALO_ROUND 1  // the screen is a circle: nothing outside it is drawn
// The SPD2010 takes a window only in whole groups of 4 columns (Waveshare's own LVGL demo rounds every area so):
// a band's columns start at 4n and end at 4m + 3. The round watch's port aligns to 2; this one to 4
#define HALO_COL_ALIGN 4
#define HALO_NO_SPEAKER 1  // no sound yet (halo_audio_begin says no): an app's alert is the screen's only (pomodoro.h)

// microSD (SPI, its own bus: SPI3 — SPI2 is the display's). Its CS is on the TCA9554 expander (EXIO3), not a GPIO:
// HALO_SD_CS stays undefined until the Music player can drive a CS through the expander (music_sd.h)
#define HALO_LCD146_SD_MOSI 17
#define HALO_LCD146_SD_SCK 14
#define HALO_LCD146_SD_MISO 16
