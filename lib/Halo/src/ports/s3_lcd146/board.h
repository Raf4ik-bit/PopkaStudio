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
// The screens are the 466-px round watch's, drawn 412/466 the size (Halo.h: halo_view_x; the finger — halo_ui.cpp)
#define HALO_DESIGN_W 466

// microSD on SDMMC, 1-bit (as Waveshare's SD_Card): CLK 14, CMD 17, D0 16; its D3 is the expander's EXIO4, held
// high from the start (halo_lcd146_touch.cpp). HALO_SD_CS only says "this board has a card" to the Music player
#define HALO_SD_MMC 1
#define HALO_SD_CLK 14
#define HALO_SD_CMD 17
#define HALO_SD_D0 16
#define HALO_SD_CS -1

