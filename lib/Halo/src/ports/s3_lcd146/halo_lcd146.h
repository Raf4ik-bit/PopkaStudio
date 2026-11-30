// The ESP32-S3-Touch-LCD-1.46 board's own declarations: its pins and what its files give each other. Other boards never
// see this file.
#pragma once

#include "halo_internal.h"
#include "../esp32_common/halo_esp32.h"

// The board's pins (Waveshare's wiki and schematic, docs.waveshare.com/ESP32-S3-Touch-LCD-1.46)
// Display: SPD2010 on QSPI (SPI2). Its reset is on the expander (EXIO2), the backlight a GPIO (PWM)
#define HALO_PIN_SD0 46
#define HALO_PIN_SD1 45
#define HALO_PIN_SD2 42
#define HALO_PIN_SD3 41
#define HALO_PIN_SCLK 40
#define HALO_PIN_CS 21
#define HALO_PIN_TE 18
#define HALO_PIN_BL 5
// One I2C bus for the touch (SPD2010, 0x53), the expander (TCA9554, 0x20), the motion sensor (QMI8658) and the clock
// chip (PCF85063)
#define HALO_PIN_SDA 11
#define HALO_PIN_SCL 10
#define HALO_PIN_TP_INT 4
#define HALO_PIN_BOOT 0
#define HALO_PIN_RTC_INT 9
// Sound (not used yet): a PCM5101 DAC (no I2C) and an I2S microphone
#define HALO_PIN_BCLK 48
#define HALO_PIN_LRCK 38
#define HALO_PIN_DOUT 47
#define HALO_PIN_MIC_SCK 15
#define HALO_PIN_MIC_WS 2
#define HALO_PIN_MIC_SD 39

#define HALO_TOUCH_ADDR 0x53
#define HALO_EXIO_ADDR 0x20
// The expander's outputs, as Waveshare's demo numbers them: EXIOn is the chip's bit n − 1
#define HALO_EXIO_TP_RST 0   // EXIO1
#define HALO_EXIO_LCD_RST 1  // EXIO2
#define HALO_EXIO_SD_D3 3    // EXIO4: the card's D3 (the wiki says EXIO3; Waveshare's code drives EXIO4)

// The QSPI clock: 80 MHz. 40 MHz (Waveshare's demo) was tried for black lines and ripples in fast page swipes, but
// the board's screen stayed black with it (30 Nov 2026); -DHALO_LCD146_SPI_HZ=40000000 to try it again
#ifndef HALO_LCD146_SPI_HZ
#define HALO_LCD146_SPI_HZ 80000000
#endif

// ---------- The display (halo_lcd146_display.cpp) ----------
bool hd_begin(uint32_t hz, int buffers, uint8_t brightness);
uint16_t *hd_buffer();                       // a free DMA buffer (waits while all are queued)
void hd_buffer2(uint16_t **a, uint16_t **b);  // two at once — the next one and the one after (two hd_send in order)
void hd_send(int x0, int y, int w, int rows);  // the buffer hd_buffer gave — into the queue (does not wait)
void hd_wait_idle();                         // everything is on the display
bool hd_wait_te(uint32_t count, uint32_t timeout_ms);  // wait until the TE counter reaches count
void hd_te_snapshot(uint32_t *count, uint32_t *rise);   // the last TE's number and its time, as a pair
uint32_t hd_te_count();
uint32_t hd_te_period();
uint32_t hd_te_rise();
uint32_t hd_te_blank();                    // TE's pause: the pass over the rows starts when it ends
void hd_set_brightness(uint8_t level);       // between frames (the engine calls it)
void hd_set_power(bool on);                  // the panel is seen / dark — between frames too
int hd_buffers();
void hd_state(int *fly, int *queued, int *free_bufs);  // the output queue — for sys
void hd_regs(char *out, int n);              // the DMA channel and SPI2 in a line — for sys

// ---------- The I2C bus and the expander (halo_lcd146_touch.cpp) ----------
bool hx_begin();                             // the bus and the TCA9554: all its outputs high (out of reset)
void hx_set(int bit, bool high);             // one expander output
struct i2c_master_dev_t;
i2c_master_dev_t *ht_i2c_device(uint8_t addr);  // one more device on the bus (400 kHz); nullptr — it did not answer

// ---------- Battery, PWR, GPIOs (halo_lcd146_system.cpp); the clock chip (halo_lcd146_rtc.cpp) ----------
#define HALO_PIN_BAT_ADC 8   // the battery through a 1:3 divider
#define HALO_PIN_PWR_KEY 6   // PWR button, low when pressed
#define HALO_PIN_PWR_HOLD 7  // high — the board keeps its battery power on
void hb_begin();
void hr_begin();  // the system clock from the chip, when it has a time
void hr_tick();   // halo_loop: the chip follows the system clock's jumps

// ---------- Sleep and buttons (halo_lcd146_system.cpp, halo_lcd146_frame.cpp) ----------
void hp_frame_end();     // the engine, once the frame is on the screen: asked to sleep — "pretend" and watch the wake-ups
void hf_swallow_boot();  // the BOOT press that woke the board: not a press (halo_lcd146_frame.cpp)

// ---------- Touch (halo_lcd146_touch.cpp) ----------
bool ht_begin();
