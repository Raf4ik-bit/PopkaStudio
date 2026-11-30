// The ESP32-S3-Touch-LCD-1.46's I2C bus, its TCA9554 expander and its touch: the SPD2010's own (I2C 0x53, INT GPIO4,
// reset on the expander's EXIO1).
//
// The bus (GPIO11 SDA, GPIO10 SCL) is set up by the display (hd_begin → hx_begin): the panel's reset is on the
// expander, so the bus comes first. The expander (0x20): register 1 — outputs, register 3 — directions (0 — output).
// All its outputs start high: the panel, the touch and the microSD card are out of reset / not selected.
//
// The SPD2010's touch protocol (Espressif's esp_lcd_touch_spd2010): every exchange is a write of a 2-byte register
// address (low byte first), then, as its own transaction, a read. While a finger is down the chip lowers INT; on each
// pulse the task reads the status:
//   status (0x0020, 4 bytes): [0] bit 0 — points, bit 1 — gesture, bit 3 — aux; [1] bit 3 — CPU runs, bit 5 — in CPU
//     mode (not started), bit 6 — in BIOS (just reset); [2..3] — the report's length;
//   in BIOS: clear INT (write 0x0002 0x0001), start the CPU (0x0004 0x0001);
//   in CPU mode: point mode (0x0050 0x0000), start (0x0046 0x0000), clear INT;
//   running, no report: clear INT;
//   a report (0x0300, its length): 4 bytes of header, then 6 a finger — [id] [x low] [y low] [x high << 4 | y high]
//     [weight] …; then the report's status (0xFC02, 8 bytes): [5] 0x82 — done, clear INT; 0x00 — more to read.
// The chip's axes are the screen's (no mirroring) — `touch turn N` changes that on a live board (bring-up).
// No finger for 60 ms (no pulse, no report) — the finger is up.
#include <sdkconfig.h>
#if defined(HALO_BOARD_LCD146)  // this board's port: other boards build their own
#include "halo_lcd146.h"

#include <driver/gpio.h>
#include <driver/i2c_master.h>

static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t tp, exio;
static uint8_t exio_out = 0xFF;

// ---------- The bus and the expander ----------
i2c_master_dev_t *ht_i2c_device(uint8_t addr) {
  if (!bus || i2c_master_probe(bus, addr, 50) != ESP_OK) return nullptr;
  i2c_device_config_t dc = {};
  dc.dev_addr_length = I2C_ADDR_BIT_LEN_7, dc.device_address = addr, dc.scl_speed_hz = 400000;
  i2c_master_dev_handle_t h = nullptr;
  return i2c_master_bus_add_device(bus, &dc, &h) == ESP_OK ? h : nullptr;
}

bool hx_begin() {
  if (bus) return exio;
  i2c_master_bus_config_t bc = {};
  bc.i2c_port = I2C_NUM_0;
  bc.sda_io_num = (gpio_num_t)HALO_PIN_SDA;
  bc.scl_io_num = (gpio_num_t)HALO_PIN_SCL;
  bc.clk_source = I2C_CLK_SRC_DEFAULT;
  bc.glitch_ignore_cnt = 7;
  bc.flags.enable_internal_pullup = 1;
  if (i2c_new_master_bus(&bc, &bus) != ESP_OK) return bus = nullptr, false;
  exio = ht_i2c_device(HALO_EXIO_ADDR);
  if (!exio) return false;
  const uint8_t out[2] = {0x01, exio_out}, dir[2] = {0x03, 0x00};  // outputs high first, then all of them outputs
  i2c_master_transmit(exio, out, 2, 20);
  i2c_master_transmit(exio, dir, 2, 20);
  return true;
}

void hx_set(int bit, bool high) {
  exio_out = high ? exio_out | (1u << bit) : exio_out & ~(1u << bit);
  const uint8_t w[2] = {0x01, exio_out};
  if (exio) i2c_master_transmit(exio, w, 2, 20);
}

HaloI2c halo_i2c(uint8_t addr) {
  return ht_i2c_device(addr);
}

bool halo_i2c_write(HaloI2c d, uint8_t reg, uint8_t val) {  // (the bus driver takes turns between tasks by itself)
  const uint8_t w[2] = {reg, val};
  return d && i2c_master_transmit(d, w, 2, 20) == ESP_OK;
}

bool halo_i2c_read(HaloI2c d, uint8_t reg, uint8_t *buf, int n) {
  return d && i2c_master_transmit_receive(d, &reg, 1, buf, n, 20) == ESP_OK;
}

// ---------- The SPD2010's touch ----------
static TaskHandle_t task;
static DRAM_ATTR volatile uint32_t irq_us;
static volatile uint8_t turn_req = 0xFF;
// How the chip's axes lie on the screen: bit 0 — swap x and y, bit 1 — mirror x, bit 2 — mirror y (after the swap)
static uint8_t turn = 0;
static volatile bool tdbg;  // `touch dbg`: every exchange's status into the log (bring-up)
static uint32_t last_finger_ms;

#define HIST 8
static HaloTouchSample hist[HIST];
static int hist_n, hist_head;
static portMUX_TYPE hist_mux = portMUX_INITIALIZER_UNLOCKED;

int halo_touch_samples(HaloTouchSample *out, int max) {
  portENTER_CRITICAL(&hist_mux);
  const int n = min(max, hist_n);
  for (int i = 0; i < n; i++) out[i] = hist[(hist_head - i + HIST) % HIST];
  portEXIT_CRITICAL(&hist_mux);
  return n;
}

static void IRAM_ATTR tp_isr(void *) {
  irq_us = (uint32_t)esp_timer_get_time();
  if (halo_trace_on) halo_trace_put(TR_TOUCH, irq_us, 0, 0);
  BaseType_t woken = pdFALSE;
  if (task) vTaskNotifyGiveFromISR(task, &woken);
  if (woken) portYIELD_FROM_ISR();
}

static int16_t down_x, down_y, last_x, last_y;
static uint16_t reports;

static void release(const char *why) {
  portENTER_CRITICAL(&hist_mux);
  hist_n = 0;
  portEXIT_CRITICAL(&hist_mux);
  if (reports) LOG("touch up %d,%d: moved %+d,%+d, %u reports (%s)\n", last_x, last_y, last_x - down_x, last_y - down_y,
                   reports, why);
  reports = 0;
}

static bool tp_write(uint16_t reg, const uint8_t *data = nullptr, int n = 0) {
  uint8_t b[6] = {(uint8_t)reg, (uint8_t)(reg >> 8)};
  for (int i = 0; i < n && i < 4; i++) b[2 + i] = data[i];
  const bool ok = i2c_master_transmit(tp, b, 2 + n, 20) == ESP_OK;
  delayMicroseconds(200);
  return ok;
}

static bool tp_read(uint16_t reg, uint8_t *out, int n) {
  if (!tp_write(reg)) return false;
  const bool ok = i2c_master_receive(tp, out, n, 20) == ESP_OK;
  delayMicroseconds(200);
  return ok;
}

static void tp_cmd(uint16_t reg, uint16_t v) {
  const uint8_t d[2] = {(uint8_t)v, (uint8_t)(v >> 8)};
  tp_write(reg, d, 2);
}

#define TP_MAX_LEN (4 + 10 * 6)

// One exchange after a pulse: true — a finger, its raw point in *rx, *ry; false — no finger now (or not ready)
static bool tp_poll(int *rx, int *ry, bool *lifted) {
  *lifted = false;
  uint8_t st[4] = {};
  if (!tp_read(0x0020, st, 4)) return false;
  const bool pt = st[0] & 0x01, gesture = st[0] & 0x02, aux = st[0] & 0x08;
  const bool cpu_run = st[1] & 0x08, in_cpu = st[1] & 0x20, in_bios = st[1] & 0x40;
  const int len = st[3] << 8 | st[2];
  if (tdbg) LOG("touch dbg: status %02X %02X len %d, INT %d\n", st[0], st[1], len, gpio_get_level((gpio_num_t)HALO_PIN_TP_INT));
  if (in_bios) {
    tp_cmd(0x0002, 0x0001), tp_cmd(0x0004, 0x0001);  // clear INT, start the CPU
    return false;
  }
  if (in_cpu) {
    tp_cmd(0x0050, 0x0000), tp_cmd(0x0046, 0x0000), tp_cmd(0x0002, 0x0001);  // point mode, start, clear INT
    return false;
  }
  if (cpu_run && len == 0) {
    tp_cmd(0x0002, 0x0001);
    *lifted = true;
    return false;
  }
  if (!pt && !gesture) {
    if (cpu_run && aux) tp_cmd(0x0002, 0x0001);
    *lifted = true;  // the chip says: no points
    return false;
  }
  if (len < 5 || len > TP_MAX_LEN) return tp_cmd(0x0002, 0x0001), false;
  uint8_t d[TP_MAX_LEN];
  if (!tp_read(0x0300, d, len)) return false;
  bool finger = false;
  if (d[4] <= 0x0A && pt && (len - 4) % 6 == 0) {
    const int weight = d[8];
    *rx = (d[7] & 0xF0) << 4 | d[5];
    *ry = (d[7] & 0x0F) << 8 | d[6];
    finger = weight != 0;
    *lifted = weight == 0;
    if (tdbg) LOG("touch dbg: report len %d id %d x %d y %d weight %d\n", len, d[4], *rx, *ry, weight);
  } else {
    *lifted = true;  // a gesture or no point in the report
  }
  for (int i = 0; i < 4; i++) {  // the report's status: done — clear INT; more — read the rest
    uint8_t hs[8] = {};
    if (!tp_read(0xFC02, hs, 8)) break;
    if (tdbg) LOG("touch dbg: report status %02X, more %d\n", hs[5], hs[3] << 8 | hs[2]);
    if (hs[5] != 0x00) {  // 0x82 — done; any other value (the board answers 0xB4) — done too: without the clear the
      tp_cmd(0x0002, 0x0001);  // chip keeps INT low and serves the same report forever (the first board: 30 a second)
      break;
    }
    const int more = hs[3] << 8 | hs[2];
    if (more <= 0 || more > TP_MAX_LEN || !tp_read(0x0300, d, more)) break;
  }
  return finger;
}

static void touch_task(void *) {
  for (;;) {
    const bool told = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(hist_n ? 30 : 60)) > 0;
    if (turn_req != 0xFF) turn = turn_req, turn_req = 0xFF;
    // Between pulses: with a finger down the line may stay low (no new edge) — read anyway; without one, only on INT
    const bool int_low = gpio_get_level((gpio_num_t)HALO_PIN_TP_INT) == 0;
    if (!told && !int_low) {
      if (hist_n) release("timeout");
      continue;
    }
    const uint32_t t = told ? irq_us : (uint32_t)esp_timer_get_time();
    int rx = 0, ry = 0;
    bool lifted = false;
    if (!tp_poll(&rx, &ry, &lifted)) {
      if (hist_n && (lifted || millis() - last_finger_ms > 120)) release(lifted ? "lift" : "no report");
      continue;
    }
    last_finger_ms = millis();
    int x = rx, y = ry, w = HALO_W, h = HALO_H;
    if (turn & 1) x = ry, y = rx;
    if (turn & 2) x = w - 1 - x;
    if (turn & 4) y = h - 1 - y;
    const HaloTouchSample s = {(int16_t)constrain(x, 0, HALO_W - 1), (int16_t)constrain(y, 0, HALO_H - 1), t};
    portENTER_CRITICAL(&hist_mux);
    hist_head = (hist_head + 1) % HIST;
    hist[hist_head] = s;
    if (hist_n < HIST) hist_n++;
    portEXIT_CRITICAL(&hist_mux);
    trace_mark(TR_TOUCH_READ, s.x, s.y);
    if (!reports++) down_x = s.x, down_y = s.y, LOG("touch down %d,%d (raw %d,%d)\n", s.x, s.y, rx, ry);
    last_x = s.x, last_y = s.y;
  }
}

bool ht_begin() {
  if (!bus) hx_begin();
  hx_set(HALO_EXIO_TP_RST, false);  // reset: low 2 ms, then ~22 ms before it answers (esp_lcd_touch_spd2010)
  delay(2);
  hx_set(HALO_EXIO_TP_RST, true);
  delay(50);
  bool found = false;
  for (int i = 0; i < 6 && !found; i++) {
    found = bus && i2c_master_probe(bus, HALO_TOUCH_ADDR, 50) == ESP_OK;
    if (!found) delay(50);
  }
  i2c_device_config_t dc = {};
  dc.dev_addr_length = I2C_ADDR_BIT_LEN_7, dc.device_address = HALO_TOUCH_ADDR, dc.scl_speed_hz = 100000;  // (as Waveshare's demo)
  if (!found || i2c_master_bus_add_device(bus, &dc, &tp) != ESP_OK) {
    LOG("touch: SPD2010 NOT FOUND (0x%02X)\n", HALO_TOUCH_ADDR);
    return false;
  }
  uint8_t ver[18] = {};
  tp_read(0x0026, ver, sizeof(ver));  // the firmware's version: bytes 14..17 and 10..13 read "SPD" "2010"
  halo_command("touch", [](const char *a) {  // touch turn N — how the chip's axes lie on the screen (bits: swap, mirror x, mirror y)
    int v = 0;
    if (sscanf(a, "turn %d", &v) == 1) turn_req = v & 7;
    else if (strstr(a, "dbg")) tdbg = !tdbg, LOG("touch dbg %s\n", tdbg ? "on" : "off");
    else LOG("touch turn N (now %d): 1 — swap x and y, 2 — mirror x, 4 — mirror y\n", turn);
  });

  xTaskCreatePinnedToCore(touch_task, "halo_touch", 4096, nullptr, 12, &task, 0);
  gpio_config_t io = {};
  io.pin_bit_mask = 1ull << HALO_PIN_TP_INT;
  io.mode = GPIO_MODE_INPUT;
  io.pull_up_en = GPIO_PULLUP_ENABLE;
  io.intr_type = GPIO_INTR_NEGEDGE;
  gpio_config(&io);
  gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
  gpio_isr_handler_add((gpio_num_t)HALO_PIN_TP_INT, tp_isr, nullptr);
  xTaskNotifyGive(task);  // a first read: the chip comes up in BIOS and waits to be started
  LOG("touch: SPD2010 ok (version %02X%02X, %c%c%c%c)\n", ver[5], ver[4], ver[10] ? ver[10] : '?',
      ver[11] ? ver[11] : '?', ver[12] ? ver[12] : '?', ver[13] ? ver[13] : '?');
  return true;
}

#endif  // HALO_BOARD_LCD146
