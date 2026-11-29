// Halo's own display driver for the SPD2010 (QSPI) of the ESP32-S3-Touch-LCD-1.46.
//
// It is the round 1.75″ watch's driver (ports/s3_amoled175/halo_display.cpp — its long story is there): the SPD2010
// speaks the same QSPI protocol as the CO5300, so a frame is the same bands in small DMA buffers, sent by our own
// interrupt-driven queue. What differs here:
//   * the panel's start-up — the SPD2010's long vendor sequence (Espressif's esp_lcd_spd2010, Apache-2.0), and its reset
//     is on the TCA9554 expander (EXIO2), not a GPIO;
//   * a window takes whole groups of 4 columns (the engine aligns bands so: HALO_COL_ALIGN), no column offset;
//   * the first band of a window carries its pixels with RAMWR itself (0x32, address 0x002C00, as esp_lcd does),
//     the next ones with "write continue" (0x3C), as on the CO5300. `lcd146 win` sends a window with every band instead,
//     should a panel not take the continue;
//   * a TFT with a backlight: brightness is the backlight's PWM on GPIO5, not a command;
//   * should TE never come (a panel left without it), a 60 Hz timer stands in for it, so the engine never waits 50 ms.
//
// The SPD2010 protocol on QSPI:
//   * a command — on one line: byte 0x02, address 0x00 command 0x00, data;
//   * pixels — on four lines: byte 0x32, address 0x00 0x2C 0x00 (RAMWR) or 0x00 0x3C 0x00 (continue), RGB565 high byte
//     first;
//   * the window: CASET (0x2A), RASET (0x2B); the window runs to the bottom of the screen: the next band under this one
//     with the same columns goes without window commands;
//   * CS (GPIO21) — our own: low while a transfer runs.
#include <sdkconfig.h>
#if defined(HALO_BOARD_LCD146)  // this board's port: other boards build their own
#include "halo_lcd146.h"

#include <esp_timer.h>
#include <driver/gpio.h>
#include <driver/spi_master.h>
#include <esp_intr_alloc.h>
#include <hal/dma_types.h>
#include <hal/gdma_ll.h>
#include <hal/spi_ll.h>
#include <soc/gdma_channel.h>

#define X_OFFSET 0  // the panel's first column
#define MAX_PX (HALO_ROWS * HALO_W)
#define MAX_BUFS 4

static spi_device_handle_t dev_init, dev_fast;

struct Shape {  // регистры SPI для одного вида передачи — как их выставил драйвер
  uint32_t ctrl, user, user1, user2, misc;
};
enum { SHAPE_CMD4, SHAPE_CMD0, SHAPE_PX };
static DRAM_ATTR Shape shapes[3];
static DRAM_ATTR dma_descriptor_t desc[(MAX_PX * 2 + 4091) / 4092];
static int dma_ch = -1;
static intr_handle_t dma_intr;

struct Job {
  const uint16_t *buf;
  int bytes;
  bool win;
  uint32_t caset, paset;  // 4 байта данных окна, как в регистре W0
  uint16_t y;
};
static uint16_t *bufs[MAX_BUFS];
static int nbufs, next_buf;
static DRAM_ATTR Job jobs[MAX_BUFS];
static DRAM_ATTR volatile int q_head, q_count, fly = -1;
static DRAM_ATTR uint32_t fly_t;
static DRAM_ATTR int resends;  // пачка в полёте: сколько раз она ушла ещё раз после сбоя DMA (take_free; kick — 0)
static DRAM_ATTR SemaphoreHandle_t free_sem;
static portMUX_TYPE q_mux = portMUX_INITIALIZER_UNLOCKED;
static int last_x = -1, last_w, last_y;  // окно прошлой пачки

// ---------- Свои передачи (IRAM) ----------
static inline void IRAM_ATTR cs_low() {
  REG_WRITE(GPIO_OUT_W1TC_REG, 1u << HALO_PIN_CS);
}
static inline void IRAM_ATTR cs_high() {
  REG_WRITE(GPIO_OUT_W1TS_REG, 1u << HALO_PIN_CS);
}

static void IRAM_ATTR set_shape(int kind, uint32_t addr) {
  spi_dev_t *hw = &GPSPI2;
  const Shape &s = shapes[kind];
  spi_ll_clear_int_stat(hw);
  hw->ctrl.val = s.ctrl, hw->user.val = s.user, hw->user1.val = s.user1, hw->user2.val = s.user2;
  hw->misc.val = s.misc;
  hw->addr = addr << 8;  // 24 бита адреса — от старшего бита регистра
}

static inline void IRAM_ATTR go() {
  cs_low();
  spi_ll_apply_config(&GPSPI2);
  spi_ll_user_start(&GPSPI2);
}

static inline void IRAM_ATTR finish() {
  while (!spi_ll_usr_is_done(&GPSPI2)) {
  }
  cs_high();
}

// Команда с 0..4 байтами данных (из регистра W0, без DMA) — ~1 мкс, ждём тут же
static void IRAM_ATTR own_cmd(uint8_t cmd, uint32_t data, int n) {
  spi_dev_t *hw = &GPSPI2;
  set_shape(n ? SHAPE_CMD4 : SHAPE_CMD0, (uint32_t)cmd << 8);
  spi_ll_dma_tx_enable(hw, 0);
  if (n) {
    hw->data_buf[0] = data;
    spi_ll_set_mosi_bitlen(hw, n * 8);
  }
  go();
  finish();
}

static void IRAM_ATTR own_px(const uint16_t *buf, int bytes, bool ramwr) {  // пиксели по DMA, конца не ждём
  spi_dev_t *hw = &GPSPI2;
  const uint8_t *p = (const uint8_t *)buf;
  int n = 0;
  for (int left = bytes; left > 0; n++) {
    const int len = left > 4092 ? 4092 : left;
    desc[n].dw0.size = len;
    desc[n].dw0.length = len;
    desc[n].dw0.suc_eof = 0;
    desc[n].dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
    desc[n].buffer = (void *)p;
    desc[n].next = &desc[n + 1];
    p += len, left -= len;
  }
  desc[n - 1].dw0.suc_eof = 1;
  desc[n - 1].next = nullptr;
  set_shape(SHAPE_PX, ramwr ? 0x002C00 : 0x003C00);  // RAMWR (a new window) / Memory Write Continue
  spi_ll_set_mosi_bitlen(hw, bytes * 8);
  gdma_ll_tx_reset_channel(&GDMA, dma_ch);
  spi_ll_dma_tx_fifo_reset(hw);
  spi_ll_outfifo_empty_clr(hw);
  spi_ll_dma_tx_enable(hw, 1);
  gdma_ll_tx_clear_interrupt_status(&GDMA, dma_ch, GDMA_LL_EVENT_TX_TOTAL_EOF);
  gdma_ll_tx_set_desc_addr(&GDMA, dma_ch, (uint32_t)desc);
  gdma_ll_tx_start(&GDMA, dma_ch);
  go();
}

static void IRAM_ATTR kick() {  // под q_mux: шина свободна — следующая пачка из очереди
  if (fly >= 0 || !q_count) return;
  const int i = q_head;
  const Job &j = jobs[i];
  if (j.win) own_cmd(0x2A, j.caset, 4), own_cmd(0x2B, j.paset, 4);
  fly = i, resends = 0;
  fly_t = halo_trace_on ? trace_now() : 0;
  q_head = (i + 1) % nbufs, q_count--;
  own_px(j.buf, j.bytes, j.win);
}

static void IRAM_ATTR dma_isr(void *) {
  const uint32_t st = gdma_ll_tx_get_interrupt_status(&GDMA, dma_ch, false);
  gdma_ll_tx_clear_interrupt_status(&GDMA, dma_ch, st);
  if (!(st & GDMA_LL_EVENT_TX_TOTAL_EOF)) return;
  bool freed = false;
  portENTER_CRITICAL_ISR(&q_mux);
  if (fly >= 0) {
    finish();  // всё ушло в SPI — дождаться последних байт (~2 мкс) и поднять CS
    if (fly_t) trace_span(TR_DMA, fly_t, jobs[fly].y);
    fly = -1, freed = true;
    kick();
  }
  portEXIT_CRITICAL_ISR(&q_mux);
  if (!freed) return;
  BaseType_t woken = pdFALSE;
  xSemaphoreGiveFromISR(free_sem, &woken);  // вне критической секции
  if (woken) portYIELD_FROM_ISR();
}

// ---------- Сторож очереди ----------
// Пока работает Wi-Fi, DMA иногда не успевает подать байты: SPI досчитывает свои биты и останавливается (usr = 0), а
// у DMA в очереди остаются данные — «всё ушло» (TOTAL_EOF) не наступит никогда, и кадры встали бы навсегда (так и
// было: sys показывал dma busy, spi2 usr 0, fifo полон). Не от скорости шины (на 40 МГц так же) и не от приоритета
// каналов DMA. AmoledBoard в том же случае считает пачку законченной, как только закончил SPI (blit_poll).
//
// Откуда (замер 13 ноября 2026, радио PopkaWatch): приём Wi-Fi пишет пакет во внутреннюю память и на микросекунды
// забирает её у DMA, а FIFO SPI (64 байта) пустеет за 1,6 мкс — SPI шлёт мусор и доходит до конца раньше DMA. Wi-Fi
// подключён, но поток не идёт — 0 сбоев; радио играет, лента листается (шина занята 40 % времени) — 5–10 в секунду.
// Буфер пачки при этом цел (свободным он станет только по «всё ушло»): та же пачка тут же уходит ещё раз, со своим
// окном (указатель записи панели уже ушёл за неё), и очередь идёт дальше. Сбой виден через тик (~1 мс), а не через 3.
// Вслед за проходом (ленты, переходы) повтор приходит задолго до следующего прохода — мусора на экране нет; впереди
// прохода его может показать один проход. Было: пачку бросали и перерисовывали в следующем кадре — каждый сбой был
// полосой мусора на экране и задержкой на 3 мс. Три сбоя одной пачки подряд — как раньше: дальше, а её — в следующем
// кадре
static volatile uint32_t stalls, stall_lost;

static void take_free() {
  while (xSemaphoreTake(free_sem, 1) != pdTRUE) {  // (1 тик — 1 мс)
    int y = -1;
    bool again = false;
    portENTER_CRITICAL(&q_mux);
    if (fly >= 0 && spi_ll_usr_is_done(&GPSPI2) &&
        !(gdma_ll_tx_get_interrupt_status(&GDMA, dma_ch, true) & GDMA_LL_EVENT_TX_TOTAL_EOF)) {
      gdma_ll_tx_stop(&GDMA, dma_ch);
      gdma_ll_tx_reset_channel(&GDMA, dma_ch);
      spi_ll_dma_tx_fifo_reset(&GPSPI2);
      gdma_ll_tx_clear_interrupt_status(&GDMA, dma_ch, 0xFF);
      cs_high();
      if (resends < 2) {  // та же пачка ещё раз — со своим окном
        const Job &j = jobs[fly];
        own_cmd(0x2A, j.caset, 4), own_cmd(0x2B, j.paset, 4);
        resends++, again = true;
        own_px(j.buf, j.bytes, true);
      } else {
        y = jobs[fly].y, fly = -1;
        kick();
      }
    }
    portEXIT_CRITICAL(&q_mux);
    if (!again && y < 0) continue;
    if (++stalls == 1 || stalls % 100 == 0)
      LOG("display: DMA stalled %lu times (SPI ended first): the band sent again (%lu lost)\n", (unsigned long)stalls,
          (unsigned long)stall_lost);
    if (again) continue;
    stall_lost++;
    xSemaphoreGive(free_sem);
    halo_damage(0, y, HALO_W - 1, y + HALO_ROWS - 1);
  }
}

uint16_t *hd_buffer() {
  if (uxSemaphoreGetCount(free_sem) == 0) {
    const uint32_t t0 = trace_now();
    take_free();
    trace_span(TR_BLIT_WAIT, t0);
  } else {
    xSemaphoreTake(free_sem, 0);
  }
  return bufs[next_buf];
}

// Два буфера сразу — следующий и за ним (два отрезка одной пачки рисуют оба ядра): уходят двумя hd_send по порядку
void hd_buffer2(uint16_t **a, uint16_t **b) {
  *a = hd_buffer();
  const uint32_t t0 = trace_now();
  take_free();
  if (trace_now() - t0 >= 5) trace_span(TR_BLIT_WAIT, t0);
  *b = bufs[(next_buf + 1) % nbufs];
}

static bool every_window;  // `lcd146 win`: every band with its own window (no "write continue")

void hd_send(int x0, int y, int w, int rows) {
  const bool cont = !every_window && x0 == last_x && w == last_w && y == last_y;
  const int x1 = x0 + X_OFFSET, x2 = x1 + w - 1, y2 = HALO_H - 1;  // окно — до низа экрана
  const uint8_t win[2][4] = {{(uint8_t)(x1 >> 8), (uint8_t)x1, (uint8_t)(x2 >> 8), (uint8_t)x2},
                             {(uint8_t)(y >> 8), (uint8_t)y, (uint8_t)(y2 >> 8), (uint8_t)y2}};
  last_x = x0, last_w = w, last_y = y + rows;
  Job j = {bufs[next_buf], w * rows * 2, !cont, 0, 0, (uint16_t)y};
  memcpy(&j.caset, win[0], 4);
  memcpy(&j.paset, win[1], 4);
  portENTER_CRITICAL(&q_mux);
  jobs[(q_head + q_count) % nbufs] = j;
  q_count++;
  kick();
  portEXIT_CRITICAL(&q_mux);
  next_buf = (next_buf + 1) % nbufs;
}

void hd_wait_idle() {
  for (int i = 0; i < nbufs; i++) take_free();
  for (int i = 0; i < nbufs; i++) xSemaphoreGive(free_sem);
  last_x = -1;  // первая пачка следующего кадра — всегда с командами окна
}

// The backlight: PWM on GPIO5, 0..255 as the sketch's level. A level of 0 is still the panel on, only dark
static uint8_t bl_level = 255;
static bool bl_on = true;
static void bl_apply() {
  ledcWrite(HALO_PIN_BL, bl_on ? bl_level : 0);
}

void hd_set_brightness(uint8_t level) {  // (between frames)
  bl_level = level;
  bl_apply();
}

void hd_set_power(bool on) {  // 0x28 — the panel goes dark (the picture stays in its memory), 0x29 — seen again
  own_cmd(on ? 0x29 : 0x28, 0, 0);
  bl_on = on;
  bl_apply();
}

int hd_buffers() {
  return nbufs;
}

void hd_regs(char *out, int n) {
  if (dma_ch < 0) return (void)snprintf(out, n, "no dma");
  snprintf(out, n, "gdma ch%d: peri %lu, int raw %02lx ena %02lx, fifo %08lx, link %08lx, state %08lx; spi2 usr %d",
           dma_ch, (unsigned long)GDMA.channel[dma_ch].out.peri_sel.sel,
           (unsigned long)GDMA.channel[dma_ch].out.int_raw.val, (unsigned long)GDMA.channel[dma_ch].out.int_ena.val,
           (unsigned long)GDMA.channel[dma_ch].out.outfifo_status.val, (unsigned long)GDMA.channel[dma_ch].out.link.val,
           (unsigned long)GDMA.channel[dma_ch].out.state.val, (int)GPSPI2.cmd.usr);
  snprintf(out + strlen(out), n - strlen(out), "; stalls %lu (lost %lu)", (unsigned long)stalls,
           (unsigned long)stall_lost);
}

void hd_state(int *f, int *queued, int *free_bufs) {
  *f = fly, *queued = q_count, *free_bufs = free_sem ? (int)uxSemaphoreGetCount(free_sem) : -1;
}

// ---------- Сигнал TE ----------
static DRAM_ATTR volatile uint32_t te_rise, te_period, te_count, te_blank = 616;
static DRAM_ATTR volatile uint32_t te_real;  // the last real TE edge (the stand-in timer never writes it)
static uint32_t te_fakes;
static DRAM_ATTR volatile TaskHandle_t te_waiter;
static portMUX_TYPE te_mux = portMUX_INITIALIZER_UNLOCKED;  // номер сигнала и его время — парой (hd_te_snapshot)

static void IRAM_ATTR te_isr(void *) {
  const uint32_t now = (uint32_t)esp_timer_get_time();
  te_real = now;
  if ((REG_READ(GPIO_IN_REG) >> HALO_PIN_TE) & 1) {  // начало паузы между проходами
    if (halo_trace_on) halo_trace_put(TR_TE, now, 0, 0);
    portENTER_CRITICAL_ISR(&te_mux);
    // Период — только между соседними сигналами: после сна или паузы панели «период» был бы длиной в сон, и движок
    // растянул бы по нему проход (вслед за проходом ждал бы секунды)
    if (te_rise && now - te_rise < 25000) te_period = now - te_rise;
    te_rise = now;
    te_count++;
    portEXIT_CRITICAL_ISR(&te_mux);
    TaskHandle_t w = te_waiter;
    if (w) {
      BaseType_t woken = pdFALSE;
      vTaskNotifyGiveFromISR(w, &woken);
      if (woken) portYIELD_FROM_ISR();
    }
  } else {  // начало прохода по строкам
    if (now - te_rise < 2000) te_blank = now - te_rise;
    if (halo_trace_on) halo_trace_put(TR_SCAN, now, 0, 0);
  }
}

// No TE for 100 ms (the panel was set up without it, or the line is not wired as the wiki says): a 60 Hz stand-in, so
// the engine paces its frames as it would by the panel. Without TE a frame can show a tear, nothing worse
static void te_stand_in(void *) {
  const uint32_t now = (uint32_t)esp_timer_get_time();
  if (now - te_real < 100000 || !halo_display_is_on()) return;
  if (!te_fakes++) LOG("display: no TE from the panel: a 60 Hz timer stands in for it\n");
  portENTER_CRITICAL(&te_mux);
  if (te_rise && now - te_rise < 25000) te_period = now - te_rise;
  te_rise = now;
  te_count++;
  portEXIT_CRITICAL(&te_mux);
  TaskHandle_t w = te_waiter;
  if (w) xTaskNotifyGive(w);
}

// Ждущий записан до проверки счётчика: сигнал, пришедший между проверкой и сном, не теряется
bool hd_wait_te(uint32_t count, uint32_t timeout_ms) {
  te_waiter = xTaskGetCurrentTaskHandle();
  ulTaskNotifyTake(pdTRUE, 0);  // старые уведомления не считаются — смотрим на счётчик
  bool ok = true;
  while (ok && (int32_t)(te_count - count) < 0) ok = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(timeout_ms)) > 0;
  te_waiter = nullptr;
  return ok;
}

void hd_te_snapshot(uint32_t *count, uint32_t *rise) {
  portENTER_CRITICAL(&te_mux);
  *count = te_count, *rise = te_rise;
  portEXIT_CRITICAL(&te_mux);
}

uint32_t hd_te_count() {
  return te_count;
}
uint32_t hd_te_period() {
  return (uint32_t)esp_timer_get_time() - te_rise < 100000 ? te_period : 0;
}
uint32_t hd_te_rise() {
  return te_rise;
}
uint32_t hd_te_blank() {
  return te_blank;
}

// ---------- Запуск ----------
static void IRAM_ATTR cb_cs_low(spi_transaction_t *) {
  cs_low();
}
static void IRAM_ATTR cb_cs_high(spi_transaction_t *) {
  cs_high();
}

static spi_device_handle_t add_dev(uint32_t hz) {
  spi_device_interface_config_t c = {};
  c.command_bits = 8;
  c.address_bits = 24;
  c.mode = 0;
  c.clock_source = SPI_CLK_SRC_DEFAULT;
  c.clock_speed_hz = hz;
  c.spics_io_num = -1;  // CS ведём сами
  c.flags = SPI_DEVICE_HALFDUPLEX;
  c.queue_size = 1;
  c.pre_cb = cb_cs_low;
  c.post_cb = cb_cs_high;
  spi_device_handle_t h = nullptr;
  spi_bus_add_device(SPI2_HOST, &c, &h);
  return h;
}

// Передача через драйвер ESP-IDF (только при запуске); shape ≥ 0 — запомнить её регистры
static void idf_tx(spi_device_handle_t d, uint8_t cmd, const void *data, int bytes, bool quad, int shape = -1) {
  spi_transaction_t t = {};
  t.cmd = quad ? 0x32 : 0x02;
  t.addr = quad ? (uint32_t)(cmd ? cmd : 0x3C) << 8 : (uint32_t)cmd << 8;  // pixels: RAMWR (0x2C) or continue
  t.flags = quad ? SPI_TRANS_MODE_QIO : 0;
  if (bytes && bytes <= 4 && !quad) {
    t.flags |= SPI_TRANS_USE_TXDATA;
    memcpy(t.tx_data, data, bytes);
  } else {
    t.tx_buffer = bytes ? data : nullptr;  // без данных — только nullptr, иначе драйвер отказывает (и assert)
  }
  t.length = bytes * 8;
  spi_device_polling_start(d, &t, portMAX_DELAY);
  if (shape >= 0) {
    spi_dev_t *hw = &GPSPI2;
    shapes[shape] = {hw->ctrl.val, hw->user.val, hw->user1.val, hw->user2.val, hw->misc.val};
  }
  spi_device_polling_end(d, portMAX_DELAY);
}

static void panel_cmd(uint8_t cmd, int data = -1) {
  const uint8_t d = data;
  idf_tx(dev_init, cmd, &d, data >= 0 ? 1 : 0, false);
}

static void panel_cmd3(uint8_t cmd, uint8_t a, uint8_t b, uint8_t c) {
  const uint8_t d[3] = {a, b, c};
  idf_tx(dev_init, cmd, d, 3, false);
}

// The SPD2010's start-up: Espressif's esp_lcd_spd2010 (vendor_specific_init_default, Apache-2.0), packed as
// [command] [data bytes | 0x80 when a delay follows] [data…] [delay ms]. 0xFF 0x20 0x10 N picks the command page N
static const uint8_t SPD2010_INIT[] = {
    0xFF, 3, 0x20, 0x10, 0x10,
    0x0C, 1, 0x11,
    0x10, 1, 0x02,
    0x11, 1, 0x11,
    0x15, 1, 0x42,
    0x16, 1, 0x11,
    0x1A, 1, 0x02,
    0x1B, 1, 0x11,
    0x61, 1, 0x80,
    0x62, 1, 0x80,
    0x54, 1, 0x44,
    0x58, 1, 0x88,
    0x5C, 1, 0xCC,
    0xFF, 3, 0x20, 0x10, 0x10,
    0x20, 1, 0x80,
    0x21, 1, 0x81,
    0x22, 1, 0x31,
    0x23, 1, 0x20,
    0x24, 1, 0x11,
    0x25, 1, 0x11,
    0x26, 1, 0x12,
    0x27, 1, 0x12,
    0x30, 1, 0x80,
    0x31, 1, 0x81,
    0x32, 1, 0x31,
    0x33, 1, 0x20,
    0x34, 1, 0x11,
    0x35, 1, 0x11,
    0x36, 1, 0x12,
    0x37, 1, 0x12,
    0xFF, 3, 0x20, 0x10, 0x10,
    0x41, 1, 0x11,
    0x42, 1, 0x22,
    0x43, 1, 0x33,
    0x49, 1, 0x11,
    0x4A, 1, 0x22,
    0x4B, 1, 0x33,
    0xFF, 3, 0x20, 0x10, 0x15,
    0x00, 1, 0x00,
    0x01, 1, 0x00,
    0x02, 1, 0x00,
    0x03, 1, 0x00,
    0x04, 1, 0x10,
    0x05, 1, 0x0C,
    0x06, 1, 0x23,
    0x07, 1, 0x22,
    0x08, 1, 0x21,
    0x09, 1, 0x20,
    0x0A, 1, 0x33,
    0x0B, 1, 0x32,
    0x0C, 1, 0x34,
    0x0D, 1, 0x35,
    0x0E, 1, 0x01,
    0x0F, 1, 0x01,
    0x20, 1, 0x00,
    0x21, 1, 0x00,
    0x22, 1, 0x00,
    0x23, 1, 0x00,
    0x24, 1, 0x0C,
    0x25, 1, 0x10,
    0x26, 1, 0x20,
    0x27, 1, 0x21,
    0x28, 1, 0x22,
    0x29, 1, 0x23,
    0x2A, 1, 0x33,
    0x2B, 1, 0x32,
    0x2C, 1, 0x34,
    0x2D, 1, 0x35,
    0x2E, 1, 0x01,
    0x2F, 1, 0x01,
    0xFF, 3, 0x20, 0x10, 0x16,
    0x00, 1, 0x00,
    0x01, 1, 0x00,
    0x02, 1, 0x00,
    0x03, 1, 0x00,
    0x04, 1, 0x08,
    0x05, 1, 0x04,
    0x06, 1, 0x19,
    0x07, 1, 0x18,
    0x08, 1, 0x17,
    0x09, 1, 0x16,
    0x0A, 1, 0x33,
    0x0B, 1, 0x32,
    0x0C, 1, 0x34,
    0x0D, 1, 0x35,
    0x0E, 1, 0x01,
    0x0F, 1, 0x01,
    0x20, 1, 0x00,
    0x21, 1, 0x00,
    0x22, 1, 0x00,
    0x23, 1, 0x00,
    0x24, 1, 0x04,
    0x25, 1, 0x08,
    0x26, 1, 0x16,
    0x27, 1, 0x17,
    0x28, 1, 0x18,
    0x29, 1, 0x19,
    0x2A, 1, 0x33,
    0x2B, 1, 0x32,
    0x2C, 1, 0x34,
    0x2D, 1, 0x35,
    0x2E, 1, 0x01,
    0x2F, 1, 0x01,
    0xFF, 3, 0x20, 0x10, 0x12,
    0x00, 1, 0x99,
    0x2A, 1, 0x28,
    0x2B, 1, 0x0F,
    0x2C, 1, 0x16,
    0x2D, 1, 0x28,
    0x2E, 1, 0x0F,
    0xFF, 3, 0x20, 0x10, 0xA0,
    0x08, 1, 0xDC,
    0xFF, 3, 0x20, 0x10, 0x45,
    0x01, 1, 0x9C,
    0x03, 1, 0x9C,
    0xFF, 3, 0x20, 0x10, 0x42,
    0x05, 1, 0x2C,
    0xFF, 3, 0x20, 0x10, 0x11,
    0x50, 1, 0x01,
    0xFF, 3, 0x20, 0x10, 0x00,
    0x2A, 4, 0x00, 0x00, 0x01, 0x9B,
    0x2B, 4, 0x00, 0x00, 0x01, 0x9B,
    0xFF, 3, 0x20, 0x10, 0x40,
    0x86, 1, 0x00,
    0xFF, 3, 0x20, 0x10, 0x00,
    0xFF, 3, 0x20, 0x10, 0x12,
    0x0D, 1, 0x66,
    0xFF, 3, 0x20, 0x10, 0x17,
    0x39, 1, 0x3C,
    0xFF, 3, 0x20, 0x10, 0x31,
    0x38, 1, 0x03,
    0x39, 1, 0xF0,
    0x36, 1, 0x03,
    0x37, 1, 0xE8,
    0x34, 1, 0x03,
    0x35, 1, 0xCF,
    0x32, 1, 0x03,
    0x33, 1, 0xBA,
    0x30, 1, 0x03,
    0x31, 1, 0xA2,
    0x2E, 1, 0x03,
    0x2F, 1, 0x95,
    0x2C, 1, 0x03,
    0x2D, 1, 0x7E,
    0x2A, 1, 0x03,
    0x2B, 1, 0x62,
    0x28, 1, 0x03,
    0x29, 1, 0x44,
    0x26, 1, 0x02,
    0x27, 1, 0xFC,
    0x24, 1, 0x02,
    0x25, 1, 0xD0,
    0x22, 1, 0x02,
    0x23, 1, 0x98,
    0x20, 1, 0x02,
    0x21, 1, 0x6F,
    0x1E, 1, 0x02,
    0x1F, 1, 0x32,
    0x1C, 1, 0x01,
    0x1D, 1, 0xF6,
    0x1A, 1, 0x01,
    0x1B, 1, 0xB8,
    0x18, 1, 0x01,
    0x19, 1, 0x6E,
    0x16, 1, 0x01,
    0x17, 1, 0x41,
    0x14, 1, 0x00,
    0x15, 1, 0xFD,
    0x12, 1, 0x00,
    0x13, 1, 0xCF,
    0x10, 1, 0x00,
    0x11, 1, 0x98,
    0x0E, 1, 0x00,
    0x0F, 1, 0x89,
    0x0C, 1, 0x00,
    0x0D, 1, 0x79,
    0x0A, 1, 0x00,
    0x0B, 1, 0x67,
    0x08, 1, 0x00,
    0x09, 1, 0x55,
    0x06, 1, 0x00,
    0x07, 1, 0x3F,
    0x04, 1, 0x00,
    0x05, 1, 0x28,
    0x02, 1, 0x00,
    0x03, 1, 0x0E,
    0xFF, 3, 0x20, 0x10, 0x00,
    0xFF, 3, 0x20, 0x10, 0x32,
    0x38, 1, 0x03,
    0x39, 1, 0xF0,
    0x36, 1, 0x03,
    0x37, 1, 0xE8,
    0x34, 1, 0x03,
    0x35, 1, 0xCF,
    0x32, 1, 0x03,
    0x33, 1, 0xBA,
    0x30, 1, 0x03,
    0x31, 1, 0xA2,
    0x2E, 1, 0x03,
    0x2F, 1, 0x95,
    0x2C, 1, 0x03,
    0x2D, 1, 0x7E,
    0x2A, 1, 0x03,
    0x2B, 1, 0x62,
    0x28, 1, 0x03,
    0x29, 1, 0x44,
    0x26, 1, 0x02,
    0x27, 1, 0xFC,
    0x24, 1, 0x02,
    0x25, 1, 0xD0,
    0x22, 1, 0x02,
    0x23, 1, 0x98,
    0x20, 1, 0x02,
    0x21, 1, 0x6F,
    0x1E, 1, 0x02,
    0x1F, 1, 0x32,
    0x1C, 1, 0x01,
    0x1D, 1, 0xF6,
    0x1A, 1, 0x01,
    0x1B, 1, 0xB8,
    0x18, 1, 0x01,
    0x19, 1, 0x6E,
    0x16, 1, 0x01,
    0x17, 1, 0x41,
    0x14, 1, 0x00,
    0x15, 1, 0xFD,
    0x12, 1, 0x00,
    0x13, 1, 0xCF,
    0x10, 1, 0x00,
    0x11, 1, 0x98,
    0x0E, 1, 0x00,
    0x0F, 1, 0x89,
    0x0C, 1, 0x00,
    0x0D, 1, 0x79,
    0x0A, 1, 0x00,
    0x0B, 1, 0x67,
    0x08, 1, 0x00,
    0x09, 1, 0x55,
    0x06, 1, 0x00,
    0x07, 1, 0x3F,
    0x04, 1, 0x00,
    0x05, 1, 0x28,
    0x02, 1, 0x00,
    0x03, 1, 0x0E,
    0xFF, 3, 0x20, 0x10, 0x00,
    0xFF, 3, 0x20, 0x10, 0x11,
    0x60, 1, 0x01,
    0x65, 1, 0x03,
    0x66, 1, 0x38,
    0x67, 1, 0x04,
    0x68, 1, 0x34,
    0x69, 1, 0x03,
    0x61, 1, 0x03,
    0x62, 1, 0x38,
    0x63, 1, 0x04,
    0x64, 1, 0x34,
    0x0A, 1, 0x11,
    0x0B, 1, 0x20,
    0x0C, 1, 0x20,
    0x55, 1, 0x06,
    0xFF, 3, 0x20, 0x10, 0x42,
    0x05, 1, 0x3D,
    0x06, 1, 0x03,
    0xFF, 3, 0x20, 0x10, 0x00,
    0xFF, 3, 0x20, 0x10, 0x12,
    0x1F, 1, 0xDC,
    0xFF, 3, 0x20, 0x10, 0x17,
    0x11, 1, 0xAA,
    0x16, 1, 0x12,
    0x0B, 1, 0xC3,
    0x10, 1, 0x0E,
    0x14, 1, 0xAA,
    0x18, 1, 0xA0,
    0x1A, 1, 0x80,
    0x1F, 1, 0x80,
    0xFF, 3, 0x20, 0x10, 0x11,
    0x30, 1, 0xEE,
    0xFF, 3, 0x20, 0x10, 0x12,
    0x15, 1, 0x0F,
    0xFF, 3, 0x20, 0x10, 0x2D,
    0x01, 1, 0x3E,
    0xFF, 3, 0x20, 0x10, 0x40,
    0x83, 1, 0xC4,
    0xFF, 3, 0x20, 0x10, 0x12,
    0x00, 1, 0xCC,
    0x36, 1, 0xA0,
    0x2A, 1, 0x2D,
    0x2B, 1, 0x1E,
    0x2C, 1, 0x26,
    0x2D, 1, 0x2D,
    0x2E, 1, 0x1E,
    0x1F, 1, 0xE6,
    0xFF, 3, 0x20, 0x10, 0xA0,
    0x08, 1, 0xE6,
    0xFF, 3, 0x20, 0x10, 0x12,
    0x10, 1, 0x0F,
    0xFF, 3, 0x20, 0x10, 0x18,
    0x01, 1, 0x01,
    0x00, 1, 0x1E,
    0xFF, 3, 0x20, 0x10, 0x43,
    0x03, 1, 0x04,
    0xFF, 3, 0x20, 0x10, 0x18,
    0x3A, 1, 0x01,
    0xFF, 3, 0x20, 0x10, 0x50,
    0x05, 1, 0x08,
    0xFF, 3, 0x20, 0x10, 0x00,
    0xFF, 3, 0x20, 0x10, 0x50,
    0x00, 1, 0xA6,
    0x01, 1, 0xA6,
    0xFF, 3, 0x20, 0x10, 0x00,
    0xFF, 3, 0x20, 0x10, 0x50,
    0x08, 1, 0x55,
    0xFF, 3, 0x20, 0x10, 0x00,
    0xFF, 3, 0x20, 0x10, 0x10,
    0x0B, 1, 0x43,
    0x0C, 1, 0x12,
    0x10, 1, 0x01,
    0x11, 1, 0x12,
    0x15, 1, 0x00,
    0x16, 1, 0x00,
    0x1A, 1, 0x00,
    0x1B, 1, 0x00,
    0x61, 1, 0x00,
    0x62, 1, 0x00,
    0x51, 1, 0x11,
    0x55, 1, 0x55,
    0x58, 1, 0x00,
    0x5C, 1, 0x00,
    0xFF, 3, 0x20, 0x10, 0x10,
    0x20, 1, 0x81,
    0x21, 1, 0x82,
    0x22, 1, 0x72,
    0x30, 1, 0x00,
    0x31, 1, 0x00,
    0x32, 1, 0x00,
    0xFF, 3, 0x20, 0x10, 0x10,
    0x44, 1, 0x44,
    0x45, 1, 0x55,
    0x46, 1, 0x66,
    0x47, 1, 0x77,
    0x49, 1, 0x00,
    0x4A, 1, 0x00,
    0x4B, 1, 0x00,
    0xFF, 3, 0x20, 0x10, 0x17,
    0x37, 1, 0x00,
    0xFF, 3, 0x20, 0x10, 0x15,
    0x04, 1, 0x08,
    0x05, 1, 0x04,
    0x06, 1, 0x1C,
    0x07, 1, 0x1A,
    0x08, 1, 0x18,
    0x09, 1, 0x16,
    0x24, 1, 0x05,
    0x25, 1, 0x09,
    0x26, 1, 0x17,
    0x27, 1, 0x19,
    0x28, 1, 0x1B,
    0x29, 1, 0x1D,
    0xFF, 3, 0x20, 0x10, 0x16,
    0x04, 1, 0x09,
    0x05, 1, 0x05,
    0x06, 1, 0x1D,
    0x07, 1, 0x1B,
    0x08, 1, 0x19,
    0x09, 1, 0x17,
    0x24, 1, 0x04,
    0x25, 1, 0x08,
    0x26, 1, 0x16,
    0x27, 1, 0x18,
    0x28, 1, 0x1A,
    0x29, 1, 0x1C,
    0xFF, 3, 0x20, 0x10, 0x18,
    0x1F, 1, 0x02,
    0xFF, 3, 0x20, 0x10, 0x11,
    0x15, 1, 0x99,
    0x16, 1, 0x99,
    0x1C, 1, 0x88,
    0x1D, 1, 0x88,
    0x1E, 1, 0x88,
    0x13, 1, 0xF0,
    0x14, 1, 0x34,
    0xFF, 3, 0x20, 0x10, 0x12,
    0x12, 1, 0x89,
    0x06, 1, 0x06,
    0x18, 1, 0x00,
    0xFF, 3, 0x20, 0x10, 0x11,
    0x0A, 1, 0x00,
    0x0B, 1, 0xF0,
    0x0C, 1, 0xF0,
    0x6A, 1, 0x10,
    0xFF, 3, 0x20, 0x10, 0x00,
    0xFF, 3, 0x20, 0x10, 0x11,
    0x08, 1, 0x70,
    0x09, 1, 0x00,
    0xFF, 3, 0x20, 0x10, 0x00,
    0x35, 1, 0x00,
    0xFF, 3, 0x20, 0x10, 0x12,
    0x21, 1, 0x70,
    0xFF, 3, 0x20, 0x10, 0x2D,
    0x02, 1, 0x00,
    0xFF, 3, 0x20, 0x10, 0x00,
    0x11, 128, 120,
};

bool hd_begin(uint32_t hz, int buffers, uint8_t brightness) {
  hz = min<uint32_t>(hz, HALO_LCD146_SPI_HZ);
  // Падение во сне оставляет выводы тача и датчика движения «будить по уровню» с включённым прерыванием — перезагрузка
  // это сохраняет, и первое же прерывание (здесь ставится их служба) зацикливалось: второе падение подряд и безопасный
  // режим с чёрным экраном (halo_power.cpp). Сначала — сбросить
  for (int p : {HALO_PIN_TP_INT, HALO_PIN_BOOT})
    gpio_wakeup_disable((gpio_num_t)p), gpio_intr_disable((gpio_num_t)p);
  gpio_set_direction((gpio_num_t)HALO_PIN_CS, GPIO_MODE_OUTPUT);
  gpio_set_level((gpio_num_t)HALO_PIN_CS, 1);
  ledcAttach(HALO_PIN_BL, 20000, 8);  // the backlight off until the first black frame is on the panel
  ledcWrite(HALO_PIN_BL, 0);
  if (!hx_begin()) LOG("display: TCA9554 expander NOT FOUND (0x%02X): the panel stays in reset\n", HALO_EXIO_ADDR);

  spi_bus_config_t bus = {};
  bus.mosi_io_num = HALO_PIN_SD0;
  bus.miso_io_num = HALO_PIN_SD1;
  bus.quadwp_io_num = HALO_PIN_SD2;
  bus.quadhd_io_num = HALO_PIN_SD3;
  bus.sclk_io_num = HALO_PIN_SCLK;
  bus.data4_io_num = bus.data5_io_num = bus.data6_io_num = bus.data7_io_num = -1;
  bus.max_transfer_sz = MAX_PX * 2;
  bus.flags = SPICOMMON_BUSFLAG_MASTER | SPICOMMON_BUSFLAG_GPIO_PINS | SPICOMMON_BUSFLAG_QUAD;
  hc_stage(1);
  if (spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO) != ESP_OK) {
    LOG("display: SPI bus init failed\n");
    return false;
  }
  dev_init = add_dev(40000000);  // the start-up at a calm clock
  dev_fast = add_dev(hz);
  if (!dev_init || !dev_fast) return false;

  hc_stage(2);
  // Reset (the expander's EXIO2: low 10 ms, then 120 ms before the first command), then the SPD2010's own sequence
  hx_set(HALO_EXIO_LCD_RST, false);
  delay(10);
  hx_set(HALO_EXIO_LCD_RST, true);
  delay(120);
  panel_cmd3(0xFF, 0x20, 0x10, 0x00);  // the user command page
  panel_cmd(0x36, 0x00);  // MADCTL: no turn, RGB
  panel_cmd(0x3A, 0x55);  // 16 bits a pixel
  for (int i = 0; i < (int)sizeof(SPD2010_INIT);) {
    const uint8_t cmd = SPD2010_INIT[i], n = SPD2010_INIT[i + 1] & 0x7F;
    const bool wait = SPD2010_INIT[i + 1] & 0x80;
    idf_tx(dev_init, cmd, SPD2010_INIT + i + 2, n, false);
    i += 2 + n;
    if (wait) delay(SPD2010_INIT[i++]);
  }
  panel_cmd3(0xFF, 0x20, 0x10, 0x00);  // (the sequence ends on the user page: once more, to be sure)

  // Буферы и первая передача пикселей через драйвер — чёрный экран и заодно регистры видов передачи
  nbufs = constrain(buffers, 2, MAX_BUFS);
  for (int i = 0; i < nbufs; i++) {
    bufs[i] = (uint16_t *)heap_caps_aligned_alloc(16, MAX_PX * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!bufs[i]) {
      LOG("display: no DMA memory\n");
      return false;
    }
    memset(bufs[i], 0, MAX_PX * 2);
  }
  const uint8_t caset[4] = {0, X_OFFSET, (uint8_t)((X_OFFSET + HALO_W - 1) >> 8), (uint8_t)(X_OFFSET + HALO_W - 1)};
  const uint8_t paset[4] = {0, 0, (uint8_t)((HALO_H - 1) >> 8), (uint8_t)(HALO_H - 1)};
  idf_tx(dev_fast, 0x2A, caset, 4, false, SHAPE_CMD4);
  idf_tx(dev_fast, 0x2B, paset, 4, false);
  idf_tx(dev_fast, 0x2C, nullptr, 0, false, SHAPE_CMD0);
  for (int y = 0; y < HALO_H; y += HALO_ROWS)
    idf_tx(dev_fast, y ? 0 : 0x2C, bufs[0], min(HALO_ROWS, HALO_H - y) * HALO_W * 2, true, SHAPE_PX);

  hc_stage(3);
  // Канал GDMA, который драйвер подключил к SPI2, и своё прерывание «всё ушло»
  for (int ch = 0; ch < SOC_GDMA_PAIRS_PER_GROUP; ch++)
    if (GDMA.channel[ch].out.peri_sel.sel == SOC_GDMA_TRIG_PERIPH_SPI2) dma_ch = ch;
  if (dma_ch < 0 || esp_intr_alloc(ETS_DMA_OUT_CH0_INTR_SOURCE + dma_ch, ESP_INTR_FLAG_IRAM, dma_isr, nullptr,
                                   &dma_intr) != ESP_OK) {
    LOG("display: no DMA interrupt\n");
    return false;
  }
  gdma_ll_tx_enable_interrupt(&GDMA, dma_ch, GDMA_LL_EVENT_TX_TOTAL_EOF, true);
  free_sem = xSemaphoreCreateCounting(nbufs, nbufs);
  spi_device_acquire_bus(dev_fast, portMAX_DELAY);  // шина наша навсегда: драйвер её больше не трогает

  own_cmd(0x35, 0x00, 1);  // TE on (the sequence turns it on too)
  own_cmd(0x29, 0, 0);     // Display On — black already
  delay(20);
  hd_set_brightness(brightness);  // the backlight

  gpio_config_t te = {};
  te.pin_bit_mask = 1ull << HALO_PIN_TE;
  te.mode = GPIO_MODE_INPUT;
  te.intr_type = GPIO_INTR_ANYEDGE;
  gpio_config(&te);
  gpio_install_isr_service(ESP_INTR_FLAG_IRAM);  // уже стоит — не страшно
  gpio_isr_handler_add((gpio_num_t)HALO_PIN_TE, te_isr, nullptr);
  esp_timer_create_args_t ta = {};
  ta.callback = te_stand_in;
  ta.name = "te_stand_in";
  esp_timer_handle_t tt = nullptr;
  te_real = (uint32_t)esp_timer_get_time();
  if (esp_timer_create(&ta, &tt) == ESP_OK) esp_timer_start_periodic(tt, 16667);
  halo_command("lcd146", [](const char *a) {  // bring-up: lcd146 win — a window with every band; lcd146 cont — not
    if (strstr(a, "win")) every_window = true;
    else if (strstr(a, "cont")) every_window = false;
    LOG("lcd146: %s; TE %lu (real edges %s), stand-ins %lu\n", every_window ? "a window with every band" : "write continue",
        (unsigned long)te_count, (uint32_t)esp_timer_get_time() - te_real < 100000 ? "coming" : "none", (unsigned long)te_fakes);
    halo_damage_all();
  });
  LOG("display: SPD2010 ok, bus %lu MHz, %d DMA buffers, DMA channel %d\n", (unsigned long)(hz / 1000000), nbufs,
      dma_ch);
  return true;
}

#endif  // HALO_BOARD_LCD146
