// Sound on the ESP32-S3-Touch-LCD-1.46: the speaker through a PCM5101 DAC (I2S only — no I2C, no MCLK: it makes its
// own clock from BCK), the microphone an I2S MEMS one (MSM261) on a bus of its own.
//
// Speaker: I2S0, ESP32 the master — BCK 48, LRCK 38, DIN 47; 16 bits, stereo (the same sample in both slots). The DAC
// has no volume register: the volume scales the samples (a square law, as the ear hears it). The amplifier after it
// has no enable pin.
// Microphone: I2S1, its own clocks — SCK 15, WS 2, SD 39 (Waveshare's MIC_MSM: 16 bits, stereo). The microphone answers
// in one slot (its L/R pin); which one is found by the louder slot.
//
// As on the round watch (ports/s3_amoled175/halo_audio.cpp): the sketch gives the sound — the audio task (core 0)
// calls fill(buf, n), n mono samples; fewer than n — silence after them. The microphone's samples go into a ring in
// PSRAM, halo_mic_read takes them from there.
#include <sdkconfig.h>
#if defined(HALO_BOARD_LCD146)  // this board's port: other boards build their own
#include "halo_lcd146.h"

#include <driver/i2s_std.h>
#include <esp_heap_caps.h>

#define FRAMES 256
#define MIC_RING 16384  // samples (32 KB of PSRAM): ~1 s at 16 000 Hz; a power of two
static i2s_chan_handle_t tx, rx;
static HaloAudioFill fill_cb;
static int rate, mic_rate;
static volatile int volume = 60;
static volatile bool mic_want;
static bool mic_run;
static int16_t *ring;
static volatile uint32_t ring_head;
static uint32_t ring_tail, mic_lost;
static volatile float mic_level = -90, mic_level1 = -90, mic_level2 = -90;
static int mic_slot = -1;  // the slot the microphone answers in (-1 — not known yet)

static float level_db(float sum_sq, int n) {
  return sum_sq > 0 && n ? fmaxf(-90, 10 * log10f(sum_sq / n) - 90.309f) : -90;  // 90.309 = 20·lg 32768
}

static void mic_pull() {
  static int16_t st[FRAMES * 2];
  for (;;) {
    size_t got = 0;
    i2s_channel_read(rx, st, sizeof(st), &got, 0);
    const int n = got / 4;  // frames: a left and a right sample
    if (n <= 0) return;
    float s1 = 0, s2 = 0;
    for (int i = 0; i < n; i++) s1 += (float)st[2 * i] * st[2 * i], s2 += (float)st[2 * i + 1] * st[2 * i + 1];
    if (mic_slot < 0 && (s1 > 0 || s2 > 0)) mic_slot = s2 > s1 ? 1 : 0, LOG("mic: answers in the %s slot\n", mic_slot ? "right" : "left");
    const int slot = mic_slot < 0 ? 0 : mic_slot;
    const uint32_t h = ring_head;
    for (int i = 0; i < n; i++) ring[(h + i) & (MIC_RING - 1)] = st[2 * i + slot];
    mic_level1 = level_db(s1, n), mic_level2 = level_db(s2, n), mic_level = slot ? mic_level2 : mic_level1;
    __atomic_store_n(&ring_head, h + n, __ATOMIC_RELEASE);
    if (n < FRAMES) return;
  }
}

static void audio_task(void *) {
  static int16_t mono[FRAMES], st[FRAMES * 2];
  for (;;) {
    if (rx && mic_want != mic_run) {
      mic_run = mic_want;
      if (mic_run) i2s_channel_enable(rx);
      else i2s_channel_disable(rx);
    }
    if (mic_run) mic_pull();
    const int n = tx && fill_cb ? fill_cb(mono, FRAMES) : 0;
    if (n <= 0) {  // quiet: the DMA sends zeros by itself (auto_clear)
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }
    const int g = volume * volume;  // 0..10000: a square law
    for (int i = 0; i < FRAMES; i++) st[2 * i] = st[2 * i + 1] = i < n ? (int16_t)(mono[i] * g / 10000) : 0;
    size_t w = 0;
    i2s_channel_write(tx, st, sizeof(st), &w, pdMS_TO_TICKS(200));
  }
}

static TaskHandle_t task;
static void task_start() {
  if (!task) xTaskCreatePinnedToCore(audio_task, "halo_audio", 3072, nullptr, 5, &task, 0);
}

bool halo_audio_begin(HaloAudioFill fill, int sample_rate) {
  if (tx) {
    fill_cb = fill;
    if (sample_rate != rate) LOG("audio: already running at %d Hz, not %d\n", rate, sample_rate);
    return true;
  }
  i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  cc.dma_desc_num = 6, cc.dma_frame_num = FRAMES, cc.auto_clear = true;
  i2s_chan_handle_t t = nullptr;
  if (i2s_new_channel(&cc, &t, nullptr) != ESP_OK) return LOG("audio: I2S FAILED\n"), false;
  i2s_std_config_t sc = {};
  sc.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG((uint32_t)sample_rate);
  sc.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
  sc.gpio_cfg.mclk = I2S_GPIO_UNUSED, sc.gpio_cfg.bclk = (gpio_num_t)HALO_PIN_BCLK;
  sc.gpio_cfg.ws = (gpio_num_t)HALO_PIN_LRCK, sc.gpio_cfg.dout = (gpio_num_t)HALO_PIN_DOUT;
  sc.gpio_cfg.din = I2S_GPIO_UNUSED;
  if (i2s_channel_init_std_mode(t, &sc) != ESP_OK || i2s_channel_enable(t) != ESP_OK) {
    i2s_del_channel(t);
    return LOG("audio: I2S FAILED\n"), false;
  }
  rate = sample_rate, fill_cb = fill, tx = t;
  task_start();
  LOG("audio: PCM5101, %d Hz\n", rate);
  return true;
}

void halo_audio_volume(int v) {
  volume = constrain(v, 0, 100);
}

int halo_audio_get_volume() {
  return volume;
}

// ---------- The microphone ----------
int halo_mic_begin(int sample_rate) {
  if (mic_want) return mic_rate;
  if (!ring) ring = (int16_t *)heap_caps_malloc(MIC_RING * 2, MALLOC_CAP_SPIRAM);
  if (!ring) return LOG("mic: no PSRAM for the ring\n"), 0;
  if (!rx) {
    i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
    cc.dma_desc_num = 6, cc.dma_frame_num = FRAMES;
    i2s_chan_handle_t r = nullptr;
    if (i2s_new_channel(&cc, nullptr, &r) != ESP_OK) return LOG("mic: I2S FAILED\n"), 0;
    i2s_std_config_t sc = {};
    sc.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG((uint32_t)sample_rate);
    sc.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
    sc.gpio_cfg.mclk = I2S_GPIO_UNUSED, sc.gpio_cfg.bclk = (gpio_num_t)HALO_PIN_MIC_SCK;
    sc.gpio_cfg.ws = (gpio_num_t)HALO_PIN_MIC_WS, sc.gpio_cfg.dout = I2S_GPIO_UNUSED;
    sc.gpio_cfg.din = (gpio_num_t)HALO_PIN_MIC_SD;
    if (i2s_channel_init_std_mode(r, &sc) != ESP_OK) {
      i2s_del_channel(r);
      return LOG("mic: I2S FAILED\n"), 0;
    }
    rx = r, mic_rate = sample_rate;
  } else if (sample_rate != mic_rate) {
    LOG("mic: already set up at %d Hz, not %d\n", mic_rate, sample_rate);
  }
  ring_tail = __atomic_load_n(&ring_head, __ATOMIC_ACQUIRE), mic_lost = 0;
  mic_level = mic_level1 = mic_level2 = -90;
  mic_want = true;  // the audio task turns it on in its next round
  task_start();
  LOG("mic: on, %d Hz\n", mic_rate);
  return mic_rate;
}

int halo_mic_read(int16_t *mono, int n) {
  if (!mic_want || n <= 0) return 0;
  const uint32_t h = __atomic_load_n(&ring_head, __ATOMIC_ACQUIRE);
  if (h - ring_tail > MIC_RING - MIC_RING / 4) {  // nearly a lap behind: skip the oldest
    const uint32_t t = h - (MIC_RING - MIC_RING / 4);
    mic_lost += t - ring_tail, ring_tail = t;
  }
  const int k = (int)min((uint32_t)n, h - ring_tail);
  for (int i = 0; i < k; i++) mono[i] = ring[(ring_tail + i) & (MIC_RING - 1)];
  ring_tail += k;
  return k;
}

float halo_mic_db() {
  return mic_want ? mic_level : -90;
}

void halo_mic_db2(float &mic1, float &mic2) {
  mic1 = mic_want ? mic_level1 : -90, mic2 = mic_want ? mic_level2 : -90;
}

void halo_mic_end() {
  if (!mic_want) return;
  mic_want = false;
  if (mic_lost) LOG("mic: %u samples skipped (read too late)\n", (unsigned)mic_lost);
  LOG("mic: off\n");
}

#endif  // HALO_BOARD_LCD146
