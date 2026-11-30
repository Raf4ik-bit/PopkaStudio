// The ESP32-S3-Touch-LCD-1.46: the battery, the PWR button, the header's free GPIOs and sleep. The motion sensor is
// in halo_lcd146_imu.cpp, the clock chip in halo_lcd146_rtc.cpp, sound in halo_lcd146_audio.cpp.
//
// Battery: no power chip — its voltage through a 1:3 divider on GPIO8 (ADC1), as Waveshare's BAT_Driver reads it, and
// a charger with no line to the ESP32: whether USB is in is not known, so from 4.1 V (no cell, the charger's output reads ~4.15 V
// alone) the battery counts as absent and the board as on USB. The percent is a Li-ion curve of the voltage.
// PWR button (GPIO6, low when pressed): read every 20 ms; a click on release, a long press after 1.5 s. The board
// keeps itself powered from the battery by GPIO7 (high from the start; low — off, the command "poweroff").
// Free GPIOs on the headers: 43 (TXD), 44 (RXD). 19/20 (USB D−/D+) carry the USB serial and flashing: not touched.
// The command gpio: "gpio" — the levels, "gpio 43 1" / "gpio 43 0" — an output, "gpio 43 in" — an input with pull-up.
//
// Sleep: the processor stays up (as on the WT32-SC01 Plus) — what the interface calls sleep is the backlight (power.h
// dims it or turns it off); frames go on, and the wake-ups (a touch, BOOT, the timer) are watched once a frame — the
// path the round watch takes on USB power.
#include <sdkconfig.h>
#if defined(HALO_BOARD_LCD146)  // this board's port: other boards build their own
#include "halo_lcd146.h"

#include <driver/gpio.h>
#include <esp_timer.h>

// ---------- PWR button ----------
static volatile uint8_t pwr_ev;
static uint32_t pwr_down_ms;
static bool pwr_down, pwr_long_sent, pwr_armed;  // armed: the key was seen up once (held at power-on: not a press)
static void pwr_poll(void *) {
  const bool down = !gpio_get_level((gpio_num_t)HALO_PIN_PWR_KEY);
  const uint32_t now = millis();
  if (!down) pwr_armed = true;
  if (!pwr_armed) return;
  if (down && !pwr_down) pwr_down_ms = now, pwr_long_sent = false;
  if (down && !pwr_long_sent && now - pwr_down_ms >= 1500) pwr_ev |= HALO_PWR_LONG, pwr_long_sent = true;
  if (!down && pwr_down && !pwr_long_sent && now - pwr_down_ms >= 30) pwr_ev |= HALO_PWR_CLICK;
  pwr_down = down;
}

uint8_t halo_pwr_event() {
  const uint8_t e = pwr_ev;
  pwr_ev = 0;
  return e;
}

// ---------- Battery ----------
static HaloBattery bat;
static uint32_t bat_ms;
static int bat_percent(int mv) {  // a Li-ion cell at rest, mV → %
  static const uint16_t V[] = {3300, 3500, 3600, 3680, 3740, 3780, 3820, 3870, 3930, 4000, 4080, 4150};
  static const uint8_t P[] = {0, 5, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100};
  if (mv <= V[0]) return 0;
  for (int i = 1; i < 12; i++)
    if (mv < V[i]) return P[i - 1] + (P[i] - P[i - 1]) * (mv - V[i - 1]) / (V[i] - V[i - 1]);
  return 100;
}
static void bat_read() {
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) sum += analogReadMilliVolts(HALO_PIN_BAT_ADC);
  const int mv = (int)(sum / 8 * 3 / 0.990476f);  // the divider and Waveshare's correction
  HaloBattery b = {};
  b.ok = true, b.mv = (uint16_t)mv, b.vsys_mv = (uint16_t)mv, b.temp10 = (int16_t)(temperatureRead() * 10);
  b.present = mv > 2800 && mv < 4100;  // (no cell: the charger alone reads ~4.15 V — on the board; a cell that full is on USB too)
  b.usb = !b.present;  // (no way to tell: a board without a cell runs from USB)
  b.charging = false;
  b.percent = b.present ? (int8_t)bat_percent(mv) : -1;
  bat = b, bat_ms = millis() | 1;
}

HaloBattery halo_battery() {
  if (!bat_ms || millis() - bat_ms >= 2000) bat_read();
  return bat;
}

// ---------- The header's free GPIOs ----------
static bool gpio_free(int n) { return n == 43 || n == 44; }
static void cmd_gpio(const char *a) {
  int n = -1;
  char what[8] = "";
  sscanf(a, "%d %7s", &n, what);
  if (n < 0) {
    LOG("gpio: 43 (TXD) %d, 44 (RXD) %d; PWR key (6) %d, BOOT (0) %d, battery %u mV\n", gpio_get_level(GPIO_NUM_43),
        gpio_get_level(GPIO_NUM_44), gpio_get_level((gpio_num_t)HALO_PIN_PWR_KEY), gpio_get_level(GPIO_NUM_0),
        halo_battery().mv);
    return;
  }
  if (!gpio_free(n)) return (void)LOG("gpio: %d is not free on this board (free: 43, 44)\n", n);
  if (!strcmp(what, "in")) pinMode(n, INPUT_PULLUP);
  else if (what[0]) pinMode(n, OUTPUT), digitalWrite(n, atoi(what) ? HIGH : LOW);
  LOG("gpio %d = %d\n", n, digitalRead(n));
}

void hb_begin() {
  pinMode(HALO_PIN_PWR_HOLD, OUTPUT);
  digitalWrite(HALO_PIN_PWR_HOLD, HIGH);  // stay on after PWR is let go (on battery)
  pinMode(HALO_PIN_PWR_KEY, INPUT);
  analogReadResolution(12);
  esp_timer_create_args_t ta = {};
  ta.callback = pwr_poll, ta.name = "halo_pwr";
  esp_timer_handle_t t;
  if (esp_timer_create(&ta, &t) == ESP_OK) esp_timer_start_periodic(t, 20000);
  halo_command("gpio", cmd_gpio);
  halo_command("pwr", [](const char *a) { pwr_ev |= strstr(a, "long") ? HALO_PWR_LONG : HALO_PWR_CLICK; });
  halo_command("battery", [](const char *) {
    bat_ms = 0;
    const HaloBattery b = halo_battery();
    LOG("battery: %u mV, %s, %d%%\n", b.mv, b.present ? "present" : "none (USB)", b.percent);
  });
  halo_command("poweroff", [](const char *) {
    LOG("power: off (on battery the board turns off; on USB it stays on)\n");
    digitalWrite(HALO_PIN_PWR_HOLD, LOW);
  });
  bat_read();
  LOG("battery: %u mV (%s)\n", bat.mv, bat.present ? "a cell" : "no cell: USB");
}

static volatile bool sleep_req, wake_req;
static volatile uint32_t sleep_req_ms;
static bool asleep, touch_armed, boot_armed;
static uint32_t sleep_ms;
static int64_t asleep_at_us;
static uint8_t woke;

void halo_sleep(uint32_t ms) {
  sleep_req_ms = ms, sleep_req = true;
}
uint8_t halo_woke() {
  return woke;
}
void halo_wake() {
  wake_req = true;
}
bool halo_asleep() {
  return asleep;
}
void halo_sleep_on_usb(bool) {}
void halo_stay_awake(bool) {}

// Once a frame, after it is on the screen
void hp_frame_end() {
  woke = 0;
  if (wake_req) wake_req = sleep_req = asleep = false;  // the interface woke up by itself: no sleep, asked or going on
  if (sleep_req) {
    sleep_req = false;
    if (!asleep) asleep_at_us = esp_timer_get_time(), touch_armed = boot_armed = false;
    sleep_ms = sleep_req_ms, asleep = true;
  }
  if (!asleep) return;
  const int64_t gone_ms = (esp_timer_get_time() - asleep_at_us) / 1000;
  // A touch counts once released: the tap that put the board to sleep is not a wake-up
  HaloTouchSample s;
  const bool finger = halo_touch_samples(&s, 1) > 0;
  if (!finger) touch_armed = true;
  uint8_t w = 0;
  if (sleep_ms && gone_ms >= sleep_ms) w = HALO_WAKE_TIMER;
  else if (touch_armed && finger) w = HALO_WAKE_TOUCH;
  else if (boot_armed && !gpio_get_level(GPIO_NUM_0)) w = HALO_WAKE_BOOT;
  if (gpio_get_level(GPIO_NUM_0)) boot_armed = true;
  if (!w) return;
  asleep = false, woke = w;
  if (w == HALO_WAKE_TOUCH) hu_swallow_touch();
  if (w == HALO_WAKE_BOOT) hf_swallow_boot();
}

#endif  // HALO_BOARD_LCD146
