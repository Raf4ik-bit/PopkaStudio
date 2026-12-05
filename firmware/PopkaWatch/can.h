// can.h — a car's numbers over CAN for the gauges (gauge.h): standard OBD-II requests (service 01) through the ESP32's
// own CAN controller (TWAI) and a 3.3 V CAN transceiver (SN65HVD230 or the like) on two free pins.
//
//   Wiring (the ESP32-S3-Touch-LCD-1.46's header): CAN_TX — GPIO44 (RXD), CAN_RX — GPIO43 (TXD), 3V3, GND; the
//   transceiver's CANH / CANL to the OBD-II port's pins 6 / 14 (its ground: pins 4, 5). GPIO43 is the ROM's serial
//   output for a moment at reset: a 1 kΩ resistor in the RX line keeps it from fighting the transceiver's output.
//   Another board: -DCAN_TX=… -DCAN_RX=… (config.h).
//
// The bus starts at 500 kbit/s (nearly every OBD-II car since 2008); the command "can 250" switches. Only the numbers a
// gauge on the watch shows are asked for, one request every 25 ms in turn (ECU answers on 0x7E8…0x7EF). Until a real
// answer comes, the gauges show made-up numbers sweeping (demo) — "can demo on|off" forces it. "can" prints the state,
// "can raw" every frame on the bus (to find a car's own IDs).
//
// Older BMW-family cars (MINI R50/R52/R53, E46, …) have no CAN on the OBD port: tap the CAN wires instead (on a MINI —
// behind the steering column pod: pin 2 CAN-L, pin 3 CAN-H, pin 1 ground; check your own connector) and the reader
// just listens: the first 2 s it only listens (listen-only mode — it sends nothing, not even acknowledgements), and if it
// hears the engine's own broadcasts (0x316 …) it stays that way and never asks for anything. Decoded: 0x316 RPM,
// 0x329 coolant and the pedal, 0x545 oil temperature, 0x153 speed (the last two — check against the car: "can raw").
//
// No wiring at all: an ELM327 adapter over Bluetooth LE (elm.h) — with Bluetooth on in the project.
#pragma once

enum : uint8_t {
  GG_RPM, GG_SPEED, GG_COOLANT, GG_OIL, GG_INTAKE, GG_VOLTS, GG_THROTTLE, GG_BOOST, GG_FUEL,
  GG_LOAD, GG_TIMING, GG_MAF, GG_LAMBDA, GG_AMBIENT, GG_EGT, GG_RAIL, GG_FUELRATE,  // asked from the ECU too
  GG_ECONOMY, GG_TRIP, GG_SERVICE, GG_SPRINT,  // worked out here: L/100 km, the trip, the oil change, 0–100 km/h
  GG_N
};
#define GG_ASKED GG_ECONOMY  // the values the ECU is asked for: below this one
static volatile float cn_val[GG_N];
static volatile uint32_t cn_at[GG_N];  // when the value came (halo_ms; 0 — never)
static volatile uint32_t cn_want;      // a bit a value a gauge shows (gauge.h)
static volatile int8_t cn_demo = -1;   // -1 — demo until a real answer; 0 — never; 1 — always
static volatile bool cn_live;          // a real answer came

static volatile float cn_service_km = 10000;  // the oil change's interval (a Service gauge's top of scale)

#if !defined(__EMSCRIPTEN__) && defined(ESP_PLATFORM)
#include <driver/twai.h>
#include <Preferences.h>
#ifndef CAN_TX
#define CAN_TX 44
#endif
#ifndef CAN_RX
#define CAN_RX 43
#endif
static const uint8_t CN_PID[GG_ASKED] = {0x0C, 0x0D, 0x05, 0x5C, 0x0F, 0x42, 0x11, 0x0B, 0x2F,
                                         0x04, 0x0E, 0x10, 0x24, 0x46, 0x78, 0x23, 0x5E};
static uint32_t cn_rx, cn_tx, cn_err, cn_kbps = 500;
static bool cn_on, cn_raw;
static bool cn_bmw;          // the car's own broadcasts heard (0x316 …): listen, never ask
static bool cn_listen = true;  // the controller in listen-only mode (at the start, and for good once cn_bmw)
static TaskHandle_t cn_task_h;

static volatile uint32_t cn_own_ms;  // when this board last read a number from the car itself (CAN or the ELM327)
static void cn_put(int w, float v) { cn_val[w] = v, cn_at[w] = halo_ms() | 1, cn_live = true, cn_own_ms = millis() | 1; }
static void cn_decode(uint8_t pid, const uint8_t *d) {
  const float A = d[0], B = d[1];
  int w = -1;
  float v = 0;
  switch (pid) {
    case 0x0C: w = GG_RPM, v = (A * 256 + B) / 4; break;
    case 0x0D: w = GG_SPEED, v = A; break;
    case 0x05: w = GG_COOLANT, v = A - 40; break;
    case 0x5C: w = GG_OIL, v = A - 40; break;
    case 0x0F: w = GG_INTAKE, v = A - 40; break;
    case 0x42: w = GG_VOLTS, v = (A * 256 + B) / 1000; break;
    case 0x11: w = GG_THROTTLE, v = A * 100 / 255; break;
    case 0x0B: w = GG_BOOST, v = (A - 101) / 100; break;  // manifold pressure, kPa → bar over the air outside (~101 kPa)
    case 0x2F: w = GG_FUEL, v = A * 100 / 255; break;
    case 0x04: w = GG_LOAD, v = A * 100 / 255; break;
    case 0x0E: w = GG_TIMING, v = A / 2 - 64; break;                       // ° before top dead centre
    case 0x10: w = GG_MAF, v = (A * 256 + B) / 100; break;                 // g/s
    case 0x24: w = GG_LAMBDA, v = (A * 256 + B) * 2 / 65536.0f; break;    // the first O2 sensor's λ (a wide-band one)
    case 0x46: w = GG_AMBIENT, v = A - 40; break;
    case 0x78: if (d[0] & 1) w = GG_EGT, v = (d[1] * 256 + d[2]) / 10.0f - 40; break;  // bank 1, sensor 1
    case 0x23: w = GG_RAIL, v = (A * 256 + B) * 10 / 100.0f; break;      // kPa ×10 → bar
    case 0x5E: w = GG_FUELRATE, v = (A * 256 + B) / 20.0f; break;          // L/h
  }
  if (w < 0) return;
  cn_put(w, v);
}

static void cn_bmw_frame(uint32_t id, const uint8_t *d, int n) {  // BMW / MINI R5x broadcasts (E46-style IDs)
  if (n < 6 || (id != 0x316 && !cn_bmw)) return;  // (the others only once the engine's 0x316 is heard)
  switch (id) {
    case 0x316: cn_put(GG_RPM, (d[3] * 256 + d[2]) / 6.4f), cn_bmw = true; break;                 // DME1
    case 0x329: cn_put(GG_COOLANT, d[1] * 0.75f - 48.373f), cn_put(GG_THROTTLE, d[5] * 100 / 254.0f); break;  // DME2
    case 0x545: cn_put(GG_OIL, d[4] - 48.373f); break;                                            // DME4 (check)
    case 0x153: cn_put(GG_SPEED, ((d[2] << 8) | d[1]) / 128.0f); break;                           // ASC1 (check)
  }
}

static bool cn_start() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX, (gpio_num_t)CAN_RX,
                                                        cn_listen ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL);
  g.rx_queue_len = 32, g.tx_queue_len = 4;
  twai_timing_config_t t = cn_kbps == 250 ? (twai_timing_config_t)TWAI_TIMING_CONFIG_250KBITS()
                                          : (twai_timing_config_t)TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &f) != ESP_OK || twai_start() != ESP_OK) return false;
  return cn_on = true;
}
static void cn_stop() {
  if (!cn_on) return;
  twai_stop(), twai_driver_uninstall(), cn_on = false;
}

// ---------- Worked out here (from the speed and the fuel rate): the trip, the oil change, 0–100 km/h, L/100 km ----------
// The distance: the speed over time (only while it is fresh). The odometer of this board (km driven with it) and where
// the oil was last changed are kept in flash (every 0.2 km); the trip — since the board was switched on.
static Preferences cn_prefs;
static double cn_odo, cn_trip, cn_oil_at;  // km
static float cn_sprint_best;                // s (0 — none yet)
static double cn_saved_odo;
static uint32_t cn_last_ms, cn_sprint_t0;
static bool cn_sprint_armed;
static void cn_derive() {
  const uint32_t now = millis(), dt = cn_last_ms ? now - cn_last_ms : 0;
  cn_last_ms = now;
  const bool fresh = cn_at[GG_SPEED] && halo_ms() - cn_at[GG_SPEED] < 1500;
  const float v = fresh ? cn_val[GG_SPEED] : 0;
  if (fresh && dt < 1000) {
    const double km = v * dt / 3600000.0;
    cn_odo += km, cn_trip += km;
    if (cn_odo - cn_saved_odo >= 0.2) cn_saved_odo = cn_odo, cn_prefs.putDouble("odo", cn_odo);
  }
  auto set = [](int w, float x) { cn_val[w] = x, cn_at[w] = halo_ms() | 1; };  // (not cn_put: the car hasn't answered)
  set(GG_TRIP, cn_trip), set(GG_SERVICE, cn_service_km - (cn_odo - cn_oil_at));
  if (cn_sprint_best && !(cn_sprint_armed && cn_sprint_t0)) set(GG_SPRINT, cn_sprint_best);
  if (fresh) {
    // 0–100: standing still (under 2 km/h) arms it, moving off starts the clock, 100 stops it
    if (v < 2) cn_sprint_armed = true, cn_sprint_t0 = 0;
    else if (cn_sprint_armed && !cn_sprint_t0) cn_sprint_t0 = now;
    if (cn_sprint_armed && cn_sprint_t0 && v >= 100) {
      const float t = (now - cn_sprint_t0) / 1000.0f;
      cn_sprint_armed = false;
      if (t > 1.5f && (!cn_sprint_best || t < cn_sprint_best)) cn_sprint_best = t, cn_prefs.putFloat("sprint", t);
      LOG("can: 0-100 km/h in %.2f s (best %.2f)\n", t, cn_sprint_best);
    }
    if (cn_sprint_armed && cn_sprint_t0) set(GG_SPRINT, (now - cn_sprint_t0) / 1000.0f);  // (the clock running)
  }
  const uint32_t fr = cn_at[GG_FUELRATE];
  if (fresh && fr && halo_ms() - fr < 3000)  // L/100 km: the fuel rate over the speed (standing — L/h is all there is)
    set(GG_ECONOMY, v > 3 ? cn_val[GG_FUELRATE] * 100 / v : 0);
}

#include "elm.h"  // the same numbers from an ELM327 over Bluetooth LE (when Bluetooth is on)

// ---------- More displays (ESP-NOW): one board reads the car, the others show the same numbers ----------
// A board that reads the car (CAN or the ELM327) sends what it has 20 times a second to every board around (an ESP-NOW
// broadcast, no pairing, no router); a board that doesn't hear the car itself shows what it receives. Not with
// Bluetooth on (Wi-Fi and Bluetooth don't fit in internal memory together, bt.h). -DCAN_ESPNOW=0 — off.
#ifndef CAN_ESPNOW
#define CAN_ESPNOW 1
#endif
#if CAN_ESPNOW && !FN_BT
#include <WiFi.h>
#include <esp_now.h>
struct CnPacket {
  uint32_t magic;  // 'PGG1'
  uint32_t fresh;  // a bit a value that is fresh
  float val[GG_ASKED];
};
static bool cn_now_on;
static uint32_t cn_now_sent, cn_now_got, cn_now_ms;
static void cn_now_rx(const esp_now_recv_info_t *, const uint8_t *d, int n) {
  if (n != (int)sizeof(CnPacket)) return;
  CnPacket p;
  memcpy(&p, d, sizeof(p));
  if (p.magic != 0x31474750 || (cn_own_ms && millis() - cn_own_ms < 2000)) return;  // (it reads the car itself)
  for (int w = 0; w < GG_ASKED; w++)
    if (p.fresh & (1u << w)) cn_val[w] = p.val[w], cn_at[w] = halo_ms() | 1;
  cn_live = true, cn_now_got++, cn_now_ms = millis();
}
static void cn_now_begin() {
  if (WiFi.getMode() == WIFI_OFF) WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) return (void)LOG("can: ESP-NOW did not start\n");
  esp_now_peer_info_t peer = {};
  memset(peer.peer_addr, 0xFF, 6);
  peer.channel = 0, peer.encrypt = false;
  esp_now_add_peer(&peer);
  esp_now_register_recv_cb(cn_now_rx);
  cn_now_on = true;
}
static void cn_now_send() {
  static uint32_t last;
  if (!cn_now_on || !cn_own_ms || millis() - cn_own_ms > 2000 || millis() - last < 50) return;
  last = millis();
  CnPacket p = {0x31474750, 0, {}};
  for (int w = 0; w < GG_ASKED; w++)
    if (cn_at[w] && halo_ms() - cn_at[w] < 1500) p.fresh |= 1u << w, p.val[w] = cn_val[w];
  static const uint8_t ALL[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  if (p.fresh && esp_now_send(ALL, (const uint8_t *)&p, sizeof(p)) == ESP_OK) cn_now_sent++;
}
#else
static void cn_now_begin() {}
static void cn_now_send() {}
static bool cn_now_on;
static uint32_t cn_now_sent, cn_now_got, cn_now_ms;
#endif

static uint32_t cn_t0;
static void cn_task(void *) {
  int next = 0;
  uint32_t asked = 0;
  for (;;) {
    twai_message_t m;
    while (twai_receive(&m, pdMS_TO_TICKS(asked ? 5 : 25)) == ESP_OK) {
      cn_rx++;
      if (cn_raw) LOG("can: %03lX [%d] %02X %02X %02X %02X %02X %02X %02X %02X\n", (unsigned long)m.identifier,
                      m.data_length_code, m.data[0], m.data[1], m.data[2], m.data[3], m.data[4], m.data[5], m.data[6], m.data[7]);
      if (m.identifier >= 0x7E8 && m.identifier <= 0x7EF && m.data[1] == 0x41) cn_decode(m.data[2], m.data + 3);
      else if (!m.extd && cn_listen) cn_bmw_frame(m.identifier, m.data, m.data_length_code);
    }
    if (cn_listen && !cn_bmw && millis() > 2000 + cn_t0) {  // 2 s and no broadcasts heard: an OBD-II car — ask
      cn_stop(), cn_listen = false, cn_start();
      LOG("can: no BMW/MINI broadcasts — asking OBD-II\n");
    }
    cn_derive();
    static bool now_started;  // (ESP-NOW: a moment after the first frames, as bt.h — the panel's buffers first)
    if (!now_started && millis() > 2500) now_started = true, cn_now_begin();
    cn_now_send();
    twai_status_info_t st = {};
    if (twai_get_status_info(&st) == ESP_OK) {
      if (st.state == TWAI_STATE_BUS_OFF) twai_initiate_recovery(), cn_err++;
      else if (st.state == TWAI_STATE_STOPPED) twai_start();
    }
    if (cn_listen || millis() - asked < 25) continue;  // (listening: never send)
    const uint32_t want = cn_want;
    if (!want) { asked = millis(); continue; }
    for (int k = 0; k < GG_ASKED; k++) {
      next = (next + 1) % GG_ASKED;
      if (want & (1u << next)) break;
    }
    if (!(want & (1u << next))) { asked = millis(); continue; }  // (only worked-out values shown)
    twai_message_t q = {};
    q.identifier = 0x7DF, q.data_length_code = 8;
    const uint8_t d[8] = {0x02, 0x01, CN_PID[next], 0x55, 0x55, 0x55, 0x55, 0x55};
    memcpy(q.data, d, 8);
    if (twai_transmit(&q, 0) == ESP_OK) cn_tx++;
    asked = millis();
  }
}

static void cn_begin() {
  if (cn_task_h) return;
  cn_prefs.begin("car", false);
  cn_odo = cn_saved_odo = cn_prefs.getDouble("odo", 0), cn_oil_at = cn_prefs.getDouble("oil", 0);
  cn_sprint_best = cn_prefs.getFloat("sprint", 0);
  halo_command("trip", [](const char *a) {
    if (!strcmp(a, "reset")) cn_trip = 0;
    LOG("trip: %.1f km since switched on, %.1f km with this board\n", cn_trip, cn_odo);
  });
  halo_command("service", [](const char *a) {  // service reset — the oil was just changed
    if (!strcmp(a, "reset")) cn_oil_at = cn_odo, cn_prefs.putDouble("oil", cn_oil_at);
    LOG("service: %.0f km to the oil change (every %.0f km)\n", cn_service_km - (cn_odo - cn_oil_at), cn_service_km);
  });
  halo_command("sprint", [](const char *a) {
    if (!strcmp(a, "reset")) cn_sprint_best = 0, cn_prefs.putFloat("sprint", 0);
    LOG("sprint: best 0-100 km/h %.2f s\n", cn_sprint_best);
  });
  cn_t0 = millis();
  if (!cn_start()) LOG("can: the CAN controller did not start (TX %d, RX %d)\n", CAN_TX, CAN_RX);
  else LOG("can: listening at %lu kbit/s (TX GPIO%d, RX GPIO%d); OBD-II if no BMW/MINI broadcasts in 2 s\n",
           (unsigned long)cn_kbps, CAN_TX, CAN_RX);
  xTaskCreatePinnedToCore(cn_task, "can", 4608, nullptr, 3, &cn_task_h, 0);
  elm_begin();
  halo_command("can", [](const char *a) {
    if (!strcmp(a, "raw")) return (void)(cn_raw = !cn_raw, LOG("can: raw frames %s\n", cn_raw ? "on" : "off"));
    if (!strncmp(a, "demo", 4)) {
      cn_demo = strstr(a, "off") ? 0 : strstr(a, "on") ? 1 : -1;
      return (void)LOG("can: demo %s\n", cn_demo == 1 ? "on" : cn_demo == 0 ? "off" : "until the car answers");
    }
    if (atoi(a) == 250 || atoi(a) == 500) {  // (and listen again first: the other speed may be a BMW's bus)
      vTaskSuspend(cn_task_h), cn_stop(), cn_kbps = atoi(a), cn_listen = true, cn_bmw = false, cn_t0 = millis();
      cn_start(), vTaskResume(cn_task_h);
      return (void)LOG("can: %lu kbit/s\n", (unsigned long)cn_kbps);
    }
    twai_status_info_t st = {};
    twai_get_status_info(&st);
    LOG("can: %s, %lu kbit/s, sent %lu, received %lu, bus errors %lu (tx err %lu, rx err %lu), %s\n", cn_on ? "on" : "OFF",
        (unsigned long)cn_kbps, (unsigned long)cn_tx, (unsigned long)cn_rx, (unsigned long)cn_err,
        (unsigned long)st.tx_error_counter, (unsigned long)st.rx_error_counter, cn_bmw ? "listening to BMW/MINI broadcasts" : cn_listen ? "listening" : cn_live ? "the car answers" : "no answer yet");
    static const char *const N[GG_N] = {"rpm", "speed", "coolant", "oil", "intake", "volts", "throttle", "boost", "fuel",
                                        "load", "timing", "maf", "lambda", "ambient", "egt", "rail", "fuelrate",
                                        "economy", "trip", "service", "sprint"};
    if (cn_now_on) LOG("  other displays (ESP-NOW): sent %lu, received %lu%s\n", (unsigned long)cn_now_sent,
                       (unsigned long)cn_now_got, cn_now_ms && millis() - cn_now_ms < 2000 ? " — showing another board's" : "");
    for (int k = 0; k < GG_N; k++)
      if (cn_at[k]) LOG("  %s %.1f (%lu ms ago)\n", N[k], cn_val[k], (unsigned long)(halo_ms() - cn_at[k]));
  });
}
#else
static void cn_begin() {}  // (the editor's page: made-up numbers only)
#endif
