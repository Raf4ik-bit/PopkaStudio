// elm.h — the gauges' numbers from an ELM327 OBD-II adapter over Bluetooth Low Energy (no wiring: it plugs into the
// car's OBD port). Only the BLE kind works — this chip (ESP32-S3) has no classic Bluetooth, so the common "ELM327 mini"
// that pairs with PIN 1234 can't connect; those sold "for iPhone" / "BLE" / "Bluetooth 4.0" can. On when the project has
// Bluetooth on (Functions → Bluetooth) and a gauge. Included from can.h.
//
// It looks for an adapter (5 s scans, again every 10 s until one is found): a name with OBD, ELM, LINK or VGATE in it,
// or one of the services these adapters use — FFF0 (notify FFF1, write FFF2), FFE0 (FFE1 both ways), 18F0 (notify
// 2AF0, write 2AF1). Then: ATZ, echo and spaces off, protocol auto (ATSP0), and the gauges' PIDs in turn ("010C" …),
// each answer ("410C1AF8") through the same decoding as the CAN reader's (cn_decode). Cheap clones answer 5–15 times
// a second for all the gauges together. "elm" prints the state.
#pragma once

#if FN_BT && !defined(__EMSCRIPTEN__) && defined(ESP_PLATFORM)
#include <BLEDevice.h>

static BLERemoteCharacteristic *elm_tx;
static BLEClient *elm_client;
static volatile bool elm_on;  // connected and set up
static char elm_buf[128];
static volatile int elm_len;
static volatile bool elm_prompt;  // the adapter's ">": the answer is complete
static char elm_name[32];
static uint32_t elm_asks, elm_answers;

static void elm_notify(BLERemoteCharacteristic *, uint8_t *d, size_t n, bool) {
  for (size_t i = 0; i < n; i++) {
    if (d[i] == '>') elm_prompt = true;
    else if (elm_len < (int)sizeof(elm_buf) - 1) elm_buf[elm_len++] = (char)d[i], elm_buf[elm_len] = 0;
  }
}

// Send a line, wait for its answer (the prompt) up to ms; the answer in elm_buf
static bool elm_cmd(const char *s, int ms) {
  if (!elm_tx) return false;
  elm_len = 0, elm_buf[0] = 0, elm_prompt = false;
  char line[24];
  const int n = snprintf(line, sizeof(line), "%s\r", s);
  elm_tx->writeValue((uint8_t *)line, n, false);
  for (int t = 0; t < ms && !elm_prompt; t += 5) vTaskDelay(pdMS_TO_TICKS(5));
  return elm_prompt;
}

static int elm_hex(char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'F' ? c - 'A' + 10 : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1; }

// "41 0C 1A F8" (or without spaces, maybe after a header and other lines): the first "41<pid>" and its bytes
static void elm_parse(uint8_t pid) {
  uint8_t b[16];
  int nb = 0, hi = -1;
  for (int i = 0; i < elm_len && nb < 16; i++) {  // the hex digits of the whole answer, as bytes
    const int h = elm_hex(elm_buf[i]);
    if (h < 0) { if (elm_buf[i] == '\r' || elm_buf[i] == '\n') hi = -1; continue; }
    if (hi < 0) hi = h;
    else b[nb++] = hi << 4 | h, hi = -1;
  }
  for (int i = 0; i + 2 < nb; i++)
    if (b[i] == 0x41 && b[i + 1] == pid) {
      uint8_t d[6] = {0};
      for (int j = 0; j < 6 && i + 2 + j < nb; j++) d[j] = b[i + 2 + j];
      elm_answers++;
      cn_decode(pid, d);
      return;
    }
}

static bool elm_wanted(BLEAdvertisedDevice &d) {
  String n = d.haveName() ? String(d.getName().c_str()) : String();
  n.toUpperCase();
  if (n.indexOf("OBD") >= 0 || n.indexOf("ELM") >= 0 || n.indexOf("LINK") >= 0 || n.indexOf("VGATE") >= 0) return true;
  return d.haveServiceUUID() && (d.isAdvertisingService(BLEUUID((uint16_t)0xFFF0)) ||
                                 d.isAdvertisingService(BLEUUID((uint16_t)0xFFE0)) ||
                                 d.isAdvertisingService(BLEUUID((uint16_t)0x18F0)));
}

static bool elm_connect(BLEAdvertisedDevice &d) {
  if (!elm_client) elm_client = BLEDevice::createClient();
  if (!elm_client->connect(&d)) return false;
  static const uint16_t SVC[3] = {0xFFF0, 0xFFE0, 0x18F0}, RX[3] = {0xFFF1, 0xFFE1, 0x2AF0}, TX[3] = {0xFFF2, 0xFFE1, 0x2AF1};
  for (int k = 0; k < 3; k++) {
    BLERemoteService *s = elm_client->getService(BLEUUID(SVC[k]));
    if (!s) continue;
    BLERemoteCharacteristic *rx = s->getCharacteristic(BLEUUID(RX[k])), *tx = s->getCharacteristic(BLEUUID(TX[k]));
    if (!rx || !tx || !rx->canNotify()) continue;
    rx->registerForNotify(elm_notify);
    elm_tx = tx;
    snprintf(elm_name, sizeof(elm_name), "%s", d.haveName() ? d.getName().c_str() : d.getAddress().toString().c_str());
    return true;
  }
  elm_client->disconnect();
  return false;
}

static void elm_task(void *) {
  while (!BLEDevice::getInitialized()) vTaskDelay(pdMS_TO_TICKS(500));  // (bt.h starts it, a moment after the first frames)
  int next = 0;
  for (;;) {
    if (!elm_on) {
      elm_tx = nullptr;
      BLEScan *scan = BLEDevice::getScan();
      scan->setActiveScan(true);
      BLEScanResults *res = scan->start(5, false);
      bool got = false;
      for (int i = 0; res && i < res->getCount() && !got; i++) {
        BLEAdvertisedDevice d = res->getDevice(i);
        if (elm_wanted(d) && elm_connect(d)) got = true;
      }
      scan->clearResults();
      if (!got) { vTaskDelay(pdMS_TO_TICKS(10000)); continue; }
      static const char *const INIT[] = {"ATZ", "ATE0", "ATL0", "ATS0", "ATH0", "ATAT1", "ATSP0"};
      for (const char *c : INIT) elm_cmd(c, c[2] == 'Z' ? 2000 : 500);
      elm_cmd("0100", 6000);  // (the first request: the adapter finds the car's protocol — seconds)
      elm_on = true;
      LOG("elm: %s connected\n", elm_name);
    }
    if (!elm_client || !elm_client->isConnected()) {
      elm_on = false;
      LOG("elm: disconnected\n");
      continue;
    }
    const uint32_t want = cn_want;
    if (!want) { vTaskDelay(pdMS_TO_TICKS(100)); continue; }
    for (int k = 0; k < GG_ASKED; k++) {
      next = (next + 1) % GG_ASKED;
      if (want & (1u << next)) break;
    }
    if (!(want & (1u << next))) { vTaskDelay(pdMS_TO_TICKS(100)); continue; }
    char q[8];
    snprintf(q, sizeof(q), "01%02X1", CN_PID[next]);  // (the trailing 1: one answer expected — no waiting for more)
    elm_asks++;
    if (elm_cmd(q, 400)) elm_parse(CN_PID[next]);
  }
}

static void elm_begin() {
  xTaskCreatePinnedToCore(elm_task, "elm", 6144, nullptr, 2, nullptr, 0);
  halo_command("elm", [](const char *) {
    LOG("elm: %s, asked %lu, answered %lu\n", elm_on ? elm_name : "looking for an adapter (BLE)", (unsigned long)elm_asks,
        (unsigned long)elm_answers);
  });
}
#else
static void elm_begin() {}
#endif
