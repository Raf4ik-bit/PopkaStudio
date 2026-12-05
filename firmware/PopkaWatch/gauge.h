// gauge.h — a car's gauges (FL_GAUGE): what it shows (p2 % 16: GG_RPM …, can.h), its look (p2 / 16): a dial with
// ticks and a needle, an arc, a bar, just the number, or Sport — a real gauge's face (a bezel, a numbered scale, the
// colour sweeping round it, a glowing needle; after upir's MIT boost gauge, drawn here, not pictures); the scale's top (p; its bottom — GG_MIN), the warning from
// p3 (0 — none): the fill and the number turn color3 there, and the dial and the arc show the zone. The accent —
// color, the track — color2; the number in the layer's font, the words in its second font; size k, moved by dx, dy.
// The numbers come over CAN (can.h); until the car answers — made-up ones, so the needles move in the editor and on the
// desk. Included from face.h.
#pragma once
#include "can.h"

#define GG_ITEMS 80
#define GG_NEEDLE 20  // the needle: circles from the hub to the tip, thinner and thinner
enum : uint8_t { GG_DIAL, GG_ARC, GG_BAR, GG_NUMBER, GG_SPORT };
enum : uint8_t { GG_N_LINE, GG_N_THIN, GG_N_WIDE, GG_N_TAPER };
#define GG_TICKS 25   // Sport: the scale's ticks (a number at every fourth)
#define GG_GLOW 14    // Sport: the needle's glow
static const float GG_MIN[GG_N] = {0, 0, 40, 40, -20, 10, 0, -1, 0, 0, -10, 0, 0.6f, -20, 0, 0, 0, 0, 0, 0, 0};
static const float GG_MAX[GG_N] = {8000, 260, 130, 150, 80, 16, 100, 2, 100,
                                   100, 50, 250, 1.4f, 50, 1000, 2000, 30, 20, 500, 15000, 15};
static const char *const GG_LABEL[GG_N] = {"RPM", "KM/H", "COOLANT \xC2\xB0" "C", "OIL \xC2\xB0" "C", "INTAKE \xC2\xB0" "C",
                                           "BATTERY V", "THROTTLE %", "BOOST BAR", "FUEL %",
                                           "LOAD %", "TIMING \xC2\xB0", "MAF G/S", "LAMBDA", "OUTSIDE \xC2\xB0" "C",
                                           "EGT \xC2\xB0" "C", "RAIL BAR", "FUEL L/H", "L/100 KM", "TRIP KM",
                                           "KM TO SERVICE", "0-100 S"};
// Its warning is under the line, not over it: low fuel, the oil change close
static inline bool gg_low_warn(int what) { return what == GG_FUEL || what == GG_SERVICE; }
// One decimal (else whole numbers); two for λ
static inline int gg_decimals(int what) {
  return what == GG_LAMBDA ? 2
         : (what == GG_VOLTS || what == GG_BOOST || what == GG_MAF || what == GG_FUELRATE || what == GG_ECONOMY ||
            what == GG_TRIP || what == GG_SPRINT) ? 1 : 0;
}

#define GG_CAPS 48
struct GgCap {
  float x0, y0, x1, y1, hw, a;
  uint32_t c;
  float o[5] = {0, 0, 0, 0, -1};  // where it was drawn; o[4] < 0 — nowhere
  uint32_t hash = 0;
};
static uint32_t gg_hash(uint32_t h, float v) { return (h ^ (uint32_t)(int32_t)lroundf(v * 16)) * 16777619u; }
struct GgRun {
  HaloItem it[GG_ITEMS];
  char num[12], lab[28];
  float shown = 0;  // the needle's value (it follows the real one smoothly)
  bool has = false;  // (no NAN: the build's fast math takes isnan for false)
  uint32_t t = 0;
  float mid1 = 0, mid2 = 0;
  bool was_hot = false;  // (past the warning last frame: the beep — once, as it gets there)
  float peak = 0;  // the highest of late: held 2 s, then it sinks back to the needle
  uint32_t peak_t = 0;
  char tl[9][8];  // Sport: the scale's numbers
  // The style (the layer's sub, from the editor: six hex digits a colour, "......" — the default; then the needle's
  // shape and its glow): the needle (default — the accent), the face, the bezel, the ticks, the numbers
  uint32_t c_needle = 0, c_face = 0x0E0E0E, c_bezel = 0x383838, c_ticks = 0xFFFFFF, c_nums = 0xF2F2F2;
  bool own_needle = false, glow = true;
  uint8_t needle = 0;  // GG_N_LINE, GG_N_THIN, GG_N_WIDE, GG_N_TAPER
  GgCap cap[GG_CAPS];  // Sport: the ticks, the needle
  int nsplit = 0;      // Sport: the items drawn under the needle (the rest — over it)
};

// The warning's beeps: three short ones at 1.6 kHz over everything else (sound.h's alert), unless something has it
#if defined(SND_H) && !defined(__EMSCRIPTEN__)
static volatile int gg_tone_i = 1 << 30;
static float gg_tone_ph;
static bool gg_beeps = true;
static int gg_beep_fill(int16_t *out, int n) {
  const int rate = snd_rate ? snd_rate : 22050, on = rate / 12, every = rate / 6, total = every * 2 + on;
  if (gg_tone_i >= total) return 0;
  int k = 0;
  for (; k < n && gg_tone_i < total; k++, gg_tone_i++) {
    const int in = gg_tone_i % every;
    const float env = in < on ? fminf(1, fminf(in, on - in) / (rate * 0.004f)) : 0;
    gg_tone_ph += 2 * HALO_PI * 1600 / rate;
    if (gg_tone_ph > 2 * HALO_PI) gg_tone_ph -= 2 * HALO_PI;
    out[k] = (int16_t)(env * 12000 * sinf(gg_tone_ph));
  }
  return k;
}
static void gg_beep() {
  if (!gg_beeps) return;
  if (!snd_alert) snd_alert = gg_beep_fill;
  if (snd_alert != gg_beep_fill) return;  // (Pomodoro has it)
  snd_begin(22050);
  gg_tone_i = 0;
}
#else
static void gg_beep() {}
#endif

static float gg_demo(int what, float t) {
  const float rev = 0.5f - 0.5f * cosf(t * 0.9f);
  switch (what) {
    case GG_RPM: return 800 + 6200 * rev * sqrtf(rev);
    case GG_SPEED: return 70 + 50 * sinf(t * 0.21f);
    case GG_COOLANT: return 89 + 4 * sinf(t * 0.11f);
    case GG_OIL: return 98 + 14 * sinf(t * 0.13f);
    case GG_INTAKE: return 31 + 6 * sinf(t * 0.17f);
    case GG_VOLTS: return 14.1f + 0.25f * sinf(t * 0.3f);
    case GG_THROTTLE: return 100 * rev;
    case GG_BOOST: return -0.6f + 1.8f * rev;
    case GG_LOAD: return 15 + 70 * rev;
    case GG_TIMING: return 8 + 22 * (1 - rev);
    case GG_MAF: return 4 + 120 * rev * rev;
    case GG_LAMBDA: return 1 - 0.18f * rev * rev + 0.02f * sinf(t * 3);
    case GG_AMBIENT: return 12 + sinf(t * 0.02f);
    case GG_EGT: return 380 + 420 * rev;
    case GG_RAIL: return 300 + 1300 * rev;
    case GG_FUELRATE: return 1 + 18 * rev * rev;
    case GG_ECONOMY: return 6.5f + 5 * rev * rev;
    case GG_TRIP: return 23.4f + t * 0.02f;
    case GG_SERVICE: return 3250 - t * 0.02f;
    case GG_SPRINT: return 7.84f;
    default: return 64 - 2 * sinf(t * 0.05f);
  }
}
static bool gg_demo_on() {
#ifdef __EMSCRIPTEN__
  return true;
#else
  return cn_demo == 1 || (cn_demo == -1 && !cn_live);
#endif
}
static bool gg_value(int what, float *v) {  // false — no fresh number from the car
  if (gg_demo_on() && what < GG_TRIP) return *v = gg_demo(what, halo_ms() / 1000.0f), true;
#ifdef __EMSCRIPTEN__
  return *v = gg_demo(what, halo_ms() / 1000.0f), true;  // (the editor: the trip and the rest made up too)
#endif
  const uint32_t at = cn_at[what];
  if (!at || halo_ms() - at >= 3000) return false;
  return *v = cn_val[what], true;
}

static void gg_layer_free(FaceRun &R) {
  delete R.gg;
  R.gg = nullptr;
}
static void gg_layer_build(const FaceScreen &S, int i) {
  const FaceLayer &L = S.layers[i];
  FaceRun &R = S.run[i];
  R.gg = new GgRun();
  if (L.font) R.gg->mid1 = halo_text_mid(*L.font, "0");
  if (L.font2) R.gg->mid2 = halo_text_mid(*L.font2, "A");
#if defined(SND_H) && !defined(__EMSCRIPTEN__)
  static bool cmd;
  if (!cmd) cmd = true, halo_command("beeps", [](const char *a) {  // beeps on|off — the warning's sound
    if (*a) gg_beeps = strcmp(a, "off") != 0;
    LOG("beeps: %s\n", gg_beeps ? "on" : "off");
  });
#endif
  // The style: "NNNNNNFFFFFFBBBBBBTTTTTTXXXXXXsg" (see GgRun)
  GgRun &G = *R.gg;
  const char *st = L.sub ? L.sub : "";
  uint32_t *const slot[5] = {&G.c_needle, &G.c_face, &G.c_bezel, &G.c_ticks, &G.c_nums};
  for (int j = 0; j < 5 && strlen(st) >= (size_t)(j + 1) * 6; j++) {
    char hex[7];
    memcpy(hex, st + j * 6, 6), hex[6] = 0;
    if (!isxdigit((unsigned char)hex[0])) continue;  // ("......" — the default)
    *slot[j] = strtoul(hex, nullptr, 16);
    if (j == 0) G.own_needle = true;
  }
  if (strlen(st) >= 31) G.needle = constrain(st[30] - '0', 0, 3);
  if (strlen(st) >= 32) G.glow = st[31] != '0';
}

static void gg_text(HaloItem &it, const HaloFont *f, const char *s, float mid, float x, float y, uint32_t c, float a,
                    const HaloView &v, const HaloItem *on = &halo_black) {
  it.kind = HI_TEXT, it.font = f, it.text = s, it.align = 1, it.spacing = 0, it.color = c, it.scale = 1;
  it.x = x, it.y = f ? y + (f->line / 2.0f - mid) : y, it.alpha = f ? a : 0, it.on = on, it.on_black = true;
  halo_view_commit(it, v);
}
static void gg_arc(HaloItem &it, float cx, float cy, float r, float w, float a0, float a1, uint32_t c, float a,
                   const HaloView &v) {
  it.kind = HI_ARC, it.x = cx, it.y = cy, it.r = r, it.w = w, it.a0 = a0, it.a1 = a1, it.color = c, it.scale = 1;
  it.alpha = a1 - a0 > 0.004f ? a : 0, it.on_black = true, it.on = nullptr;
  halo_view_commit(it, v);
}
static void gg_dot(HaloItem &it, float x, float y, float r, uint32_t c, float a, const HaloView &v, bool blend = false) {
  it.kind = HI_CIRCLE, it.x = x, it.y = y, it.r = r, it.color = c, it.scale = 1, it.alpha = a, it.on_black = !blend;
  it.on = nullptr;
  halo_view_commit(it, v);
}
static void gg_bar(HaloItem &it, float x, float y, float w, float h, uint32_t c, float a, const HaloView &v) {
  it.kind = HI_RRECT, it.x = x, it.y = y, it.w = w, it.h = h, it.r = fminf(w, h) / 2, it.color = c, it.scale = 1;
  it.alpha = w > 0.5f ? a : 0, it.on_black = true, it.on = nullptr;
  halo_view_commit(it, v);
}


// A line with round ends, smoothed (Sport: the needle, the ticks) — drawn here; its old and new places are damaged
static void gg_cap_damage(const float *g) {  // in pieces: a long needle is not its whole square
  const float dx = g[2] - g[0], dy = g[3] - g[1], hw = g[4] + 2;
  const int n = 1 + (int)(halo_sqrt(dx * dx + dy * dy) / 40);
  for (int k = 0; k < n; k++) {
    const float ax = g[0] + dx * k / n, ay = g[1] + dy * k / n, bx = g[0] + dx * (k + 1) / n, by = g[1] + dy * (k + 1) / n;
    halo_damage_f(fminf(ax, bx) - hw, fminf(ay, by) - hw, fmaxf(ax, bx) + hw, fmaxf(ay, by) + hw);
  }
}
static void gg_cap(GgCap &k, float x0, float y0, float x1, float y1, float hw, uint32_t color, float a, const HaloView &v) {
  k.x0 = halo_view_x(v, x0), k.y0 = halo_view_y(v, y0), k.x1 = halo_view_x(v, x1), k.y1 = halo_view_y(v, y1);
  k.hw = hw * v.s, k.c = color, k.a = a * v.a;
  const bool vis = k.a > 0.004f;
  uint32_t h = 2166136261u;
  h = gg_hash(h, k.x0), h = gg_hash(h, k.y0), h = gg_hash(h, k.x1), h = gg_hash(h, k.y1), h = gg_hash(h, k.hw);
  h = gg_hash(h, k.a * 64), h = (h ^ k.c) * 16777619u;
  const bool had = k.o[4] >= 0;
  if (vis && had && h == k.hash) return;
  if (had) gg_cap_damage(k.o);
  k.o[4] = -1;
  if (!vis) return;
  k.o[0] = k.x0, k.o[1] = k.y0, k.o[2] = k.x1, k.o[3] = k.y1, k.o[4] = k.hw, k.hash = h;
  gg_cap_damage(k.o);
}
static void gg_cap_draw(const GgCap &c) {
  if (c.a <= 0.004f || c.o[4] < 0) return;
  const float hw = c.hw, x0 = c.x0, y0 = c.y0, x1 = c.x1, y1 = c.y1;
  const float bx0 = fminf(x0, x1) - hw - 1, bx1 = fmaxf(x0, x1) + hw + 1, by0 = fminf(y0, y1) - hw - 1,
              by1 = fmaxf(y0, y1) + hw + 1;
  if (!halo_hits(bx0, by0, bx1, by1)) return;
  const int r5 = (c.c >> 19) & 31, g6 = (c.c >> 10) & 63, b5 = (c.c >> 3) & 31;
  const float dx = x1 - x0, dy = y1 - y0, len2 = dx * dx + dy * dy, inv = len2 > 1e-6f ? 1 / len2 : 0;
  const float len = len2 > 1e-6f ? halo_sqrt(len2) : 0;
  const int A = (int)(c.a * 256 + 0.5f);
  const int ya = max(hb.y, halo_floor(by0)), yb = min(hb.y + hb.rows - 1, halo_floor(by1));
  for (int y = ya; y <= yb; y++) {
    const float py = y + 0.5f;
    int xa = max(hb.x0, halo_floor(bx0)), xb = min(hb.x1, halo_floor(bx1));
    if (fabsf(dy) > 0.01f * len) {  // within hw of the line: an interval of this row
      const float xl = x0 + (py - y0) * dx / dy, half = (hw + 1.5f) * len / fabsf(dy);
      xa = max(xa, halo_floor(xl - half)), xb = min(xb, halo_floor(xl + half));
    }
    uint16_t *row = halo_row(y);
    for (int x = xa; x <= xb; x++) {
      const float px = x + 0.5f, t = halo_clamp01(((px - x0) * dx + (py - y0) * dy) * inv);
      const float qx = x0 + t * dx - px, qy = y0 + t * dy - py, d2 = qx * qx + qy * qy;
      if (d2 >= (hw + 0.5f) * (hw + 0.5f)) continue;
      const float cov = halo_clamp01(hw + 0.5f - halo_sqrt(d2));
      if (cov > 0) halo_blend(row + x, r5, g6, b5, (int)(cov * A));
    }
  }
}
// A round step for a scale from lo to hi: 1, 2, 2.5 or 5 × 10^n, 4 to 8 of them
static float gg_step(float span) {
  float p = powf(10, floorf(log10f(span / 8)));
  for (int i = 0; i < 12; i++, p *= 10)
    for (float m : {1.0f, 2.0f, 2.5f, 5.0f})
      if (span / (m * p) <= 8.001f) return m * p;
  return span / 6;
}

static void gg_layout(const FaceScreen &S, int i, float a, const HaloView &v0) {
  const FaceLayer &L = S.layers[i];
  FaceRun &R = S.run[i];
  GgRun *G = R.gg;
  R.box[0] = R.box[1] = 0, R.box[2] = R.box[3] = -1;
  if (!G) return;
  const int what = constrain((int)L.p2 % 32, 0, GG_N - 1), look = constrain((int)L.p2 / 32, 0, 4);
  // What the ECU is asked for: the value, or what it is worked out from
  cn_want |= what < GG_ASKED ? 1u << what : what == GG_ECONOMY ? 1u << GG_FUELRATE | 1u << GG_SPEED : 1u << GG_SPEED;
  if (what == GG_SERVICE && L.p > 0) cn_service_km = L.p;  // (its top of scale — the interval)
  HaloView v = v0;
  v.x += L.dx * v0.s, v.y += L.dy * v0.s;
  const float k = L.k, mn = GG_MIN[what], mx = L.p > mn ? L.p : GG_MAX[what], thr = L.p3;
  // The value, and the needle's: it follows in ~0.15 s (a jump of the car's number is a sweep, not a jump)
  float val = 0;
  const bool ok = gg_value(what, &val);
  const uint32_t now = halo_ms();
  const float dt = G->t ? fminf(0.1f, (now - G->t) / 1000.0f) : 1;
  G->t = now;
  if (ok) G->shown = G->has ? G->shown + (val - G->shown) * fminf(1, dt * 12) : val, G->has = true;
  const float sv = G->has ? G->shown : mn;
  const float frac = fminf(1, fmaxf(0, (sv - mn) / (mx - mn)));
  // The peak: the highest the needle reached, held 2 s, then it sinks slowly back down to the needle
  if (!G->peak_t || sv >= G->peak) G->peak = sv, G->peak_t = now;
  else if (now - G->peak_t > 2000) G->peak = fmaxf(sv, G->peak - (mx - mn) * 0.2f * dt);  // (a fifth of the scale a second)
  const float pfrac = fminf(1, fmaxf(0, (G->peak - mn) / (mx - mn)));
  const bool peak_on = G->has && pfrac - frac > 0.012f;
  const bool hot = thr > 0 && ok && (gg_low_warn(what) ? val <= thr : val >= thr);
  // Past the warning: the number blinks, and the speaker beeps three times as it gets there
  const float an = hot && (now / 250) % 2 ? 0.3f : 1;
  if (hot && !G->was_hot) gg_beep();
  G->was_hot = hot;
  const uint32_t fill = hot ? L.color3 : L.color, needle = hot ? L.color3 : G->own_needle ? G->c_needle : L.color;
  const char *name = L.text && *L.text ? L.text : GG_LABEL[what];  // (the editor's own words, or the value's)
  if (!ok) snprintf(G->num, sizeof(G->num), "--");
  else if (gg_decimals(what)) snprintf(G->num, sizeof(G->num), gg_decimals(what) == 2 ? "%.2f" : "%.1f",
                                       fabsf(val) < 0.05f ? 0.0f : val);  // (no "-0.0")
  else snprintf(G->num, sizeof(G->num), "%d", (int)lroundf(val));
  snprintf(G->lab, sizeof(G->lab), "%s%s", name, gg_demo_on() ? " DEMO" : "");
  const float cx = CX, cy = CY;
  HaloItem *it = G->it;
  for (int j = 0; j < GG_ITEMS; j++) it[j].alpha = 0;
  const float fs = L.font ? L.font->size : 40, fs2 = L.font2 ? L.font2->size : 18;
  switch (look) {
    case GG_DIAL:
    case GG_ARC: {
      const float A0 = -0.75f * HALO_PI, A1 = 0.75f * HALO_PI, R0 = (look == GG_DIAL ? 160 : 170) * k;
      const float w = (look == GG_DIAL ? 10 : 22) * k, af = A0 + (A1 - A0) * frac;
      gg_arc(it[0], cx, cy, R0, w, A0, A1, L.color2, a, v);
      gg_arc(it[1], cx, cy, R0, w, A0, af, fill, a, v);
      if (thr > mn && thr < mx)
        gg_arc(it[2], cx, cy, R0 + w / 2 + 7 * k, 5 * k, A0 + (A1 - A0) * (thr - mn) / (mx - mn), A1, L.color3, a, v);
      if (peak_on) {  // the peak: a short bright stroke across the track
        const float ap = A0 + (A1 - A0) * pfrac;
        gg_arc(it[35], cx, cy, R0, w + 6 * k, ap - 0.012f, ap + 0.012f, 0xFFFFFF, a, v);
      }
      if (look == GG_DIAL) {
        for (int j = 0; j < 9; j++) {  // the ticks: dots inside the arc, the big ones at every other
          const float an = A0 + (A1 - A0) * j / 8, rr = R0 - 24 * k;
          gg_dot(it[3 + j], cx + rr * sinf(an), cy - rr * cosf(an), (j % 2 ? 2.5f : 4.5f) * k, G->c_ticks, a, v);
        }
        const float s = sinf(af), c = cosf(af), r0 = 16 * k, r1 = R0 - 28 * k;
        for (int j = 0; j < GG_NEEDLE; j++) {
          const float q = j / (GG_NEEDLE - 1.0f), rr = r0 + (r1 - r0) * q;
          const float nw = G->needle == GG_N_THIN ? 0.6f : G->needle == GG_N_WIDE ? 1.5f : 1;
          gg_dot(it[12 + j], cx + rr * s, cy - rr * c, (G->needle == GG_N_TAPER ? 7 - 5.5f * q : (5.5f - 2.8f * q) * nw) * k, needle, a, v);
        }
        gg_dot(it[12 + GG_NEEDLE], cx, cy, 13 * k, 0xE8E8E8, a, v);
        gg_text(it[33], L.font, G->num, G->mid1, cx, cy + 0.52f * R0, hot ? L.color3 : G->c_nums, a * an, v);
        gg_text(it[34], L.font2, G->lab, G->mid2, cx, cy + 0.52f * R0 + fs * 0.62f + fs2 * 0.5f, 0x9E9E9E, a, v);
      } else {
        gg_text(it[33], L.font, G->num, G->mid1, cx, cy - fs * 0.1f, hot ? L.color3 : G->c_nums, a * an, v);
        gg_text(it[34], L.font2, G->lab, G->mid2, cx, cy + fs * 0.55f + fs2 * 0.5f, 0x9E9E9E, a, v);
      }
      break;
    }
    case GG_BAR: {
      const float bw = 300 * k, bh = 22 * k, x0 = cx - bw / 2, y = cy + 20 * k;
      gg_bar(it[0], cx, y, bw, bh, L.color2, a, v);
      gg_bar(it[1], x0 + bw * frac / 2, y, fmaxf(bh, bw * frac), bh, fill, frac > 0.002f ? a : 0, v);
      if (thr > mn && thr < mx) gg_bar(it[2], x0 + bw * (thr - mn) / (mx - mn), y, 3 * k, bh + 14 * k, L.color3, a, v);
      gg_text(it[33], L.font, G->num, G->mid1, cx, y - bh / 2 - 12 * k - fs * 0.4f, hot ? L.color3 : G->c_nums, a * an, v);
      gg_text(it[34], L.font2, G->lab, G->mid2, cx, y + bh / 2 + 10 * k + fs2 * 0.5f, 0x9E9E9E, a, v);
      break;
    }
    case GG_SPORT: {  // a real gauge's face: a bezel, the colour sweeping round the scale, numbers, a glowing needle
      const float A0 = -0.75f * HALO_PI, A1 = 0.75f * HALO_PI, RF = 194 * k, RS = 174 * k, ws = 16 * k;
      const float af = A0 + (A1 - A0) * frac, span = mx - mn;
      int n = 0, nc = 0;
      HaloItem &face = it[n++];
      gg_dot(face, cx, cy, RF, G->c_face, a, v);
      gg_arc(it[n++], cx, cy, RF + 4 * k, 8 * k, -HALO_PI, HALO_PI - 0.0001f, G->c_bezel, a, v);  // the bezel
      gg_arc(it[n++], cx, cy, RS, ws, A0, A1, L.color2, a, v);  // the sweep: its track, its colour up to the needle
      if (thr > mn && thr < mx)  // the red zone: the track there in the warning's colour, dimmed
        gg_arc(it[n++], cx, cy, RS, ws, A0 + (A1 - A0) * (thr - mn) / span, A1, L.color3, a * 0.5f, v);
      else it[n++].alpha = 0;
      gg_arc(it[n++], cx, cy, RS, ws, A0, af, fill, a, v);
      // The ticks across the sweep: long at each number, short between; the numbers inside
      const bool kilo = mx >= 1000;
      const float st = gg_step(span), first = ceilf(mn / st - 0.001f) * st;
      const int nl = min(9, (int)floorf((mx - first) / st + 0.001f) + 1);
      for (int j = 0; j < nl; j++) {
        const float q = first + st * j, an = A0 + (A1 - A0) * (q - mn) / span, sn = sinf(an), cs = cosf(an);
        const float r0 = RS - ws / 2 - 14 * k, r1 = RS + ws / 2 + 2 * k, rr = RS - ws / 2 - 38 * k;
        gg_cap(G->cap[nc++], cx + r0 * sn, cy - r0 * cs, cx + r1 * sn, cy - r1 * cs, 2.6f * k, G->c_ticks, a, v);
        snprintf(G->tl[j], sizeof(G->tl[j]), "%g", roundf((kilo ? q / 1000 : q) * 10) / 10);
        gg_text(it[n++], L.font2, G->tl[j], G->mid2, cx + rr * sn, cy - rr * cs, G->c_nums, a, v, &face);
        for (int m = 1; m < 5; m++) {  // the short ones, up to the scale's top
          const float qm = q + st * m / 5;
          if (qm > mx + st * 0.01f || nc >= GG_CAPS - 4) break;
          const float am = A0 + (A1 - A0) * (qm - mn) / span, sm = sinf(am), cm = cosf(am), rm = RS - ws / 2 - 6 * k;
          gg_cap(G->cap[nc++], cx + rm * sm, cy - rm * cm, cx + r1 * sm, cy - r1 * cm, 1.3f * k, G->c_ticks, a * 0.8f, v);
        }
      }
      for (int j = nl; j < 9; j++) it[n++].alpha = 0;
      snprintf(G->lab, sizeof(G->lab), "%s%s%s", name, kilo && name == GG_LABEL[what] ? " x1000" : "", gg_demo_on() ? " DEMO" : "");
      gg_text(it[n++], L.font, G->num, G->mid1, cx, cy + 0.56f * RF, hot ? L.color3 : G->c_nums, a * an, v, &face);
      gg_text(it[n++], L.font2, G->lab, G->mid2, cx, cy + 0.56f * RF + fs * 0.55f + fs2 * 0.45f, 0x9E9E9E, a, v, &face);
      G->nsplit = n;  // over the needle: the hub
      // The needle: a faint wide glow, the needle, a bright core, from a short tail behind the hub to the sweep
      const float s = sinf(af), c = cosf(af), t0 = -26 * k, t1 = RS + ws / 2;
      for (int j = nc; j < GG_CAPS - 4; j++) gg_cap(G->cap[j], 0, 0, 0, 0, 0, 0, 0, v);
      nc = GG_CAPS - 4;
      {  // the peak: a white stroke across the sweep
        const float ap = A0 + (A1 - A0) * pfrac, ps = sinf(ap), pc = cosf(ap), p0 = RS - ws / 2 - 4 * k, p1 = RS + ws / 2 + 4 * k;
        gg_cap(G->cap[nc++], cx + p0 * ps, cy - p0 * pc, cx + p1 * ps, cy - p1 * pc, 2.4f * k, 0xFFFFFF, peak_on ? a : 0, v);
      }
      // its shape: a line (with a bright core), thin, wide, or tapered (wide at the hub, a point at the tip)
      const float hw = G->needle == GG_N_THIN ? 1.8f : G->needle == GG_N_WIDE ? 6 : G->needle == GG_N_TAPER ? 7 : 3.6f;
      const float tm = G->needle == GG_N_TAPER ? 0.45f : 1;  // (tapered: the wide part to here, then a thinner one)
      gg_cap(G->cap[nc++], cx + t0 * s, cy - t0 * c, cx + t1 * s, cy - t1 * c, (hw + 5.5f) * k, needle,
             G->glow ? a * 0.22f : 0, v);
      gg_cap(G->cap[nc++], cx + t0 * s, cy - t0 * c, cx + (t0 + (t1 - t0) * tm) * s, cy - (t0 + (t1 - t0) * tm) * c, hw * k,
             needle, a, v);
      if (G->needle == GG_N_TAPER)
        gg_cap(G->cap[nc++], cx + t0 * s, cy - t0 * c, cx + t1 * s, cy - t1 * c, 2.2f * k, needle, a, v);
      else
        gg_cap(G->cap[nc++], cx + 30 * k * s, cy - 30 * k * c, cx + (t1 - 6 * k) * s, cy - (t1 - 6 * k) * c, 1.1f * k,
               0xFFFFFF, G->needle == GG_N_LINE ? a * 0.55f : 0, v);
      gg_dot(it[n++], cx, cy, 24 * k, 0x2C2C2C, a, v);  // the hub
      gg_dot(it[n++], cx, cy, 17 * k, 0x0A0A0A, a, v);
      break;
    }
    default: {  // the number alone: its words above
      gg_text(it[34], L.font2, G->lab, G->mid2, cx, cy - fs * 0.5f - fs2 * 0.6f, 0x9E9E9E, a, v);
      gg_text(it[33], L.font, G->num, G->mid1, cx, cy, hot ? L.color3 : L.color, a * an, v);
      break;
    }
  }
  for (int j = 0; j < GG_ITEMS; j++) {
    if (it[j].alpha <= 0 && it[j].shown) halo_view_commit(it[j], v);  // (gone this frame: off the screen)
    box_add(R.box, it[j]);
  }
  R.ax = cx + L.dx, R.ay = cy + L.dy;
}

static void gg_draw(const FaceScreen &S, int i) {
  const GgRun *G = S.run[i].gg;
  if (!G) return;
  if (!G->nsplit) {
    for (int j = 0; j < GG_ITEMS; j++) halo_item_draw(G->it[j]);
    return;
  }
  for (int j = 0; j < G->nsplit; j++) halo_item_draw(G->it[j]);  // Sport: the face, the sweep, the numbers
  for (int j = 0; j < GG_CAPS; j++) gg_cap_draw(G->cap[j]);       // the ticks, the needle
  for (int j = G->nsplit; j < GG_ITEMS; j++) halo_item_draw(G->it[j]);  // the hub
}
