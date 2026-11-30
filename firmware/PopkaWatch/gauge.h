// gauge.h — a car's gauges (FL_GAUGE): what it shows (p2 % 16: GG_RPM …, can.h), its look (p2 / 16): a dial with
// ticks and a needle, an arc, a bar, or just the number; the scale's top (p; its bottom — GG_MIN), the warning from
// p3 (0 — none): the fill and the number turn color3 there, and the dial and the arc show the zone. The accent —
// color, the track — color2; the number in the layer's font, the words in its second font; size k, moved by dx, dy.
// The numbers come over CAN (can.h); until the car answers — made-up ones, so the needles move in the editor and on the
// desk. Included from face.h.
#pragma once
#include "can.h"

#define GG_ITEMS 36
#define GG_NEEDLE 20  // the needle: circles from the hub to the tip, thinner and thinner
enum : uint8_t { GG_DIAL, GG_ARC, GG_BAR, GG_NUMBER };
static const float GG_MIN[GG_N] = {0, 0, 40, 40, -20, 10, 0, -1, 0};
static const float GG_MAX[GG_N] = {8000, 260, 130, 150, 80, 16, 100, 2, 100};
static const char *const GG_LABEL[GG_N] = {"RPM", "KM/H", "COOLANT \xC2\xB0" "C", "OIL \xC2\xB0" "C", "INTAKE \xC2\xB0" "C",
                                           "BATTERY V", "THROTTLE %", "BOOST BAR", "FUEL %"};

struct GgRun {
  HaloItem it[GG_ITEMS];
  char num[12], lab[28];
  float shown = 0;  // the needle's value (it follows the real one smoothly)
  bool has = false;  // (no NAN: the build's fast math takes isnan for false)
  uint32_t t = 0;
  float mid1 = 0, mid2 = 0;
};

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
  if (gg_demo_on()) return *v = gg_demo(what, halo_ms() / 1000.0f), true;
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
}

static void gg_text(HaloItem &it, const HaloFont *f, const char *s, float mid, float x, float y, uint32_t c, float a,
                    const HaloView &v) {
  it.kind = HI_TEXT, it.font = f, it.text = s, it.align = 1, it.spacing = 0, it.color = c, it.scale = 1;
  it.x = x, it.y = f ? y + (f->line / 2.0f - mid) : y, it.alpha = f ? a : 0, it.on = &halo_black, it.on_black = true;
  halo_view_commit(it, v);
}
static void gg_arc(HaloItem &it, float cx, float cy, float r, float w, float a0, float a1, uint32_t c, float a,
                   const HaloView &v) {
  it.kind = HI_ARC, it.x = cx, it.y = cy, it.r = r, it.w = w, it.a0 = a0, it.a1 = a1, it.color = c, it.scale = 1;
  it.alpha = a1 - a0 > 0.004f ? a : 0, it.on_black = true, it.on = nullptr;
  halo_view_commit(it, v);
}
static void gg_dot(HaloItem &it, float x, float y, float r, uint32_t c, float a, const HaloView &v) {
  it.kind = HI_CIRCLE, it.x = x, it.y = y, it.r = r, it.color = c, it.scale = 1, it.alpha = a, it.on_black = true;
  it.on = nullptr;
  halo_view_commit(it, v);
}
static void gg_bar(HaloItem &it, float x, float y, float w, float h, uint32_t c, float a, const HaloView &v) {
  it.kind = HI_RRECT, it.x = x, it.y = y, it.w = w, it.h = h, it.r = fminf(w, h) / 2, it.color = c, it.scale = 1;
  it.alpha = w > 0.5f ? a : 0, it.on_black = true, it.on = nullptr;
  halo_view_commit(it, v);
}

static void gg_layout(const FaceScreen &S, int i, float a, const HaloView &v0) {
  const FaceLayer &L = S.layers[i];
  FaceRun &R = S.run[i];
  GgRun *G = R.gg;
  R.box[0] = R.box[1] = 0, R.box[2] = R.box[3] = -1;
  if (!G) return;
  const int what = constrain((int)L.p2 % 16, 0, GG_N - 1), look = constrain((int)L.p2 / 16, 0, 3);
  cn_want |= 1u << what;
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
  const bool hot = thr > 0 && ok && val >= thr;
  const uint32_t fill = hot ? L.color3 : L.color;
  if (!ok) snprintf(G->num, sizeof(G->num), "--");
  else if (what == GG_VOLTS || what == GG_BOOST) snprintf(G->num, sizeof(G->num), "%.1f", val);
  else snprintf(G->num, sizeof(G->num), "%d", (int)lroundf(val));
  snprintf(G->lab, sizeof(G->lab), "%s%s", GG_LABEL[what], gg_demo_on() ? " DEMO" : "");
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
      if (look == GG_DIAL) {
        for (int j = 0; j < 9; j++) {  // the ticks: dots inside the arc, the big ones at every other
          const float an = A0 + (A1 - A0) * j / 8, rr = R0 - 24 * k;
          gg_dot(it[3 + j], cx + rr * sinf(an), cy - rr * cosf(an), (j % 2 ? 2.5f : 4.5f) * k, 0xB8B8B8, a, v);
        }
        const float s = sinf(af), c = cosf(af), r0 = 16 * k, r1 = R0 - 28 * k;
        for (int j = 0; j < GG_NEEDLE; j++) {
          const float q = j / (GG_NEEDLE - 1.0f), rr = r0 + (r1 - r0) * q;
          gg_dot(it[12 + j], cx + rr * s, cy - rr * c, (5.5f - 2.8f * q) * k, fill, a, v);
        }
        gg_dot(it[12 + GG_NEEDLE], cx, cy, 13 * k, 0xE8E8E8, a, v);
        gg_text(it[33], L.font, G->num, G->mid1, cx, cy + 0.52f * R0, hot ? L.color3 : 0xFFFFFF, a, v);
        gg_text(it[34], L.font2, G->lab, G->mid2, cx, cy + 0.52f * R0 + fs * 0.62f + fs2 * 0.5f, 0x9E9E9E, a, v);
      } else {
        gg_text(it[33], L.font, G->num, G->mid1, cx, cy - fs * 0.1f, hot ? L.color3 : 0xFFFFFF, a, v);
        gg_text(it[34], L.font2, G->lab, G->mid2, cx, cy + fs * 0.55f + fs2 * 0.5f, 0x9E9E9E, a, v);
      }
      break;
    }
    case GG_BAR: {
      const float bw = 300 * k, bh = 22 * k, x0 = cx - bw / 2, y = cy + 20 * k;
      gg_bar(it[0], cx, y, bw, bh, L.color2, a, v);
      gg_bar(it[1], x0 + bw * frac / 2, y, fmaxf(bh, bw * frac), bh, fill, frac > 0.002f ? a : 0, v);
      if (thr > mn && thr < mx) gg_bar(it[2], x0 + bw * (thr - mn) / (mx - mn), y, 3 * k, bh + 14 * k, L.color3, a, v);
      gg_text(it[33], L.font, G->num, G->mid1, cx, y - bh / 2 - 12 * k - fs * 0.4f, hot ? L.color3 : 0xFFFFFF, a, v);
      gg_text(it[34], L.font2, G->lab, G->mid2, cx, y + bh / 2 + 10 * k + fs2 * 0.5f, 0x9E9E9E, a, v);
      break;
    }
    default: {  // the number alone: its words above
      gg_text(it[34], L.font2, G->lab, G->mid2, cx, cy - fs * 0.5f - fs2 * 0.6f, 0x9E9E9E, a, v);
      gg_text(it[33], L.font, G->num, G->mid1, cx, cy, hot ? L.color3 : L.color, a, v);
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
  for (int j = 0; j < GG_ITEMS; j++) halo_item_draw(G->it[j]);
}
