// CARDPUTER KIT - комбайн для M5Stack Cardputer-Adv (запуск через M5Launcher).
// Модули: Wi-Fi (скан, пароли, QR), Bluetooth LE, уровень/движение (IMU),
// звук (микрофон, запись, пианино), ИК-пульт, заметки, файлы SD, система.

#include <FS.h>
#include <SD.h>
#include <M5Cardputer.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <SPI.h>
#include <USB.h>
#include <USBHIDKeyboard.h>
#include <USBHIDMouse.h>
#include <USBMSC.h>
#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <time.h>
#include <math.h>
#include <vector>
#include <type_traits>
#include <algorithm>
#include <esp_partition.h>
#include <esp_ota_ops.h>
#include <esp_flash.h>
#include <esp_system.h>
#include <qrcodegen.h>

#define KIT_VERSION "3.0"
#define IR_PIN 44
#define IR_LEDC_CH 2
#define SD_SCK 40
#define SD_MISO 39
#define SD_MOSI 14
#define SD_CS 12

// =====================================================================
//  Цвета и тема
// =====================================================================

static constexpr uint16_t mkc(uint8_t r, uint8_t g, uint8_t b) {
  return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}
static const uint16_t C_BG = mkc(8, 10, 18);
static const uint16_t C_PANEL = mkc(22, 26, 42);
static const uint16_t C_PANEL2 = mkc(38, 44, 68);
static const uint16_t C_TEXT = mkc(236, 240, 252);
static const uint16_t C_DIM = mkc(128, 136, 168);
static const uint16_t C_OK = mkc(70, 214, 128);
static const uint16_t C_BAD = mkc(240, 84, 96);
static const uint16_t C_WARN = mkc(250, 190, 64);

struct Theme { const char *name; uint16_t c; };
static const Theme THEMES[] = {
  {"Cyan", mkc(40, 200, 240)},  {"Green", mkc(70, 214, 128)}, {"Amber", mkc(250, 170, 40)},
  {"Pink", mkc(250, 100, 170)}, {"Violet", mkc(150, 120, 250)}, {"Red", mkc(240, 84, 96)},
  {"Lime", mkc(190, 230, 60)},  {"Sky", mkc(110, 160, 255)}};
static const int THEME_N = 8;

struct Settings {
  uint8_t bright = 120, vol = 160, theme = 0, dim = 1;
  bool flip = false, click = false;
  int8_t tz = 3;
};
static Settings S;
static const uint16_t DIM_S[] = {0, 15, 30, 60, 120, 300};
static const char *DIM_N[] = {"Off", "15 s", "30 s", "1 min", "2 min", "5 min"};
static const int DIM_COUNT = 6;

#define ACC (THEMES[S.theme].c)

static uint16_t shade(uint16_t c, int pct) {
  int r = (c >> 11) & 31, g = (c >> 5) & 63, b = c & 31;
  r = r * pct / 100; g = g * pct / 100; b = b * pct / 100;
  if (r > 31) r = 31;
  if (g > 63) g = 63;
  if (b > 31) b = 31;
  return (uint16_t)((r << 11) | (g << 5) | b);
}

static int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

// =====================================================================
//  Глобальное состояние
// =====================================================================

static M5Canvas cv(&M5Cardputer.Display);
static Preferences pf;
static bool micActive = false;
static bool sdOk = false;

static void loadSettings() {
  S.bright = pf.getUChar("bri", 120);
  S.vol = pf.getUChar("vol", 160);
  S.theme = pf.getUChar("thm", 0);
  S.dim = pf.getUChar("dim", 1);
  S.flip = pf.getBool("flip", false);
  S.click = pf.getBool("clk2", false);
  S.tz = pf.getChar("tz", 3);
  if (S.theme >= THEME_N) S.theme = 0;
  if (S.dim >= DIM_COUNT) S.dim = 1;
  if (S.bright < 8) S.bright = 8;
}

static void saveSettings() {
  pf.putUChar("bri", S.bright);
  pf.putUChar("vol", S.vol);
  pf.putUChar("thm", S.theme);
  pf.putUChar("dim", S.dim);
  pf.putBool("flip", S.flip);
  pf.putBool("clk2", S.click);
  pf.putChar("tz", S.tz);
}

static void applySettings() {
  M5Cardputer.Display.setBrightness(S.bright);
  M5.Speaker.setVolume(S.vol);
}

// =====================================================================
//  Клавиатура
// =====================================================================

struct Ev {
  bool any = false, up = false, down = false, left = false, right = false;
  bool enter = false, back = false, del = false, tab = false;
  String chars;
  bool nav() const { return up || down || left || right; }
};

static uint32_t lastAct = 0, heldSince = 0, lastRep = 0;
static bool dimmed = false;
static Ev lastEv;

static void wake() {
  lastAct = millis();
  if (dimmed) {
    dimmed = false;
    M5Cardputer.Display.setBrightness(S.bright);
  }
}

static void tickIdle() {
  uint32_t d = DIM_S[S.dim];
  if (d && !dimmed && millis() - lastAct > d * 1000UL) {
    dimmed = true;
    M5Cardputer.Display.setBrightness(4);
  }
}

// Возвращает событие нажатия (any=true) либо пустое событие.
// Стрелки: ; вверх, . вниз, , влево, / вправо. Назад: ` или Del. Tab - отмена в окнах ввода.
static Ev pollKeys() {
  M5Cardputer.update();
  Ev e;
  uint32_t now = millis();
  bool pressed = M5Cardputer.Keyboard.isPressed();
  if (M5Cardputer.Keyboard.isChange() && pressed) {
    auto &st = M5Cardputer.Keyboard.keysState();
    e.any = true;
    e.enter = st.enter;
    e.del = st.del;
    e.tab = st.tab;
    bool sp = false;
    for (char c : st.word) {
      if (c == ' ') sp = true;
      e.chars += c;
      if (!st.fn) {
        if (c == ';') e.up = true;
        else if (c == '.') e.down = true;
        else if (c == ',') e.left = true;
        else if (c == '/') e.right = true;
        else if (c == '`') e.back = true;
      }
    }
    if (st.space && !sp) e.chars += ' ';
    bool wasDim = dimmed;
    wake();
    if (wasDim) return Ev();  // первое нажатие только будит экран
    heldSince = lastRep = now;
    lastEv = e;
    if (S.click && !micActive) M5.Speaker.tone(3000, 8);
    return e;
  }
  if (pressed && lastEv.any && (lastEv.nav() || lastEv.del)) {
    if (now - heldSince > 400 && now - lastRep > 90) {  // автоповтор
      lastRep = now;
      wake();
      return lastEv;
    }
  } else if (!pressed) {
    lastEv = Ev();
  }
  tickIdle();
  return e;
}

static bool isBack(const Ev &e) { return e.back || e.del; }

// =====================================================================
//  Рисование: базовые функции
// =====================================================================

enum { A_L = 0, A_C, A_R, A_ML, A_MC, A_MR };

static void setF(int f) {
  if (f == 0) cv.setFont(&fonts::Font0);
  else if (f == 4) cv.setFont(&fonts::Font4);
  else cv.setFont(&fonts::Font2);
}

static void txt(const String &s, int x, int y, uint16_t col, int f = 2, int a = A_L) {
  setF(f);
  switch (a) {
    case A_C: cv.setTextDatum(top_center); break;
    case A_R: cv.setTextDatum(top_right); break;
    case A_ML: cv.setTextDatum(middle_left); break;
    case A_MC: cv.setTextDatum(middle_center); break;
    case A_MR: cv.setTextDatum(middle_right); break;
    default: cv.setTextDatum(top_left); break;
  }
  cv.setTextColor(col);
  cv.drawString(s, x, y);
}

static String fit(const String &s, int maxW, int f = 2) {
  setF(f);
  if (cv.textWidth(s.c_str()) <= maxW) return s;
  String t = s;
  while (t.length() > 1 && cv.textWidth((t + "~").c_str()) > maxW) t.remove(t.length() - 1);
  return t + "~";
}

static void present() {
  uint16_t *px = (uint16_t *)cv.getBuffer();
  if (S.flip) std::reverse(px, px + 240 * 135);
  cv.pushSprite(0, 0);
  if (S.flip) std::reverse(px, px + 240 * 135);  // вернуть, кадр может использоваться дальше
}

// ---- батарея, время ----

static int batPct = -1, batMv = 0;
static bool batChg = false;
static uint32_t batAt = 0;

static void batRefresh(bool force = false) {
  if (!force && batAt && millis() - batAt < 3000) return;
  batAt = millis();
  batPct = M5.Power.getBatteryLevel();
  batMv = M5.Power.getBatteryVoltage();
  batChg = ((int)M5.Power.isCharging() == 1);
}

static bool haveTime(struct tm &t) { return getLocalTime(&t, 0) && t.tm_year > 120; }

static void drawBattery(int x, int y) {
  batRefresh();
  cv.drawRoundRect(x, y, 20, 10, 2, C_DIM);
  cv.fillRect(x + 20, y + 3, 2, 4, C_DIM);
  if (batPct >= 0 && batPct <= 100) {
    uint16_t c = batPct > 40 ? C_OK : (batPct > 15 ? C_WARN : C_BAD);
    int w = (16 * batPct) / 100;
    if (w < 1) w = 1;
    cv.fillRect(x + 2, y + 2, w, 6, c);
  } else {
    txt("?", x + 10, y + 5, C_DIM, 0, A_MC);
  }
  if (batChg) {  // молния
    cv.drawLine(x + 11, y + 1, x + 8, y + 5, C_TEXT);
    cv.drawLine(x + 8, y + 5, x + 12, y + 5, C_TEXT);
    cv.drawLine(x + 12, y + 5, x + 9, y + 9, C_TEXT);
  }
}

static void drawWifiGlyph(int cx, int cy, uint16_t col) {
  cv.fillArc(cx, cy, 2, 4, 225, 315, col);
  cv.fillArc(cx, cy, 6, 8, 225, 315, col);
  cv.fillCircle(cx, cy, 1, col);
}

static void header(const char *title) {
  cv.fillSprite(C_BG);
  cv.fillRect(0, 0, 240, 18, C_PANEL);
  cv.fillRect(0, 18, 240, 1, shade(ACC, 60));
  txt(title, 6, 1, ACC, 2, A_L);
  drawBattery(214, 4);
  int x = 206;
  if (batPct >= 0 && batPct <= 100) {
    char b[8];
    snprintf(b, sizeof b, "%d%%", batPct);
    setF(0);
    int w = cv.textWidth(b);
    txt(b, 210 - w, 5, C_DIM, 0, A_L);
    x = 210 - w - 6;
  }
  static uint32_t tAt = 0;
  static char tbuf[8] = "";
  if (millis() - tAt > 1000 || !tAt) {
    tAt = millis();
    struct tm t;
    if (haveTime(t)) snprintf(tbuf, sizeof tbuf, "%02d:%02d", t.tm_hour, t.tm_min);
    else tbuf[0] = 0;
  }
  if (tbuf[0]) {
    txt(tbuf, x, 5, C_TEXT, 0, A_R);
    x -= 36;
  }
  if (WiFi.status() == WL_CONNECTED) drawWifiGlyph(x - 4, 12, C_OK);
}

static void footer(const char *hint) {
  cv.fillRect(0, 121, 240, 14, C_PANEL);
  txt(hint, 120, 124, C_DIM, 0, A_C);
}

static void rowBG(int y, bool sel) {
  if (sel) {
    cv.fillRoundRect(3, y, 226, 15, 3, shade(ACC, 38));
    cv.fillRect(3, y + 2, 2, 11, ACC);
  }
}

static void scrollbar(int total, int top, int visible, int y0, int h) {
  if (total <= visible) return;
  cv.fillRect(234, y0, 3, h, C_PANEL2);
  int bh = h * visible / total;
  if (bh < 6) bh = 6;
  int by = y0 + (h - bh) * top / (total - visible);
  cv.fillRect(234, by, 3, bh, ACC);
}

static void drawTabs(const char *const *names, int n, int sel) {
  int w = 232 / n;
  for (int i = 0; i < n; i++) {
    int x = 4 + i * w;
    if (i == sel) {
      cv.fillRoundRect(x, 21, w - 3, 13, 4, shade(ACC, 45));
      txt(names[i], x + (w - 3) / 2, 22, ACC, 0, A_C);
    } else {
      cv.fillRoundRect(x, 21, w - 3, 13, 4, C_PANEL);
      txt(names[i], x + (w - 3) / 2, 22, C_DIM, 0, A_C);
    }
  }
}

// дуговой индикатор 270 градусов, pct 0..100
static void arcGauge(int cx, int cy, int r0, int r1, int pct, uint16_t col) {
  cv.fillArc(cx, cy, r0, r1, 135, 360, C_PANEL2);
  cv.fillArc(cx, cy, r0, r1, 0, 45, C_PANEL2);
  int sweep = 270 * clampi(pct, 0, 100) / 100;
  if (sweep <= 0) return;
  int end = 135 + sweep;
  if (end <= 360) {
    cv.fillArc(cx, cy, r0, r1, 135, end, col);
  } else {
    cv.fillArc(cx, cy, r0, r1, 135, 360, col);
    cv.fillArc(cx, cy, r0, r1, 0, end - 360, col);
  }
}

static void drawSignal(int x, int y, int rssi, uint16_t col) {
  int n = rssi > -55 ? 4 : (rssi > -67 ? 3 : (rssi > -77 ? 2 : (rssi > -88 ? 1 : 0)));
  for (int i = 0; i < 4; i++) {
    int h = 3 + i * 2;
    cv.fillRect(x + i * 4, y + 9 - h, 3, h, i < n ? col : C_PANEL2);
  }
}

// ---- иконки главного меню (id 0..7) ----

static void drawIcon(int id, int cx, int cy, uint16_t col) {
  switch (id) {
    case 0:  // Wi-Fi
      cv.fillArc(cx, cy + 8, 3, 5, 225, 315, col);
      cv.fillArc(cx, cy + 8, 8, 10, 225, 315, col);
      cv.fillArc(cx, cy + 8, 13, 15, 225, 315, col);
      cv.fillCircle(cx, cy + 8, 2, col);
      break;
    case 1:  // Bluetooth
      cv.drawLine(cx, cy - 10, cx, cy + 10, col);
      cv.drawLine(cx, cy - 10, cx + 6, cy - 4, col);
      cv.drawLine(cx + 6, cy - 4, cx - 6, cy + 6, col);
      cv.drawLine(cx, cy + 10, cx + 6, cy + 4, col);
      cv.drawLine(cx + 6, cy + 4, cx - 6, cy - 6, col);
      break;
    case 2:  // уровень
      cv.drawCircle(cx, cy, 11, col);
      cv.drawLine(cx - 11, cy, cx + 11, cy, shade(col, 50));
      cv.drawLine(cx, cy - 11, cx, cy + 11, shade(col, 50));
      cv.fillCircle(cx + 3, cy - 3, 3, col);
      break;
    case 3:  // микрофон
      cv.fillRoundRect(cx - 3, cy - 10, 7, 13, 3, col);
      cv.fillArc(cx, cy - 1, 6, 8, 0, 180, col);
      cv.drawLine(cx, cy + 7, cx, cy + 10, col);
      cv.drawLine(cx - 4, cy + 10, cx + 4, cy + 10, col);
      break;
    case 4:  // ИК-пульт
      cv.drawRoundRect(cx - 6, cy - 11, 12, 22, 3, col);
      cv.fillCircle(cx, cy - 6, 2, col);
      for (int i = 0; i < 3; i++) cv.fillRect(cx - 3, cy - 1 + i * 4, 6, 2, col);
      break;
    case 5:  // заметки
      cv.drawRoundRect(cx - 8, cy - 10, 16, 20, 2, col);
      for (int i = 0; i < 4; i++) cv.drawLine(cx - 5, cy - 5 + i * 4, cx + 5, cy - 5 + i * 4, col);
      break;
    case 6:  // файлы
      cv.fillRoundRect(cx - 10, cy - 6, 20, 14, 2, col);
      cv.fillRoundRect(cx - 10, cy - 9, 9, 5, 1, col);
      break;
    case 8:  // точка доступа: вышка и волны
      cv.fillCircle(cx, cy - 2, 3, col);
      cv.fillArc(cx, cy - 2, 6, 8, 135, 225, col);
      cv.fillArc(cx, cy - 2, 6, 8, 315, 360, col);
      cv.fillArc(cx, cy - 2, 6, 8, 0, 45, col);
      cv.fillArc(cx, cy - 2, 11, 13, 135, 225, col);
      cv.fillArc(cx, cy - 2, 11, 13, 315, 360, col);
      cv.fillArc(cx, cy - 2, 11, 13, 0, 45, col);
      cv.drawLine(cx, cy, cx - 4, cy + 11, col);
      cv.drawLine(cx, cy, cx + 4, cy + 11, col);
      break;
    case 9:  // USB: трезубец
      cv.drawLine(cx - 10, cy, cx + 8, cy, col);
      cv.drawLine(cx - 10, cy + 1, cx + 8, cy + 1, col);
      cv.fillCircle(cx - 11, cy, 3, col);
      cv.drawLine(cx - 3, cy, cx + 1, cy - 7, col);
      cv.drawLine(cx + 1, cy - 7, cx + 6, cy - 7, col);
      cv.fillRect(cx + 6, cy - 9, 4, 4, col);
      cv.drawLine(cx + 1, cy, cx + 5, cy + 6, col);
      cv.fillCircle(cx + 7, cy + 6, 2, col);
      cv.fillTriangle(cx + 8, cy - 3, cx + 8, cy + 4, cx + 13, cy, col);
      break;
    case 11:  // Tools: часы
      cv.drawCircle(cx, cy, 11, col);
      cv.drawCircle(cx, cy, 10, col);
      cv.drawLine(cx, cy, cx, cy - 7, col);
      cv.drawLine(cx, cy, cx + 5, cy + 3, col);
      cv.fillCircle(cx, cy, 2, col);
      break;
    case 12:  // GPIO: разъём с пинами
      cv.drawRoundRect(cx - 12, cy - 8, 24, 16, 3, col);
      for (int r = 0; r < 2; r++)
        for (int c2 = 0; c2 < 4; c2++) cv.fillCircle(cx - 8 + c2 * 5 + 1, cy - 3 + r * 6, 1, col);
      cv.drawFastVLine(cx - 6, cy - 12, 4, col);
      cv.drawFastVLine(cx + 4, cy - 12, 4, col);
      break;
    case 10:  // Apps: четыре плитки
      cv.fillRoundRect(cx - 11, cy - 11, 10, 10, 2, col);
      cv.drawRoundRect(cx + 1, cy - 11, 10, 10, 2, col);
      cv.drawRoundRect(cx - 11, cy + 1, 10, 10, 2, col);
      cv.fillRoundRect(cx + 1, cy + 1, 10, 10, 2, col);
      break;
    default:  // система (шестерня)
      for (int i = 0; i < 8; i++) {
        float a = i * 0.785398f;
        cv.drawLine(cx + (int)(7 * cosf(a)), cy + (int)(7 * sinf(a)), cx + (int)(11 * cosf(a)),
                    cy + (int)(11 * sinf(a)), col);
      }
      cv.drawCircle(cx, cy, 7, col);
      cv.drawCircle(cx, cy, 3, col);
      break;
  }
}

// =====================================================================
//  Диалоги
// =====================================================================

static void beep(float f, uint32_t ms) { M5.Speaker.tone(f, ms); }

static float easeOut(float t) {
  if (t <= 0) return 0;
  if (t >= 1) return 1;
  float u = 1 - t;
  return 1 - u * u * u;
}

// плавное приближение к цели; dt в мс, 35 мс - половина пути
static float smoothTo(float cur, float tgt, float dt) {
  float k = 1.0f - powf(0.5f, dt / 35.0f);
  float r = cur + (tgt - cur) * k;
  return fabsf(tgt - r) < 0.01f ? tgt : r;
}

// ---- снимок фона под окном: нужен, чтобы окно росло и сжималось ----
struct Snap { uint16_t *d; int x, y, w, h; };

static Snap snapTake(int x, int y, int w, int h) {
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x + w > 240) w = 240 - x;
  if (y + h > 135) h = 135 - y;
  Snap s = {nullptr, x, y, w, h};
  if (w <= 0 || h <= 0) return s;
  s.d = (uint16_t *)malloc((size_t)w * h * 2);
  if (!s.d) return s;
  uint16_t *px = (uint16_t *)cv.getBuffer();
  for (int r = 0; r < h; r++) memcpy(s.d + r * w, px + (y + r) * 240 + x, w * 2);
  return s;
}

static void snapPut(const Snap &s) {
  if (!s.d) return;
  uint16_t *px = (uint16_t *)cv.getBuffer();
  for (int r = 0; r < s.h; r++) memcpy(px + (s.y + r) * 240 + s.x, s.d + r * s.w, s.w * 2);
}

static void snapFree(Snap &s) {
  free(s.d);
  s.d = nullptr;
}

// окно растёт из центра (open) или сжимается к центру
static void winAnim(const Snap &bg, int x, int y, int w, int h, bool open, uint16_t fill, uint16_t edge) {
  if (!bg.d) return;
  const int F = 6;
  for (int f = 1; f <= F; f++) {
    float p = open ? easeOut(f / (float)F) : 1.0f - easeOut(f / (float)F) * 0.98f;
    if (!open && f == F) p = 0;
    snapPut(bg);
    int cw = (int)(w * p), ch = (int)(h * p);
    if (cw >= 10 && ch >= 8) {
      int cx = x + (w - cw) / 2, cy = y + (h - ch) / 2;
      cv.fillRoundRect(cx + 3, cy + 3, cw, ch, 8, C_BG);
      cv.fillRoundRect(cx, cy, cw, ch, 8, fill);
      cv.drawRoundRect(cx, cy, cw, ch, 8, edge);
    }
    present();
    delay(8);
  }
  if (!open) snapPut(bg);
}

static void toast(const String &msg, uint16_t col = 0, uint32_t ms = 1100) {
  if (!col) col = ACC;
  setF(2);
  int w = cv.textWidth(msg.c_str()) + 24;
  if (w > 224) w = 224;
  int x = (240 - w) / 2, y = 52;
  Snap bg = snapTake(x, y, w + 4, 36);
  winAnim(bg, x, y, w, 32, true, C_PANEL2, col);
  cv.fillRoundRect(x + 2, y + 2, w, 32, 8, C_BG);
  cv.fillRoundRect(x, y, w, 32, 8, C_PANEL2);
  cv.drawRoundRect(x, y, w, 32, 8, col);
  txt(fit(msg, w - 12), 120, y + 16, C_TEXT, 2, A_MC);
  present();
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    pollKeys();
    delay(10);
  }
  winAnim(bg, x, y, w, 32, false, C_PANEL2, col);
  snapFree(bg);
}

static int popup(const char *title, const std::vector<String> &items, int sel = 0) {
  int n = items.size();
  if (n == 0) return -1;
  int h = 22 + n * 16 + 6;
  if (h > 118) h = 118;
  int vis = (h - 28) / 16;
  int top = 0;
  int w = 190, x = 25, y = (135 - h) / 2;
  Snap bg = snapTake(x, y, w + 4, h + 4);
  winAnim(bg, x, y, w, h, true, C_PANEL, ACC);
  if (sel >= vis) top = sel - vis + 1;
  float selF = sel, topF = top;
  uint32_t last = millis();
  int result = -2;
  while (result == -2) {
    Ev e = pollKeys();
    if (e.any) {
      if (e.up) sel = (sel + n - 1) % n;
      else if (e.down) sel = (sel + 1) % n;
      else if (e.enter) result = sel;
      else if (isBack(e)) result = -1;
    }
    if (sel < top) top = sel;
    if (sel >= top + vis) top = sel - vis + 1;
    uint32_t now = millis();
    float dt = (float)(now - last);
    if (dt > 80) dt = 80;
    last = now;
    selF = smoothTo(selF, (float)sel, dt);
    topF = smoothTo(topF, (float)top, dt);
    cv.fillRoundRect(x + 3, y + 3, w, h, 8, C_BG);
    cv.fillRoundRect(x, y, w, h, 8, C_PANEL);
    cv.drawRoundRect(x, y, w, h, 8, ACC);
    txt(title, 120, y + 4, ACC, 2, A_C);
    cv.setClipRect(x + 3, y + 22, w - 6, vis * 16 + 3);
    int hy = y + 24 + (int)lroundf((selF - topF) * 16);
    cv.fillRoundRect(x + 5, hy, w - 10, 15, 3, shade(ACC, 38));
    cv.fillRect(x + 5, hy + 2, 2, 11, ACC);
    for (int i = 0; i < n; i++) {
      int ry = y + 24 + (int)lroundf((i - topF) * 16);
      if (ry < y + 8 || ry > y + h) continue;
      float near = 1.0f - fabsf(i - selF);
      int dx = near > 0 ? (int)lroundf(near * 4) : 0;
      txt(fit(items[i], w - 30), x + 12 + dx, ry, near > 0.5f ? C_TEXT : C_DIM, 2, A_L);
    }
    cv.clearClipRect();
    if (n > vis) {
      int bh = (h - 30) * vis / n;
      if (bh < 6) bh = 6;
      int by = y + 24 + (int)((h - 30 - bh) * topF / (float)(n - vis));
      cv.fillRoundRect(x + w - 6, by, 2, bh, 1, C_DIM);
    }
    present();
    delay(8);
  }
  winAnim(bg, x, y, w, h, false, C_PANEL, ACC);
  snapFree(bg);
  return result;
}

static bool confirmBox(const char *q) { return popup(q, {"No", "Yes"}, 0) == 1; }

static void infoCard(const char *title, const std::vector<String> &lines) {
  int h = 24 + lines.size() * 13 + 18;
  if (h > 125) h = 125;
  int y = (135 - h) / 2;
  Snap bg = snapTake(10, y, 224, h + 4);
  winAnim(bg, 10, y, 220, h, true, C_PANEL, ACC);
  while (true) {
    Ev e = pollKeys();
    if (e.any) break;
    cv.fillRoundRect(13, y + 3, 220, h, 8, C_BG);
    cv.fillRoundRect(10, y, 220, h, 8, C_PANEL);
    cv.drawRoundRect(10, y, 220, h, 8, ACC);
    txt(title, 120, y + 4, ACC, 2, A_C);
    for (size_t i = 0; i < lines.size(); i++) txt(fit(lines[i], 206, 0), 18, y + 24 + i * 13, C_TEXT, 0, A_L);
    txt("any key", 120, y + h - 12, C_DIM, 0, A_C);
    present();
    delay(20);
  }
  winAnim(bg, 10, y, 220, h, false, C_PANEL, ACC);
  snapFree(bg);
}

// mode: 0 любой текст, 1 hex, 2 имя (буквы, цифры, пробел, - _ .)
static bool textInput(const char *title, String &val, bool secret = false, size_t maxLen = 32, int mode = 0) {
  String v = val;
  uint32_t lastTyped = 0;
  while (true) {
    Ev e = pollKeys();
    if (e.tab) return false;
    if (e.enter) {
      val = v;
      return true;
    }
    if (e.del && v.length()) v.remove(v.length() - 1);
    for (size_t i = 0; i < e.chars.length(); i++) {
      char c = e.chars[i];
      bool ok = true;
      if (mode == 1) {
        ok = isxdigit((unsigned char)c);
        c = toupper(c);
      } else if (mode == 2) {
        ok = isalnum((unsigned char)c) || c == ' ' || c == '-' || c == '_' || c == '.';
      } else {
        ok = (c >= 32 && c < 127);
      }
      if (ok && v.length() < maxLen) {
        v += c;
        lastTyped = millis();
      }
    }
    header(title);
    cv.fillRoundRect(8, 34, 224, 30, 6, C_PANEL);
    cv.drawRoundRect(8, 34, 224, 30, 6, ACC);
    String shown;
    if (secret) {
      for (size_t i = 0; i < v.length(); i++) shown += '*';
      if (v.length() && millis() - lastTyped < 800) shown.setCharAt(shown.length() - 1, v[v.length() - 1]);
    } else {
      shown = v;
    }
    setF(2);
    while (shown.length() > 1 && cv.textWidth(shown.c_str()) > 200) shown.remove(0, 1);
    txt(shown + (((millis() / 500) % 2) ? "_" : " "), 16, 41, C_TEXT, 2, A_L);
    char cnt[16];
    snprintf(cnt, sizeof cnt, "%u/%u", (unsigned)v.length(), (unsigned)maxLen);
    txt(cnt, 228, 68, C_DIM, 0, A_R);
    if (mode == 1) txt("hex: 0-9 A-F", 12, 68, C_DIM, 0, A_L);
    footer("Enter OK   Tab cancel   Del erase");
    present();
    delay(12);
  }
}

// =====================================================================
//  SD-карта
// =====================================================================

// экран "не зависло": вращающиеся точки по кругу + подпись. Показать перед долгой операцией
// и время от времени во время неё (frame растёт при каждом вызове - так точки крутятся).
static void spinner(int cx, int cy, int frame) {
  const int N = 10;
  const float r = 15.0f;
  for (int i = 0; i < N; i++) {
    float a = frame * 0.28f - i * (6.2832f / N);
    int x = cx + (int)lroundf(r * cosf(a));
    int y = cy + (int)lroundf(r * sinf(a) * 0.88f);
    int fade = 100 - i * (88 / N);
    if (fade < 14) fade = 14;
    cv.fillCircle(x, y, i == 0 ? 3 : 2, shade(ACC, fade));
  }
}

static void loadingScreen(const String &label, int frame) {
  header("Cardputer Kit");
  spinner(120, 62, frame);
  txt(label, 120, 92, C_DIM, 0, A_C);
  present();
}

static bool sdMount() {
  if (sdOk) return true;
  loadingScreen("Mounting SD card...", 0);
  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  sdOk = SD.begin(SD_CS, SPI, 25000000);
  return sdOk;
}

static String fmtSize(uint64_t b) {
  char t[24];
  if (b < 1024) snprintf(t, sizeof t, "%u B", (unsigned)b);
  else if (b < 1024UL * 1024) snprintf(t, sizeof t, "%.1f KB", b / 1024.0);
  else if (b < 1024ULL * 1024 * 1024) snprintf(t, sizeof t, "%.1f MB", b / 1048576.0);
  else snprintf(t, sizeof t, "%.1f GB", b / 1073741824.0);
  return String(t);
}

// =====================================================================
//  Модуль: Wi-Fi
// =====================================================================

struct Net { String ssid; int rssi; int ch; bool open; };
struct Saved { String ssid, pass; };
static std::vector<Net> nets;
static std::vector<Saved> savedNets;

static void wifiLoad() {
  savedNets.clear();
  int n = pf.getUChar("wn", 0);
  for (int i = 0; i < n && i < 16; i++) {
    char k[8];
    snprintf(k, sizeof k, "s%d", i);
    String s = pf.getString(k, "");
    snprintf(k, sizeof k, "p%d", i);
    String p = pf.getString(k, "");
    if (s.length()) savedNets.push_back({s, p});
  }
}

static void wifiStore() {
  for (int i = 0; i < 16; i++) {
    char k[8];
    snprintf(k, sizeof k, "s%d", i);
    pf.remove(k);
    snprintf(k, sizeof k, "p%d", i);
    pf.remove(k);
  }
  int n = savedNets.size();
  if (n > 16) n = 16;
  for (int i = 0; i < n; i++) {
    char k[8];
    snprintf(k, sizeof k, "s%d", i);
    pf.putString(k, savedNets[i].ssid);
    snprintf(k, sizeof k, "p%d", i);
    pf.putString(k, savedNets[i].pass);
  }
  pf.putUChar("wn", n);
}

static int findSaved(const String &ssid) {
  for (size_t i = 0; i < savedNets.size(); i++)
    if (savedNets[i].ssid == ssid) return (int)i;
  return -1;
}

static void saveNet(const String &ssid, const String &pass) {
  int i = findSaved(ssid);
  if (i >= 0) savedNets[i].pass = pass;
  else if (savedNets.size() < 16) savedNets.push_back({ssid, pass});
  else {
    toast("Saved list is full (16)", C_BAD);
    return;
  }
  wifiStore();
}

static bool wifiConnected() { return WiFi.status() == WL_CONNECTED; }

static bool wifiConnect(const String &ssid, const String &pass) {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(50);
  WiFi.begin(ssid.c_str(), pass.length() ? pass.c_str() : nullptr);
  uint32_t t0 = millis();
  bool ok = false;
  while (millis() - t0 < 14000) {
    Ev e = pollKeys();
    if (e.any && isBack(e)) break;
    if (WiFi.status() == WL_CONNECTED) {
      ok = true;
      break;
    }
    header("Wi-Fi");
    txt("Connecting to", 120, 32, C_DIM, 2, A_C);
    txt(fit(ssid, 220, 4), 120, 52, C_TEXT, 4, A_C);
    int phase = (millis() / 120) % 20;
    for (int i = 0; i < 20; i++) {
      int d = abs(i - phase);
      cv.fillRoundRect(30 + i * 9, 92, 7, 8, 2, d < 3 ? ACC : C_PANEL2);
    }
    footer("` cancel");
    present();
    delay(20);
  }
  if (ok) {
    configTime((long)S.tz * 3600, 0, "pool.ntp.org", "time.google.com");
    return true;
  }
  WiFi.disconnect();
  return false;
}

static String qrEscape(const String &s) {
  String o;
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '\\' || c == ';' || c == ',' || c == ':' || c == '"') o += '\\';
    o += c;
  }
  return o;
}

static void showQR(const String &payload, const String &line1, const String &line2) {
  int len = payload.length();
  static const int cap[] = {14, 26, 42, 62, 84, 106, 122, 152};
  int ver = 1;
  while (ver < 8 && len > cap[ver - 1]) ver++;
  if (len > 152) {
    toast("Too long for QR", C_BAD);
    return;
  }
  int mods = 17 + 4 * ver;
  int w = (108 / mods) * mods;
  if (w < mods) w = mods;
  while (true) {
    Ev e = pollKeys();
    if (e.any) return;
    header("QR");
    cv.fillRoundRect(6, 22, w + 12, w + 12, 4, 0xFFFF);
    cv.qrcode(payload.c_str(), 12, 28, w, ver);
    txt(fit(line1, 100), 134, 30, C_TEXT, 2, A_L);
    txt(line2, 134, 50, C_DIM, 0, A_L);
    footer("any key - back");
    present();
    delay(30);
  }
}

static int lastScanCode = 0;

// Блокирующий скан (2-5 с): так надёжнее, чем асинхронный.
static void wifiScanNow() {
  for (int f = 0; f < 16; f++) {
    header("Wi-Fi");
    spinner(120, 58, f);
    txt("Scanning...", 120, 88, C_DIM, 0, A_C);
    footer("please wait");
    present();
    delay(15);
  }
  nets.clear();
  WiFi.mode(WIFI_STA);
  if (!wifiConnected()) WiFi.disconnect();
  delay(150);
  int n = WiFi.scanNetworks(false, true);
  if (n <= 0) {  // первый скан после включения радио иногда пустой
    delay(400);
    n = WiFi.scanNetworks(false, true);
  }
  lastScanCode = n;
  for (int i = 0; i < n; i++) {
    String ss = WiFi.SSID(i);
    if (!ss.length()) continue;
    bool dup = false;
    for (auto &x : nets)
      if (x.ssid == ss) {
        dup = true;
        if (WiFi.RSSI(i) > x.rssi) x.rssi = WiFi.RSSI(i);
        break;
      }
    if (!dup) nets.push_back({ss, WiFi.RSSI(i), WiFi.channel(i), WiFi.encryptionType(i) == WIFI_AUTH_OPEN});
  }
  std::sort(nets.begin(), nets.end(), [](const Net &a, const Net &b) { return a.rssi > b.rssi; });
  WiFi.scanDelete();
}

static bool askPassword(const String &ssid, String &pass) {
  String t = "Password: " + ssid;
  return textInput(fit(t, 160).c_str(), pass, true, 63, 0);
}

static void wifiNetMenu(const Net &n) {
  int si = findSaved(n.ssid);
  bool conn = wifiConnected() && WiFi.SSID() == n.ssid;
  std::vector<String> items;
  items.push_back(conn ? "Disconnect" : "Connect");
  if (!n.open) items.push_back(si >= 0 ? "Change password" : "Save password");
  items.push_back("Show QR");
  if (si >= 0) {
    items.push_back("Show password");
    items.push_back("Forget");
  }
  int r = popup(fit(n.ssid, 170).c_str(), items);
  if (r < 0) return;
  String c = items[r];
  if (c == "Disconnect") {
    WiFi.disconnect();
    toast("Disconnected", C_WARN);
  } else if (c == "Connect") {
    String pass = si >= 0 ? savedNets[si].pass : String("");
    if (!n.open && si < 0 && !askPassword(n.ssid, pass)) return;
    if (wifiConnect(n.ssid, pass)) {
      if (!n.open && si < 0) saveNet(n.ssid, pass);
      toast("Connected  " + WiFi.localIP().toString(), C_OK, 1600);
    } else {
      toast("Failed. Check password", C_BAD, 1500);
    }
  } else if (c == "Save password" || c == "Change password") {
    String pass = si >= 0 ? savedNets[si].pass : String("");
    if (askPassword(n.ssid, pass)) {
      saveNet(n.ssid, pass);
      toast("Password saved", C_OK);
    }
  } else if (c == "Show QR") {
    String pass = si >= 0 ? savedNets[si].pass : String("");
    if (!n.open && si < 0 && !askPassword(n.ssid, pass)) return;
    String p = n.open || !pass.length() ? "WIFI:T:nopass;S:" + qrEscape(n.ssid) + ";;"
                                        : "WIFI:T:WPA;S:" + qrEscape(n.ssid) + ";P:" + qrEscape(pass) + ";;";
    showQR(p, n.ssid, "Scan to join");
  } else if (c == "Show password") {
    infoCard("Password", {fit(n.ssid, 200, 0), savedNets[si].pass});
  } else if (c == "Forget") {
    if (confirmBox("Forget network?")) {
      savedNets.erase(savedNets.begin() + si);
      wifiStore();
      toast("Removed", C_WARN);
    }
  }
}

static void wifiSavedMenu(int idx) {
  Saved s = savedNets[idx];
  int r = popup(fit(s.ssid, 170).c_str(), {"Connect", "Change password", "Show password", "Show QR", "Delete"});
  if (r < 0) return;
  if (r == 0) {
    if (wifiConnect(s.ssid, s.pass)) toast("Connected  " + WiFi.localIP().toString(), C_OK, 1600);
    else toast("Failed. Check password", C_BAD, 1500);
  } else if (r == 1) {
    String p = s.pass;
    if (askPassword(s.ssid, p)) {
      saveNet(s.ssid, p);
      toast("Password saved", C_OK);
    }
  } else if (r == 2) {
    infoCard("Password", {fit(s.ssid, 200, 0), s.pass});
  } else if (r == 3) {
    String p = s.pass.length() ? "WIFI:T:WPA;S:" + qrEscape(s.ssid) + ";P:" + qrEscape(s.pass) + ";;"
                               : "WIFI:T:nopass;S:" + qrEscape(s.ssid) + ";;";
    showQR(p, s.ssid, "Scan to join");
  } else if (r == 4) {
    if (confirmBox("Delete saved?")) {
      savedNets.erase(savedNets.begin() + idx);
      wifiStore();
    }
  }
}

static void modWifi() {
  wifiLoad();
  static const char *tabs[] = {"Scan", "Saved"};
  int page = 0, sel = 0, top = 0;
  bool doScan = true;
  while (true) {
    if (doScan) {
      doScan = false;
      wifiScanNow();
      sel = 0;
      top = 0;
    }
    Ev e = pollKeys();
    int total = page == 0 ? (int)nets.size() : (int)savedNets.size();
    if (e.any) {
      if (isBack(e)) break;
      if (e.left || e.right) {
        page = 1 - page;
        sel = 0;
        top = 0;
      } else if (e.up && total) sel = (sel + total - 1) % total;
      else if (e.down && total) sel = (sel + 1) % total;
      else if (e.chars.indexOf('r') >= 0 && page == 0) {
        doScan = true;
      } else if (e.enter && total) {
        if (page == 0) wifiNetMenu(nets[sel]);
        else wifiSavedMenu(sel);
      } else if ((e.chars.indexOf('a') >= 0) && page == 1) {  // добавить вручную
        String ss, pp;
        if (textInput("Network name", ss, false, 32, 0) && ss.length()) {
          if (textInput("Password", pp, true, 63, 0)) {
            saveNet(ss, pp);
            toast("Saved", C_OK);
          }
        }
      }
    }
    total = page == 0 ? (int)nets.size() : (int)savedNets.size();
    if (sel >= total) sel = total ? total - 1 : 0;
    const int vis = 5;
    if (sel < top) top = sel;
    if (sel >= top + vis) top = sel - vis + 1;

    header("Wi-Fi");
    drawTabs(tabs, 2, page);
    if (total == 0) {
      if (page == 0) {
        bool bad = lastScanCode < 0;
        txt(bad ? "Scan failed" : "No networks found", 120, 52, bad ? C_BAD : C_DIM, 2, A_C);
        char b[32];
        snprintf(b, sizeof b, "scan code: %d", lastScanCode);
        txt(b, 120, 76, C_DIM, 0, A_C);
        txt("Press R to scan again", 120, 90, C_DIM, 0, A_C);
      } else {
        txt("No saved networks", 120, 56, C_DIM, 2, A_C);
        txt("Connect to a network or press A", 120, 80, C_DIM, 0, A_C);
      }
    } else {
      for (int i = 0; i < vis && top + i < total; i++) {
        int idx = top + i, y = 37 + i * 16;
        bool s = idx == sel;
        rowBG(y, s);
        if (page == 0) {
          Net &n = nets[idx];
          bool cur = wifiConnected() && WiFi.SSID() == n.ssid;
          drawSignal(9, y + 2, n.rssi, cur ? C_OK : ACC);
          txt(fit(n.ssid, 150), 28, y, s ? C_TEXT : C_DIM, 2, A_L);
          int x = 226;
          if (!n.open) {
            cv.drawRoundRect(x - 8, y + 6, 8, 6, 1, C_DIM);
            cv.drawCircle(x - 4, y + 5, 2, C_DIM);
            x -= 14;
          }
          if (findSaved(n.ssid) >= 0) {
            cv.fillCircle(x - 4, y + 7, 3, C_WARN);
            x -= 12;
          }
          if (cur) cv.fillCircle(x - 4, y + 7, 3, C_OK);
        } else {
          Saved &sv = savedNets[idx];
          bool inRange = false;
          for (auto &n : nets)
            if (n.ssid == sv.ssid) inRange = true;
          txt(fit(sv.ssid, 150), 10, y, s ? C_TEXT : C_DIM, 2, A_L);
          txt(inRange ? "in range" : "", 226, y + 4, C_OK, 0, A_R);
        }
      }
      scrollbar(total, top, vis, 37, 80);
    }
    footer(page == 0 ? ", / tabs  Enter menu  R rescan  ` back" : ", / tabs  Enter menu  A add  ` back");
    present();
    delay(12);
  }
  if (!wifiConnected()) WiFi.mode(WIFI_OFF);
}

// =====================================================================
//  Модуль: Bluetooth LE
// =====================================================================

struct BleDev {
  String name, addr, hint, svc, app;
  int rssi = 0, addrType = 0;
  bool hasMfr = false;
  uint16_t mfr = 0;
};

static const char *mfrName(uint16_t id) {
  switch (id) {
    case 0x004C: return "Apple";
    case 0x0006: return "Microsoft";
    case 0x0075: return "Samsung";
    case 0x00E0: return "Google";
    case 0x012D: return "Sony";
    case 0x009E: return "Bose";
    case 0x0057: return "Harman (JBL)";
    case 0x0059: return "Nordic";
    case 0x000A: return "Qualcomm";
    case 0x0002: return "Intel";
    case 0x000F: return "Broadcom";
    case 0x005D: return "Realtek";
    case 0x02E5: return "Espressif";
    case 0x038F: return "Xiaomi";
    case 0x027D: return "Huawei";
    case 0x0087: return "Garmin";
    default: return nullptr;
  }
}

static const char *svcName(uint16_t u) {
  switch (u) {
    case 0x1800: return "Generic Access";
    case 0x180A: return "Device Info";
    case 0x180D: return "Heart Rate";
    case 0x180F: return "Battery";
    case 0x1812: return "HID";
    case 0xFE2C: return "Google Fast Pair";
    case 0xFD6F: return "Exposure Notif.";
    case 0xFEAA: return "Eddystone";
    default: return nullptr;
  }
}

static const char *appearanceName(uint16_t a) {
  if (a == 0x03C1) return "Keyboard";
  if (a == 0x03C2) return "Mouse";
  switch (a >> 6) {
    case 1: return "Phone";
    case 2: return "Computer";
    case 3: return "Watch";
    case 5: return "Display";
    case 6: return "Remote";
    case 7: return "Glasses";
    case 8: return "Tag";
    case 10: return "Media player";
    case 13: return "Heart rate sensor";
    case 15: return "HID device";
    case 17: return "Running sensor";
    case 18: return "Cycling sensor";
    default: return nullptr;
  }
}

static String appleHint(const std::string &md) {
  if (md.length() < 3) return "Apple device";
  uint8_t t = (uint8_t)md[2];
  if (t == 0x07 && md.length() >= 7) {  // proximity pairing: наушники
    uint16_t m = ((uint8_t)md[5] << 8) | (uint8_t)md[6];
    switch (m) {
      case 0x0220: return "AirPods";
      case 0x0F20: return "AirPods 2";
      case 0x1320: return "AirPods 3";
      case 0x0E20: return "AirPods Pro";
      case 0x1420: return "AirPods Pro 2";
      case 0x0A20: return "AirPods Max";
      default: return "Apple earbuds";
    }
  }
  if (t == 0x02 && md.length() >= 4 && (uint8_t)md[3] == 0x15) return "iBeacon";
  if (t == 0x10) return "Apple (nearby)";
  if (t == 0x12) return "Apple Find My";
  if (t == 0x0C) return "Apple (handoff)";
  if (t == 0x09) return "Apple AirPlay";
  if (t == 0x05) return "Apple AirDrop";
  if (t == 0x0F) return "Apple (action)";
  return "Apple device";
}

// имя, а если его нет - догадка о типе + хвост MAC
static String bleLabel(const BleDev &d) {
  if (d.name.length()) return d.name;
  String tail = d.addr.length() >= 5 ? d.addr.substring(d.addr.length() - 5) : d.addr;
  tail.toUpperCase();
  if (d.hint.length()) return d.hint + " " + tail;
  if (d.app.length()) return d.app + " " + tail;
  if (d.svc.length()) return d.svc + " " + tail;
  return d.addr;
}

static void bleReadName(BleDev &d) {
  header("Bluetooth");
  txt("Connecting...", 120, 46, C_TEXT, 2, A_C);
  txt("can take up to 20 s", 120, 70, C_DIM, 0, A_C);
  txt("works only if device accepts it", 120, 82, C_DIM, 0, A_C);
  footer("please wait");
  present();
  String res;
  BLEClient *cl = BLEDevice::createClient();
  bool ok = cl->connect(BLEAddress(std::string(d.addr.c_str())), (esp_ble_addr_type_t)d.addrType);
  if (ok) {
    BLERemoteService *sv = cl->getService(BLEUUID((uint16_t)0x1800));
    if (sv) {
      BLERemoteCharacteristic *ch = sv->getCharacteristic(BLEUUID((uint16_t)0x2A00));
      if (ch && ch->canRead()) {
        std::string v = ch->readValue();
        res = String(v.c_str());
      }
    }
    cl->disconnect();
  }
  delete cl;
  if (res.length()) {
    d.name = res;
    toast("Name: " + res, C_OK, 1800);
  } else {
    toast(ok ? "Device has no name" : "Connect failed", C_BAD, 1500);
  }
}

static void bleInfo(BleDev &d) {
  std::vector<String> lines;
  lines.push_back("Name: " + (d.name.length() ? d.name : String("(hidden)")));
  lines.push_back("MAC: " + d.addr);
  lines.push_back(String("Addr type: ") + (d.addrType == 0 ? "public" : "random (changes)"));
  lines.push_back("RSSI: " + String(d.rssi) + " dBm");
  if (d.hasMfr) {
    char b[40];
    const char *m = mfrName(d.mfr);
    if (m) snprintf(b, sizeof b, "Vendor: %s (0x%04X)", m, d.mfr);
    else snprintf(b, sizeof b, "Vendor ID: 0x%04X", d.mfr);
    lines.push_back(String(b));
  }
  if (d.hint.length()) lines.push_back("Guess: " + d.hint);
  if (d.app.length()) lines.push_back("Type: " + d.app);
  if (d.svc.length()) lines.push_back("Service: " + d.svc);
  infoCard("BLE device", lines);
}

static void modBle() {
  loadingScreen("Starting BLE...", 0);
  BLEDevice::init("Cardputer");
  BLEScan *scan = BLEDevice::getScan();
  scan->setActiveScan(true);
  scan->setInterval(100);
  scan->setWindow(99);
  std::vector<BleDev> devs;
  int sel = 0, top = 0;
  bool doScan = true;
  while (true) {
    if (doScan) {
      doScan = false;
      // сканирование блокирующее (5 с): крутим спиннер перед вызовом, дальше экран статичный
      for (int f = 0; f < 16; f++) {
        header("Bluetooth");
        spinner(120, 58, f);
        txt("Scanning...", 120, 88, C_DIM, 0, A_C);
        footer("please wait");
        present();
        delay(15);
      }
      BLEScanResults res = scan->start(5, false);
      devs.clear();
      for (int i = 0; i < res.getCount(); i++) {
        BLEAdvertisedDevice d = res.getDevice(i);
        BleDev b;
        b.name = d.haveName() ? String(d.getName().c_str()) : String("");
        b.addr = String(d.getAddress().toString().c_str());
        b.rssi = d.getRSSI();
        b.addrType = (int)d.getAddressType();
        if (d.haveManufacturerData()) {
          std::string md = d.getManufacturerData();
          if (md.length() >= 2) {
            b.hasMfr = true;
            b.mfr = (uint8_t)md[0] | ((uint8_t)md[1] << 8);
            if (b.mfr == 0x004C) {
              b.hint = appleHint(md);
            } else if (mfrName(b.mfr)) {
              b.hint = mfrName(b.mfr);
            }
          }
        }
        if (d.haveAppearance()) {
          const char *a = appearanceName(d.getAppearance());
          if (a) b.app = a;
        }
        if (d.haveServiceUUID()) {
          std::string u = d.getServiceUUID().toString();
          if (u.length() >= 8 && u.compare(0, 4, "0000") == 0 && u.find("-0000-1000-8000-00805f9b34fb") == 8) {
            uint16_t id = (uint16_t)strtoul(u.substr(4, 4).c_str(), nullptr, 16);
            const char *sn = svcName(id);
            if (sn) b.svc = sn;
            else {
              char t[12];
              snprintf(t, sizeof t, "UUID %04X", id);
              b.svc = t;
            }
          }
        }
        devs.push_back(b);
      }
      scan->clearResults();
      std::sort(devs.begin(), devs.end(), [](const BleDev &a, const BleDev &b) { return a.rssi > b.rssi; });
      sel = 0;
      top = 0;
    }
    Ev e = pollKeys();
    int total = devs.size();
    if (e.any) {
      if (isBack(e)) break;
      if (e.up && total) sel = (sel + total - 1) % total;
      else if (e.down && total) sel = (sel + 1) % total;
      else if (e.chars.indexOf('r') >= 0) doScan = true;
      else if (e.enter && total) {
        int r = popup(fit(bleLabel(devs[sel]), 170).c_str(), {"Info", "Read name (connect)"});
        if (r == 0) bleInfo(devs[sel]);
        else if (r == 1) bleReadName(devs[sel]);
      }
    }
    const int vis = 5;
    if (sel < top) top = sel;
    if (sel >= top + vis) top = sel - vis + 1;
    header("Bluetooth");
    char cnt[24];
    snprintf(cnt, sizeof cnt, "%d devices", total);
    txt(cnt, 8, 22, C_DIM, 0, A_L);
    if (!total) {
      txt("Nothing found", 120, 62, C_DIM, 2, A_C);
    } else {
      for (int i = 0; i < vis && top + i < total; i++) {
        int idx = top + i, y = 34 + i * 17;
        BleDev &d = devs[idx];
        bool s = idx == sel;
        rowBG(y, s);
        drawSignal(9, y + 2, d.rssi + 10, ACC);
        txt(fit(bleLabel(d), 150), 28, y, s ? C_TEXT : (d.name.length() ? C_TEXT : C_DIM), 2, A_L);
        char r[12];
        snprintf(r, sizeof r, "%d", d.rssi);
        txt(r, 226, y + 4, C_DIM, 0, A_R);
      }
      scrollbar(total, top, vis, 34, 85);
    }
    footer("; . move  Enter menu  R scan  ` back");
    present();
    delay(12);
  }
  BLEDevice::deinit(true);
}

// =====================================================================
//  Модуль: Motion (уровень, акселерометр, гироскоп, шаги)
// =====================================================================

static const int HN = 112;  // длина графика в отсчётах
static float histA[3][HN], histG[3][HN];
static int histI = 0;

static void histPush(float (*h)[HN], float x, float y, float z) {
  h[0][histI] = x;
  h[1][histI] = y;
  h[2][histI] = z;
}

static void drawTrace(float (*h)[HN], int x0, int y0, int w, int hg, float range) {
  static const uint16_t cols[3] = {0xF9A6, 0x07E8, 0x3D9F};  // X красный, Y зелёный, Z синий
  cv.fillRect(x0, y0, w, hg, C_PANEL);
  cv.drawFastHLine(x0, y0 + hg / 2, w, C_PANEL2);
  for (int k = 0; k < 3; k++) {
    int px = 0, py = 0;
    for (int i = 0; i < HN; i++) {
      float v = h[k][(histI + 1 + i) % HN];
      int y = clampi(y0 + hg / 2 - (int)(v / range * (hg / 2 - 1)), y0, y0 + hg - 1);
      int x = x0 + i * (w - 1) / (HN - 1);
      if (i) cv.drawLine(px, py, x, y, cols[k]);
      px = x;
      py = y;
    }
  }
}

static void barRow(int y, const char *lab, float v, float range, uint16_t col, const char *val) {
  txt(lab, 8, y, col, 2, A_L);
  const int x0 = 26, w = 150, c = x0 + w / 2;
  cv.fillRoundRect(x0, y + 3, w, 8, 3, C_PANEL2);
  int len = clampi((int)(fabsf(v) / range * (w / 2)), 0, w / 2);
  if (v >= 0) cv.fillRect(c, y + 3, len, 8, col);
  else cv.fillRect(c - len, y + 3, len, 8, col);
  cv.drawFastVLine(c, y + 1, 12, C_TEXT);
  txt(val, 232, y, C_TEXT, 2, A_R);
}

// Нулевая точка гироскопа: плата должна лежать неподвижно.
static void gyroCalib(float b[3]) {
  header("Gyro");
  txt("Keep the device still", 120, 50, C_TEXT, 2, A_C);
  txt("calibrating...", 120, 70, C_DIM, 2, A_C);
  present();
  float sx = 0, sy = 0, sz = 0;
  int n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 700) {
    M5.Imu.update();
    auto d = M5.Imu.getImuData();
    sx += d.gyro.x;
    sy += d.gyro.y;
    sz += d.gyro.z;
    n++;
    delay(5);
  }
  if (n) {
    b[0] = sx / n;
    b[1] = sy / n;
    b[2] = sz / n;
  }
}

static void modMotion() {
  if (!M5.Imu.isEnabled()) {
    toast("IMU not found", C_BAD, 1500);
    return;
  }
  static const char *tabs[] = {"Level", "Accel", "Gyro", "Steps"};
  int page = 0;
  float ox = pf.getFloat("lvx", 0), oy = pf.getFloat("lvy", 0);
  uint8_t flags = pf.getUChar("lvf", 0);  // 1 инверт X, 2 инверт Y, 4 обмен осей
  float gmax = 0, prevM = 1;
  int steps = 0, shakes = 0;
  uint32_t lastStep = 0, lastShake = 0;
  float fx = 0, fy = 0, fz = 1;
  float bias[3] = {0, 0, 0};
  float ang[3] = {0, 0, 0};
  bool biased = false;
  memset(histA, 0, sizeof histA);
  memset(histG, 0, sizeof histG);
  uint32_t tPrev = micros();
  while (true) {
    Ev e = pollKeys();
    if (e.any) {
      if (isBack(e)) break;
      if (e.left) page = (page + 3) % 4;
      if (e.right) page = (page + 1) % 4;
      if (page == 0) {
        if (e.enter) {  // калибровка нуля уровня
          ox = fx;
          oy = fy;
          pf.putFloat("lvx", ox);
          pf.putFloat("lvy", oy);
        }
        if (e.chars.indexOf('x') >= 0) flags ^= 1;
        if (e.chars.indexOf('y') >= 0) flags ^= 2;
        if (e.chars.indexOf('s') >= 0) flags ^= 4;
        if (e.chars.indexOf('x') >= 0 || e.chars.indexOf('y') >= 0 || e.chars.indexOf('s') >= 0)
          pf.putUChar("lvf", flags);
      } else if (page == 2) {
        if (e.enter) ang[0] = ang[1] = ang[2] = 0;
        if (e.chars.indexOf('c') >= 0) {
          gyroCalib(bias);
          biased = true;
          tPrev = micros();
        }
      } else if (page == 3 && e.enter) {
        steps = 0;
        shakes = 0;
        gmax = 0;
      }
    }
    if (page == 2 && !biased) {  // первая калибровка гироскопа при входе на страницу
      gyroCalib(bias);
      biased = true;
      tPrev = micros();
    }
    M5.Imu.update();
    auto d = M5.Imu.getImuData();
    uint32_t nowU = micros();
    float dt = (nowU - tPrev) / 1e6f;
    tPrev = nowU;
    if (dt > 0.2f) dt = 0.2f;
    float ax = d.accel.x, ay = d.accel.y, az = d.accel.z;
    float gx = d.gyro.x - bias[0], gy = d.gyro.y - bias[1], gz = d.gyro.z - bias[2];
    if (page == 2) {
      if (fabsf(gx) > 0.4f) ang[0] += gx * dt;
      if (fabsf(gy) > 0.4f) ang[1] += gy * dt;
      if (fabsf(gz) > 0.4f) ang[2] += gz * dt;
    }
    histI = (histI + 1) % HN;
    histPush(histA, ax, ay, az);
    histPush(histG, gx, gy, gz);
    fx = fx * 0.8f + ax * 0.2f;
    fy = fy * 0.8f + ay * 0.2f;
    fz = fz * 0.8f + az * 0.2f;
    float m = sqrtf(ax * ax + ay * ay + az * az);
    uint32_t now = millis();
    if (m > gmax) gmax = m;
    if (m > 1.18f && prevM <= 1.18f && now - lastStep > 280) {
      steps++;
      lastStep = now;
    }
    if (m > 2.2f && prevM <= 2.2f && now - lastShake > 350) {
      shakes++;
      lastShake = now;
    }
    prevM = m;

    header("Motion");
    drawTabs(tabs, 4, page);
    char b[40];
    if (page == 0) {
      float lx = fx - ox, ly = fy - oy;
      if (flags & 4) std::swap(lx, ly);
      if (flags & 1) lx = -lx;
      if (flags & 2) ly = -ly;
      float zz = fabsf(fz) < 0.2f ? 0.2f : fabsf(fz);
      float roll = atanf(lx / zz) * 57.2958f, pitch = atanf(ly / zz) * 57.2958f;
      int cx = 120, cy = 80, R = 36;
      for (int r = R; r > 0; r -= 12) cv.drawCircle(cx, cy, r, C_PANEL2);
      cv.drawLine(cx - R - 6, cy, cx + R + 6, cy, C_PANEL2);
      cv.drawLine(cx, cy - R - 6, cx, cy + R + 6, C_PANEL2);
      bool lvl = fabsf(roll) < 1.0f && fabsf(pitch) < 1.0f;
      float bx = clampi((int)(roll / 20.0f * R), -R, R), by = clampi((int)(pitch / 20.0f * R), -R, R);
      float len = sqrtf(bx * bx + by * by);
      if (len > R) {
        bx = bx * R / len;
        by = by * R / len;
      }
      cv.fillCircle(cx + (int)bx, cy + (int)by, 7, lvl ? C_OK : ACC);
      cv.drawCircle(cx, cy, 8, C_DIM);
      snprintf(b, sizeof b, "X %+.1f", roll);
      txt(b, 8, 40, C_TEXT, 2, A_L);
      snprintf(b, sizeof b, "Y %+.1f", pitch);
      txt(b, 8, 58, C_TEXT, 2, A_L);
      if (lvl) txt("LEVEL", 232, 40, C_OK, 2, A_R);
      footer("Enter zero   X Y S flip axes   ` back");
    } else if (page == 1) {
      snprintf(b, sizeof b, "%+.2f g", ax);
      barRow(37, "X", ax, 2.0f, 0xF9A6, b);
      snprintf(b, sizeof b, "%+.2f g", ay);
      barRow(52, "Y", ay, 2.0f, 0x07E8, b);
      snprintf(b, sizeof b, "%+.2f g", az);
      barRow(67, "Z", az, 2.0f, 0x3D9F, b);
      drawTrace(histA, 4, 86, 232, 33, 2.0f);
      snprintf(b, sizeof b, "|a| %.2f g", m);
      txt(b, 8, 88, C_DIM, 0, A_L);
      footer("accelerometer, +-2 g   ` back");
    } else if (page == 2) {
      snprintf(b, sizeof b, "%+.0f d/s", gx);
      barRow(37, "X", gx, 300.0f, 0xF9A6, b);
      snprintf(b, sizeof b, "%+.0f d/s", gy);
      barRow(52, "Y", gy, 300.0f, 0x07E8, b);
      snprintf(b, sizeof b, "%+.0f d/s", gz);
      barRow(67, "Z", gz, 300.0f, 0x3D9F, b);
      drawTrace(histG, 4, 86, 232, 33, 300.0f);
      snprintf(b, sizeof b, "X %+.0f  Y %+.0f  Z %+.0f deg", ang[0], ang[1], ang[2]);
      txt(b, 8, 88, C_DIM, 0, A_L);
      footer("gyroscope   Enter zero angles   C calibrate");
    } else {
      float pct = clampi((int)(m * 40.0f), 0, 100);
      arcGauge(52, 82, 26, 34, (int)pct, m > 1.5f ? C_WARN : ACC);
      snprintf(b, sizeof b, "%.2f", m);
      txt(b, 52, 76, C_TEXT, 2, A_C);
      txt("g", 52, 94, C_DIM, 0, A_C);
      snprintf(b, sizeof b, "%d", steps);
      txt("Steps", 110, 44, C_DIM, 0, A_L);
      txt(b, 110, 54, ACC, 4, A_L);
      snprintf(b, sizeof b, "%d", shakes);
      txt("Shakes", 180, 44, C_DIM, 0, A_L);
      txt(b, 180, 54, ACC, 4, A_L);
      snprintf(b, sizeof b, "max %.2f g", gmax);
      txt(b, 110, 92, C_DIM, 2, A_L);
      footer("Enter reset   ` back");
    }
    present();
    delay(12);
  }
}

// =====================================================================
//  Модуль: звук
// =====================================================================

static bool micOn() {
  if (micActive) return true;
  M5.Speaker.end();
  auto c = M5.Mic.config();
  c.sample_rate = 16000;
  M5.Mic.config(c);
  micActive = M5.Mic.begin();
  if (!micActive) {
    M5.Speaker.begin();
    M5.Speaker.setVolume(S.vol);
  }
  return micActive;
}

static void micOff() {
  if (!micActive) return;
  uint32_t t0 = millis();
  while (M5.Mic.isRecording() && millis() - t0 < 500) delay(1);
  M5.Mic.end();
  M5.Speaker.begin();
  M5.Speaker.setVolume(S.vol);
  micActive = false;
}

static void put32(File &f, uint32_t v) {
  uint8_t b[4] = {(uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24)};
  f.write(b, 4);
}
static void put16(File &f, uint16_t v) {
  uint8_t b[2] = {(uint8_t)v, (uint8_t)(v >> 8)};
  f.write(b, 2);
}
static void wavHeader(File &f, uint32_t rate, uint32_t dataBytes) {
  f.write((const uint8_t *)"RIFF", 4);
  put32(f, 36 + dataBytes);
  f.write((const uint8_t *)"WAVEfmt ", 8);
  put32(f, 16);
  put16(f, 1);
  put16(f, 1);
  put32(f, rate);
  put32(f, rate * 2);
  put16(f, 2);
  put16(f, 16);
  f.write((const uint8_t *)"data", 4);
  put32(f, dataBytes);
}

static float rmsOf(const int16_t *b, int n) {
  double s = 0;
  for (int i = 0; i < n; i++) s += (double)b[i] * b[i];
  return sqrtf((float)(s / n));
}

static int dbPct(float rms) {  // -60..0 dBFS -> 0..100
  if (rms < 1) return 0;
  float db = 20.0f * log10f(rms / 32768.0f);
  return clampi((int)((db + 60.0f) * 100.0f / 60.0f), 0, 100);
}

static void drawLevelBar(int x, int y, int w, int h, int pct, int peak) {
  cv.fillRoundRect(x, y, w, h, 3, C_PANEL);
  int n = 30, sw = (w - 4) / n;
  for (int i = 0; i < n; i++) {
    int p = (i + 1) * 100 / n;
    uint16_t c = p > 85 ? C_BAD : (p > 65 ? C_WARN : ACC);
    cv.fillRect(x + 2 + i * sw, y + 2, sw - 1, h - 4, p <= pct ? c : shade(c, 18));
  }
  int px = x + 2 + clampi(peak, 0, 100) * (n * sw) / 100;
  cv.fillRect(px - 1, y, 2, h, C_TEXT);
}

static void recordSession() {
  if (!sdMount()) {
    toast("Insert SD card (FAT32)", C_BAD, 1500);
    return;
  }
  SD.mkdir("/cpkit");
  SD.mkdir("/cpkit/rec");
  char path[40];
  int i;
  for (i = 1; i < 1000; i++) {
    snprintf(path, sizeof path, "/cpkit/rec/rec_%03d.wav", i);
    if (!SD.exists(path)) break;
  }
  File f = SD.open(path, FILE_WRITE);
  if (!f) {
    toast("Can't create file", C_BAD);
    return;
  }
  if (!micOn()) {
    f.close();
    toast("Microphone error", C_BAD);
    return;
  }
  wavHeader(f, 16000, 0);
  static int16_t buf[3][1024];
  size_t n = 0;
  uint32_t dataBytes = 0, t0 = millis();
  int pct = 0, peak = 0;
  bool stop = false;
  while (!stop) {
    Ev e = pollKeys();
    if (e.any && (e.enter || isBack(e))) stop = true;
    if (!stop && M5.Mic.record(buf[n % 3], 1024, 16000)) {
      n++;
      if (n >= 3) {
        size_t k = (n - 3) % 3;
        f.write((uint8_t *)buf[k], 2048);
        dataBytes += 2048;
        pct = dbPct(rmsOf(buf[k], 1024));
        if (pct > peak) peak = pct;
        else if (peak > 0 && (millis() % 4) == 0) peak--;
      }
    }
    uint32_t el = (millis() - t0) / 1000;
    header("Recording");
    cv.fillCircle(30, 52, 7, ((millis() / 400) % 2) ? C_BAD : shade(C_BAD, 40));
    char b[24];
    snprintf(b, sizeof b, "%02u:%02u", (unsigned)(el / 60), (unsigned)(el % 60));
    txt(b, 50, 38, C_TEXT, 4, A_L);
    drawLevelBar(10, 74, 220, 16, pct, peak);
    txt(fit(String(path), 220, 0), 10, 98, C_DIM, 0, A_L);
    txt(fmtSize(dataBytes), 230, 98, C_DIM, 0, A_R);
    footer("Enter - stop and save");
    present();
    if (dataBytes > 40UL * 1024 * 1024) stop = true;
    delay(1);
  }
  uint32_t w0 = millis();
  while (M5.Mic.isRecording() && millis() - w0 < 500) delay(1);
  size_t first = n >= 2 ? n - 2 : 0;
  for (size_t j = first; j < n; j++) {
    f.write((uint8_t *)buf[j % 3], 2048);
    dataBytes += 2048;
  }
  f.seek(0);
  wavHeader(f, 16000, dataBytes);
  f.close();
  micOff();
  toast("Saved " + fmtSize(dataBytes), C_OK, 1200);
}

static void playFile(const String &path) {
  File f = SD.open(path, FILE_READ);
  if (!f) {
    toast("Can't open file", C_BAD);
    return;
  }
  uint8_t hdr[44];
  uint32_t rate = 16000;
  uint32_t total = f.size();
  if (f.read(hdr, 44) == 44 && memcmp(hdr, "RIFF", 4) == 0) {
    rate = hdr[24] | (hdr[25] << 8) | (hdr[26] << 16) | ((uint32_t)hdr[27] << 24);
    if (rate < 4000 || rate > 48000) rate = 16000;
    total = total > 44 ? total - 44 : 0;
  } else {
    f.seek(0);
  }
  static int16_t pb[3][1024];
  int bi = 0;
  uint32_t played = 0;
  bool stop = false;
  while (!stop && f.available()) {
    Ev e = pollKeys();
    if (e.any && (e.enter || isBack(e))) break;
    int n = f.read((uint8_t *)pb[bi], 2048);
    if (n <= 0) break;
    while (M5.Speaker.isPlaying(0) == 2) {
      Ev e2 = pollKeys();
      if (e2.any && (e2.enter || isBack(e2))) {
        stop = true;
        break;
      }
      delay(1);
    }
    if (stop) break;
    M5.Speaker.playRaw(pb[bi], n / 2, rate, false, 1, 0, false);
    bi = (bi + 1) % 3;
    played += n;
    header("Playing");
    txt(fit(path, 220, 0), 10, 28, C_DIM, 0, A_L);
    int w = total ? (int)((uint64_t)played * 220 / total) : 0;
    cv.fillRoundRect(10, 60, 220, 10, 4, C_PANEL2);
    cv.fillRoundRect(10, 60, clampi(w, 0, 220), 10, 4, ACC);
    char b[24];
    uint32_t sec = played / (rate * 2);
    snprintf(b, sizeof b, "%02u:%02u", (unsigned)(sec / 60), (unsigned)(sec % 60));
    txt(b, 120, 80, C_TEXT, 4, A_C);
    footer("Enter - stop");
    present();
  }
  uint32_t t0 = millis();
  while (!stop && M5.Speaker.isPlaying(0) && millis() - t0 < 3000) {
    Ev e = pollKeys();
    if (e.any && (e.enter || isBack(e))) break;
    delay(5);
  }
  M5.Speaker.stop();
  f.close();
}

struct RecFile { String name; uint32_t size; };

static std::vector<RecFile> recList() {
  std::vector<RecFile> v;
  if (!sdMount()) return v;
  File d = SD.open("/cpkit/rec");
  if (!d) return v;
  File f = d.openNextFile();
  while (f) {
    if (!f.isDirectory()) {
      String n = f.name();
      int s = n.lastIndexOf('/');
      if (s >= 0) n = n.substring(s + 1);
      v.push_back({n, (uint32_t)f.size()});
    }
    f.close();
    f = d.openNextFile();
  }
  d.close();
  std::sort(v.begin(), v.end(), [](const RecFile &a, const RecFile &b) { return a.name < b.name; });
  return v;
}

// пианино: ряд a..l - белые, w e t y u o p - чёрные
static const char PK_WHITE[] = "asdfghjkl";
static const float PF_WHITE[] = {261.63f, 293.66f, 329.63f, 349.23f, 392.00f, 440.00f, 493.88f, 523.25f, 587.33f};
static const char PK_BLACK[] = "wetyuop";
static const float PF_BLACK[] = {277.18f, 311.13f, 0, 369.99f, 415.30f, 466.16f, 0};  // 0 - нет клавиши

static void modSound() {
  static const char *tabs[] = {"Meter", "Recorder", "Piano"};
  int page = 0, prev = -1;
  int sel = 0, top = 0;
  std::vector<RecFile> files;
  int pct = 0, peak = 0;
  static int16_t mbuf[320];
  int lit = -1;
  uint32_t litAt = 0;
  bool oldClick = S.click;
  while (true) {
    if (page != prev) {
      micOff();
      if (page == 0) micOn();
      if (page == 1) files = recList();
      sel = 0;
      top = 0;
      prev = page;
      S.click = (page == 2) ? false : oldClick;
    }
    Ev e = pollKeys();
    if (e.any) {
      if (isBack(e)) break;
      if (e.left) page = (page + 2) % 3;
      else if (e.right) page = (page + 1) % 3;
      else if (page == 1) {
        int total = files.size() + 1;
        if (e.up) sel = (sel + total - 1) % total;
        else if (e.down) sel = (sel + 1) % total;
        else if (e.enter) {
          if (sel == 0) {
            recordSession();
            files = recList();
            prev = -1;
            page = 1;
          } else {
            playFile("/cpkit/rec/" + files[sel - 1].name);
          }
        } else if (e.chars.indexOf('d') >= 0 && sel > 0) {
          if (confirmBox("Delete recording?")) {
            SD.remove("/cpkit/rec/" + files[sel - 1].name);
            files = recList();
            if (sel > (int)files.size()) sel = files.size();
          }
        }
      } else if (page == 2) {
        for (size_t i = 0; i < e.chars.length(); i++) {
          char c = tolower(e.chars[i]);
          for (int k = 0; k < 9; k++)
            if (PK_WHITE[k] == c) {
              M5.Speaker.tone(PF_WHITE[k], 260);
              lit = k;
              litAt = millis();
            }
          for (int k = 0; k < 7; k++)
            if (PK_BLACK[k] == c && PF_BLACK[k] > 0) {
              M5.Speaker.tone(PF_BLACK[k], 260);
              lit = 20 + k;
              litAt = millis();
            }
        }
      }
    }
    header("Sound");
    drawTabs(tabs, 3, page);
    if (page == 0) {
      if (!micActive) {
        txt("Microphone error", 120, 70, C_BAD, 2, A_C);
      } else {
        if (M5.Mic.record(mbuf, 320, 16000)) {
          uint32_t t = millis();
          while (M5.Mic.isRecording() && millis() - t < 120) delay(1);
        }
        float r = rmsOf(mbuf, 320);
        pct = dbPct(r);
        if (pct > peak) peak = pct;
        else if (peak > 0) peak--;
        for (int x = 0; x < 220; x++) {
          int v = mbuf[x * 320 / 220] / 600;
          cv.drawLine(10 + x, 62, 10 + x, 62 + clampi(v, -20, 20), shade(ACC, 70));
        }
        drawLevelBar(10, 90, 220, 14, pct, peak);
        char b[24];
        float db = r < 1 ? -90.0f : 20.0f * log10f(r / 32768.0f);
        snprintf(b, sizeof b, "%.0f dB", db);
        txt(b, 232, 38, C_TEXT, 2, A_R);
        txt("Sound level", 8, 38, C_DIM, 2, A_L);
      }
      footer(", / pages   ` back");
    } else if (page == 1) {
      int total = files.size() + 1;
      const int vis = 5;
      if (sel < top) top = sel;
      if (sel >= top + vis) top = sel - vis + 1;
      for (int i = 0; i < vis && top + i < total; i++) {
        int idx = top + i, y = 37 + i * 16;
        bool s = idx == sel;
        rowBG(y, s);
        if (idx == 0) {
          cv.fillCircle(14, y + 8, 4, C_BAD);
          txt("New recording", 26, y, s ? C_TEXT : C_DIM, 2, A_L);
        } else {
          RecFile &rf = files[idx - 1];
          txt(fit(rf.name, 150), 10, y, s ? C_TEXT : C_DIM, 2, A_L);
          txt(fmtSize(rf.size), 226, y + 4, C_DIM, 0, A_R);
        }
      }
      scrollbar(total, top, vis, 37, 80);
      if (!sdOk) txt("No SD card", 120, 110, C_BAD, 0, A_C);
      footer("Enter rec/play   D delete   , / pages");
    } else {
      if (lit >= 0 && millis() - litAt > 220) lit = -1;
      int kw = 24, x0 = 12, y0 = 50;
      for (int k = 0; k < 9; k++) {
        cv.fillRoundRect(x0 + k * kw, y0, kw - 2, 62, 3, lit == k ? ACC : C_TEXT);
        char b[2] = {(char)toupper(PK_WHITE[k]), 0};
        txt(b, x0 + k * kw + kw / 2 - 1, y0 + 46, C_BG, 0, A_C);
      }
      for (int k = 0; k < 7; k++) {
        if (PF_BLACK[k] <= 0) continue;
        int bx = x0 + k * kw + kw - 6;
        cv.fillRoundRect(bx, y0, 14, 36, 2, lit == 20 + k ? ACC : C_BG);
        cv.drawRoundRect(bx, y0, 14, 36, 2, C_DIM);
        char b[2] = {(char)toupper(PK_BLACK[k]), 0};
        txt(b, bx + 7, y0 + 24, C_DIM, 0, A_C);
      }
      footer("A-L  W E T Y U O P   , / pages");
    }
    present();
    delay(8);
  }
  S.click = oldClick;
  micOff();
}

// =====================================================================
//  Модуль: ИК-пульт (свои реализации протоколов, без внешних библиотек)
// =====================================================================

enum { PR_NEC = 0, PR_NECX, PR_SAM, PR_S12, PR_S15, PR_S20, PR_RC5, PR_COUNT };
static const char *PR_NAME[] = {"NEC", "NEC-ext", "Samsung32", "Sony 12", "Sony 15", "Sony 20", "RC5"};

struct IrBtn {
  char remote[12];
  char name[12];
  uint8_t proto;
  uint16_t addr;
  uint16_t cmd;
};
static std::vector<IrBtn> irb;

static void irLoad() {
  irb.clear();
  size_t len = pf.getBytesLength("ir");
  if (len == 0 || len % sizeof(IrBtn) != 0) return;
  irb.resize(len / sizeof(IrBtn));
  pf.getBytes("ir", irb.data(), len);
}

static void irStore() {
  if (irb.empty()) pf.remove("ir");
  else pf.putBytes("ir", irb.data(), irb.size() * sizeof(IrBtn));
}

static inline void waitUs(uint32_t us) {
  int64_t e = esp_timer_get_time() + us;
  while (esp_timer_get_time() < e) {
  }
}

#if ESP_ARDUINO_VERSION_MAJOR >= 3
#define IR_ATTACH(hz) ledcAttach(IR_PIN, hz, 8)
#define IR_DUTY(d) ledcWrite(IR_PIN, d)
#define IR_DETACH() ledcDetach(IR_PIN)
#else
#define IR_ATTACH(hz) \
  do { \
    ledcSetup(IR_LEDC_CH, hz, 8); \
    ledcAttachPin(IR_PIN, IR_LEDC_CH); \
  } while (0)
#define IR_DUTY(d) ledcWrite(IR_LEDC_CH, d)
#define IR_DETACH() ledcDetachPin(IR_PIN)
#endif

static void irMark(uint32_t us) {
  IR_DUTY(85);
  waitUs(us);
}
static void irSpace(uint32_t us) {
  IR_DUTY(0);
  waitUs(us);
}

static void irNEC32(uint32_t d, bool samsung) {
  irMark(samsung ? 4500 : 9000);
  irSpace(4500);
  for (int i = 0; i < 32; i++) {
    irMark(560);
    irSpace(((d >> i) & 1) ? 1690 : 560);
  }
  irMark(560);
  IR_DUTY(0);
}

static void irSony(uint16_t addr, uint8_t cmd, int nbits) {
  uint32_t data = (cmd & 0x7F) | ((uint32_t)addr << 7);
  for (int rep = 0; rep < 3; rep++) {
    int64_t t0 = esp_timer_get_time();
    irMark(2400);
    irSpace(600);
    for (int i = 0; i < nbits; i++) {
      irMark(((data >> i) & 1) ? 1200 : 600);
      irSpace(600);
    }
    IR_DUTY(0);
    while (esp_timer_get_time() < t0 + 45000) {
    }
  }
}

static bool rc5toggle = false;
static void irRC5(uint8_t addr, uint8_t cmd) {
  rc5toggle = !rc5toggle;
  uint32_t bits = (1u << 13) | ((uint32_t)((cmd & 0x40) ? 0 : 1) << 12) | ((uint32_t)rc5toggle << 11) |
                  ((uint32_t)(addr & 0x1F) << 6) | (cmd & 0x3F);
  for (int i = 13; i >= 0; i--) {
    if ((bits >> i) & 1) {
      irSpace(889);
      irMark(889);
    } else {
      irMark(889);
      irSpace(889);
    }
  }
  IR_DUTY(0);
}

static void irSend(const IrBtn &b) {
  uint32_t hz = 38000;
  if (b.proto == PR_S12 || b.proto == PR_S15 || b.proto == PR_S20) hz = 40000;
  else if (b.proto == PR_RC5) hz = 36000;
  IR_ATTACH(hz);
  uint32_t a = b.addr & 0xFF, c = b.cmd & 0xFF;
  switch (b.proto) {
    case PR_NEC: irNEC32(a | ((~a & 0xFF) << 8) | (c << 16) | ((~c & 0xFF) << 24), false); break;
    case PR_NECX: irNEC32((uint32_t)b.addr | ((uint32_t)b.cmd << 16), false); break;
    case PR_SAM: irNEC32(a | (a << 8) | (c << 16) | ((~c & 0xFF) << 24), true); break;
    case PR_S12: irSony(b.addr & 0x1F, c, 12); break;
    case PR_S15: irSony(b.addr & 0xFF, c, 15); break;
    case PR_S20: irSony(b.addr & 0x1FFF, c, 20); break;
    case PR_RC5: irRC5(a, c); break;
  }
  IR_DUTY(0);
  IR_DETACH();
  pinMode(IR_PIN, OUTPUT);
  digitalWrite(IR_PIN, LOW);
}

static String hexStr(uint16_t v) {
  char b[8];
  snprintf(b, sizeof b, "%X", v);
  return String(b);
}

// редактор кнопки; возвращает true, если сохранено
static bool irEdit(IrBtn &b) {
  int f = 0;
  const int FN = 7;  // remote, name, proto, addr, cmd, test, save
  bool dirty = false;
  while (true) {
    Ev e = pollKeys();
    if (e.any) {
      if (isBack(e)) {
        if (!dirty || confirmBox("Discard changes?")) return false;
      } else if (e.up) f = (f + FN - 1) % FN;
      else if (e.down) f = (f + 1) % FN;
      else if (e.left && f == 2) {
        b.proto = (b.proto + PR_COUNT - 1) % PR_COUNT;
        dirty = true;
      } else if (e.right && f == 2) {
        b.proto = (b.proto + 1) % PR_COUNT;
        dirty = true;
      } else if (e.enter) {
        if (f == 0) {
          String s = b.remote;
          if (textInput("Remote name", s, false, 11, 2)) {
            strncpy(b.remote, s.c_str(), 11);
            b.remote[11] = 0;
            dirty = true;
          }
        } else if (f == 1) {
          String s = b.name;
          if (textInput("Button name", s, false, 11, 2)) {
            strncpy(b.name, s.c_str(), 11);
            b.name[11] = 0;
            dirty = true;
          }
        } else if (f == 2) {
          b.proto = (b.proto + 1) % PR_COUNT;
          dirty = true;
        } else if (f == 3) {
          String s = hexStr(b.addr);
          if (textInput("Address (hex)", s, false, 4, 1)) {
            b.addr = (uint16_t)strtoul(s.c_str(), nullptr, 16);
            dirty = true;
          }
        } else if (f == 4) {
          String s = hexStr(b.cmd);
          if (textInput("Command (hex)", s, false, 4, 1)) {
            b.cmd = (uint16_t)strtoul(s.c_str(), nullptr, 16);
            dirty = true;
          }
        } else if (f == 5) {
          irSend(b);
          toast("Sent", C_OK, 500);
        } else if (f == 6) {
          if (!b.remote[0]) {
            toast("Enter remote name", C_BAD);
            f = 0;
          } else if (!b.name[0]) {
            toast("Enter button name", C_BAD);
            f = 1;
          } else {
            return true;
          }
        }
      }
    }
    header("Edit button");
    const char *lab[] = {"Remote", "Button", "Protocol", "Address", "Command"};
    for (int i = 0; i < FN; i++) {
      int y = 22 + i * 14;
      bool s = (i == f);
      if (s) cv.fillRoundRect(3, y, 226, 13, 3, shade(ACC, 38));
      if (i < 5) {
        txt(lab[i], 10, y + 1, s ? C_TEXT : C_DIM, 0, A_L);
        String v;
        if (i == 0) v = b.remote;
        else if (i == 1) v = b.name;
        else if (i == 2) v = String("< ") + PR_NAME[b.proto] + " >";
        else if (i == 3) v = "0x" + hexStr(b.addr);
        else v = "0x" + hexStr(b.cmd);
        if (!v.length()) v = "-";
        txt(fit(v, 140, 2), 226, y - 1, s ? ACC : C_TEXT, 2, A_R);
      } else if (i == 5) {
        txt("TEST SEND", 120, y + 1, s ? C_TEXT : C_DIM, 0, A_C);
      } else {
        txt("SAVE", 120, y + 1, s ? C_OK : C_DIM, 0, A_C);
      }
    }
    footer("; . move  Enter edit  , / proto");
    present();
    delay(12);
  }
}

static std::vector<String> irRemotes() {
  std::vector<String> r;
  for (auto &b : irb) {
    bool have = false;
    for (auto &x : r)
      if (x == b.remote) have = true;
    if (!have) r.push_back(String(b.remote));
  }
  return r;
}

static void irButtons(const String &remote) {
  int sel = 0, top = 0;
  while (true) {
    std::vector<int> idx;
    for (size_t i = 0; i < irb.size(); i++)
      if (remote == irb[i].remote) idx.push_back(i);
    if (idx.empty()) return;
    int total = idx.size();
    if (sel >= total) sel = total - 1;
    Ev e = pollKeys();
    if (e.any) {
      if (isBack(e)) return;
      if (e.up) sel = (sel + total - 1) % total;
      else if (e.down) sel = (sel + 1) % total;
      else if (e.enter) {
        IrBtn &b = irb[idx[sel]];
        irSend(b);
        header("Sent");
        txt(fit(String(b.name), 220, 4), 120, 40, ACC, 4, A_C);
        String d = String(PR_NAME[b.proto]) + "  0x" + hexStr(b.addr) + " / 0x" + hexStr(b.cmd);
        txt(d, 120, 78, C_TEXT, 2, A_C);
        for (int r = 0; r < 3; r++) cv.drawCircle(120, 110, 6 + r * 5, shade(ACC, 100 - r * 30));
        present();
        delay(220);
      } else if (e.chars.indexOf('a') >= 0) {
        IrBtn nb;
        memset(&nb, 0, sizeof nb);
        strncpy(nb.remote, remote.c_str(), 11);
        nb.proto = irb[idx[sel]].proto;
        if (irEdit(nb)) {
          irb.push_back(nb);
          irStore();
        }
      } else if (e.chars.indexOf('e') >= 0) {
        IrBtn nb = irb[idx[sel]];
        if (irEdit(nb)) {
          irb[idx[sel]] = nb;
          irStore();
          if (remote != nb.remote) return;
        }
      } else if (e.chars.indexOf('d') >= 0) {
        if (confirmBox("Delete button?")) {
          irb.erase(irb.begin() + idx[sel]);
          irStore();
        }
      }
    }
    const int vis = 5;
    if (sel < top) top = sel;
    if (sel >= top + vis) top = sel - vis + 1;
    idx.clear();
    for (size_t i = 0; i < irb.size(); i++)
      if (remote == irb[i].remote) idx.push_back(i);
    total = idx.size();
    header(fit(remote, 170).c_str());
    for (int i = 0; i < vis && top + i < total; i++) {
      IrBtn &b = irb[idx[top + i]];
      int y = 22 + i * 19;
      bool s = (top + i == sel);
      cv.fillRoundRect(3, y, 226, 17, 4, s ? shade(ACC, 38) : C_PANEL);
      if (s) cv.fillRect(3, y + 3, 2, 11, ACC);
      txt(fit(String(b.name), 120), 12, y + 1, s ? C_TEXT : C_DIM, 2, A_L);
      txt(PR_NAME[b.proto], 226, y + 5, C_DIM, 0, A_R);
    }
    scrollbar(total, top, vis, 22, 95);
    footer("Enter send  A add  E edit  D del");
    present();
    delay(12);
  }
}

static void modIr() {
  irLoad();
  int sel = 0, top = 0;
  while (true) {
    std::vector<String> rem = irRemotes();
    int total = rem.size();
    if (sel >= total) sel = total ? total - 1 : 0;
    Ev e = pollKeys();
    if (e.any) {
      if (isBack(e)) break;
      if (e.up && total) sel = (sel + total - 1) % total;
      else if (e.down && total) sel = (sel + 1) % total;
      else if (e.enter && total) irButtons(rem[sel]);
      else if (e.chars.indexOf('a') >= 0) {
        IrBtn nb;
        memset(&nb, 0, sizeof nb);
        if (irb.size() >= 48) {
          toast("Button limit reached (48)", C_BAD);
        } else if (irEdit(nb)) {
          irb.push_back(nb);
          irStore();
        }
      } else if (e.chars.indexOf('d') >= 0 && total) {
        if (confirmBox("Delete remote?")) {
          String r = rem[sel];
          for (int i = (int)irb.size() - 1; i >= 0; i--)
            if (r == irb[i].remote) irb.erase(irb.begin() + i);
          irStore();
        }
      }
    }
    rem = irRemotes();
    total = rem.size();
    const int vis = 5;
    if (sel < top) top = sel;
    if (sel >= top + vis) top = sel - vis + 1;
    header("IR Remote");
    if (!total) {
      cv.fillRoundRect(14, 30, 212, 76, 8, C_PANEL);
      txt("No remotes yet", 120, 38, C_TEXT, 2, A_C);
      txt("Press A to add a button.", 120, 60, C_DIM, 0, A_C);
      txt("Pick protocol, address and command", 120, 72, C_DIM, 0, A_C);
      txt("(hex, as in IR code databases).", 120, 84, C_DIM, 0, A_C);
    } else {
      for (int i = 0; i < vis && top + i < total; i++) {
        int y = 22 + i * 19;
        bool s = (top + i == sel);
        int cnt = 0;
        for (auto &b : irb)
          if (rem[top + i] == b.remote) cnt++;
        cv.fillRoundRect(3, y, 226, 17, 4, s ? shade(ACC, 38) : C_PANEL);
        if (s) cv.fillRect(3, y + 3, 2, 11, ACC);
        drawIcon(4, 17, y + 8, s ? ACC : C_DIM);
        txt(fit(rem[top + i], 140), 30, y + 1, s ? C_TEXT : C_DIM, 2, A_L);
        char b[16];
        snprintf(b, sizeof b, "%d btn", cnt);
        txt(b, 226, y + 5, C_DIM, 0, A_R);
      }
      scrollbar(total, top, vis, 22, 95);
    }
    footer("Enter open   A add   D delete   ` back");
    present();
    delay(12);
  }
}

// =====================================================================
//  Модуль: заметки
// =====================================================================

static std::vector<String> notesLoad() {
  std::vector<String> v;
  String all = pf.getString("notes", "");
  int s = 0;
  while (s < (int)all.length()) {
    int n = all.indexOf('\n', s);
    if (n < 0) n = all.length();
    String line = all.substring(s, n);
    if (line.length()) v.push_back(line);
    s = n + 1;
  }
  return v;
}

static bool notesStore(const std::vector<String> &v, bool quiet = false) {
  String all;
  for (auto &l : v) all += l + "\n";
  if (all.length() > 3900) {
    if (!quiet) toast("Notes storage is full", C_BAD);
    return false;
  }
  pf.putString("notes", all);
  return true;
}

static void modNotes() {
  std::vector<String> v = notesLoad();
  int sel = 0, top = 0;
  while (true) {
    int total = v.size();
    if (sel >= total) sel = total ? total - 1 : 0;
    Ev e = pollKeys();
    if (e.any) {
      if (isBack(e)) break;
      if (e.up && total) sel = (sel + total - 1) % total;
      else if (e.down && total) sel = (sel + 1) % total;
      else if (e.chars.indexOf('a') >= 0) {
        String t;
        if (textInput("New note", t, false, 100, 0) && t.length()) {
          v.insert(v.begin(), t);
          if (!notesStore(v)) v.erase(v.begin());
          sel = 0;
        }
      } else if (e.enter && total) {
        String t = v[sel];
        if (textInput("Edit note", t, false, 100, 0)) {
          String old = v[sel];
          if (t.length()) v[sel] = t;
          else v.erase(v.begin() + sel);
          if (!notesStore(v)) v = notesLoad();
          (void)old;
        }
      } else if (e.chars.indexOf('d') >= 0 && total) {
        if (confirmBox("Delete note?")) {
          v.erase(v.begin() + sel);
          notesStore(v);
        }
      }
    }
    total = v.size();
    const int vis = 5;
    if (sel < top) top = sel;
    if (sel >= top + vis) top = sel - vis + 1;
    header("Notes");
    if (!total) {
      txt("No notes", 120, 52, C_DIM, 2, A_C);
      txt("Press A to write the first one", 120, 76, C_DIM, 0, A_C);
    } else {
      for (int i = 0; i < vis && top + i < total; i++) {
        int y = 22 + i * 19;
        bool s = (top + i == sel);
        cv.fillRoundRect(3, y, 226, 17, 4, s ? shade(ACC, 38) : C_PANEL);
        if (s) cv.fillRect(3, y + 3, 2, 11, ACC);
        txt(fit(v[top + i], 214), 10, y + 1, s ? C_TEXT : C_DIM, 2, A_L);
      }
      scrollbar(total, top, vis, 22, 95);
    }
    footer("Enter edit   A add   D delete   ` back");
    present();
    delay(12);
  }
}

// =====================================================================
//  Модуль: файлы SD
// =====================================================================

struct FEnt { String name; bool dir; uint32_t size; };

static String joinPath(const String &p, const String &n) { return p == "/" ? "/" + n : p + "/" + n; }

static std::vector<FEnt> listDir(const String &path) {
  std::vector<FEnt> v;
  File d = SD.open(path);
  if (!d) return v;
  File f = d.openNextFile();
  while (f && v.size() < 300) {
    String n = f.name();
    int s = n.lastIndexOf('/');
    if (s >= 0) n = n.substring(s + 1);
    v.push_back({n, f.isDirectory(), (uint32_t)f.size()});
    f.close();
    f = d.openNextFile();
  }
  d.close();
  std::sort(v.begin(), v.end(), [](const FEnt &a, const FEnt &b) {
    if (a.dir != b.dir) return a.dir;
    return strcasecmp(a.name.c_str(), b.name.c_str()) < 0;
  });
  return v;
}

static String translit(const String &in);
static String sniffExt(const String &path);

static String extOf(const String &p) {
  int d = p.lastIndexOf('.');
  if (d < 0 || d < p.lastIndexOf('/')) return "";
  String e = p.substring(d + 1);
  e.toLowerCase();
  return e;
}

static bool isImgExt(const String &e) { return e == "png" || e == "jpg" || e == "jpeg" || e == "bmp"; }
static bool isVidExt(const String &e) { return e == "mjpeg" || e == "mjpg" || e == "avi"; }
static bool isTxtExt(const String &e) {
  static const char *const T[] = {"txt", "md", "log", "csv", "json", "ini", "cfg", "conf", "xml", "html", "htm", "h",
                                  "c",   "cpp", "py", "js",  "yml",  "yaml", "sub", "ir",  "lua", "bat", "sh", "url"};
  for (const char *t : T)
    if (e == t) return true;
  return false;
}

static String parentDir(const String &p) {
  int s = p.lastIndexOf('/');
  return s <= 0 ? String("/") : p.substring(0, s);
}

static String baseName(const String &p) {
  int s = p.lastIndexOf('/');
  return s < 0 ? p : p.substring(s + 1);
}

// ---------- hex ----------

static void viewHex(const String &path) {
  File f = SD.open(path, FILE_READ);
  if (!f) {
    toast("Can't open", C_BAD);
    return;
  }
  uint32_t size = f.size();
  uint32_t rows = (size + 7) / 8;
  uint32_t top = 0;
  const uint32_t vis = 10;
  while (true) {
    Ev e = pollKeys();
    if (e.any) {
      if (isBack(e)) break;
      if (e.up && top > 0) top--;
      else if (e.down && top + vis < rows) top++;
      else if (e.left) top = top > vis ? top - vis : 0;
      else if (e.right) top = (top + vis + vis <= rows) ? top + vis : (rows > vis ? rows - vis : 0);
    }
    header(("HEX " + fit(baseName(path), 170)).c_str());
    for (uint32_t i = 0; i < vis && top + i < rows; i++) {
      uint32_t off = (top + i) * 8;
      uint8_t rb[8] = {0};
      f.seek(off);
      int n = f.read(rb, 8);
      if (n < 0) n = 0;
      int y = 22 + i * 10;
      char a[12];
      snprintf(a, sizeof a, "%06X", (unsigned)off);
      txt(a, 2, y, C_DIM, 0, A_L);
      char h[4];
      char asc[10];
      for (int k = 0; k < 8; k++) {
        if (k < n) {
          snprintf(h, sizeof h, "%02X", rb[k]);
          txt(h, 40 + k * 18, y, C_TEXT, 0, A_L);
          asc[k] = (rb[k] >= 32 && rb[k] < 127) ? (char)rb[k] : '.';
        } else {
          asc[k] = ' ';
        }
      }
      asc[8] = 0;
      txt(asc, 190, y, ACC, 0, A_L);
    }
    char ft[40];
    unsigned pct = rows ? (unsigned)((uint64_t)(top + vis) * 100 / rows) : 100;
    if (pct > 100) pct = 100;
    snprintf(ft, sizeof ft, "%u%% ; . row  , / page  ` back", pct);
    footer(ft);
    present();
    delay(15);
  }
  f.close();
}

// ---------- текст ----------

static void viewText(const String &path) {
  File f = SD.open(path, FILE_READ);
  if (!f) {
    toast("Can't open", C_BAD);
    return;
  }
  uint32_t size = f.size();
  size_t cap = size < 24000 ? size : 24000;
  uint8_t *b = (uint8_t *)malloc(cap + 1);
  if (!b) {
    f.close();
    toast("No memory", C_BAD);
    return;
  }
  int n = f.read(b, cap);
  f.close();
  if (n < 0) n = 0;
  int bad = 0;
  for (int i = 0; i < n; i++)
    if (b[i] == 0 || (b[i] < 9) || (b[i] > 13 && b[i] < 32)) bad++;
  if (n > 0 && bad * 50 > n) {  // больше 2% управляющих символов: это не текст
    free(b);
    viewHex(path);
    return;
  }
  String raw;
  for (int i = 0; i < n; i++) {
    char c = (char)b[i];
    if (c == '\r') continue;
    if (c == '\t') c = ' ';
    if (c == 0) continue;
    raw += c;
  }
  free(b);
  String t = translit(raw);  // кириллица -> латиница; ASCII остаётся
  raw = "";
  // индекс строк с переносом по 38 символов
  std::vector<uint32_t> ls;
  ls.push_back(0);
  uint32_t col = 0;
  for (uint32_t i = 0; i < t.length(); i++) {
    if (t[i] == '\n') {
      ls.push_back(i + 1);
      col = 0;
    } else if (++col >= 38) {
      ls.push_back(i + 1);
      col = 0;
    }
  }
  int total = ls.size();
  int top = 0;
  const int vis = 10;
  while (true) {
    Ev e = pollKeys();
    if (e.any) {
      if (isBack(e)) return;
      if (e.up && top > 0) top--;
      else if (e.down && top + vis < total) top++;
      else if (e.left) top = top > vis ? top - vis : 0;
      else if (e.right) top = (top + vis + vis <= total) ? top + vis : (total > vis ? total - vis : 0);
    }
    header(fit(baseName(path), 220).c_str());
    for (int i = 0; i < vis && top + i < total; i++) {
      uint32_t a = ls[top + i];
      uint32_t z = (top + i + 1 < total) ? ls[top + i + 1] : t.length();
      String line = t.substring(a, z);
      if (line.length() && line[line.length() - 1] == '\n') line.remove(line.length() - 1);
      txt(line, 6, 22 + i * 10, C_TEXT, 0, A_L);
    }
    scrollbar(total, top, vis, 22, 96);
    char ft[48];
    if (size > cap) snprintf(ft, sizeof ft, "first 24 KB of %u KB  ` back", (unsigned)(size / 1024));
    else snprintf(ft, sizeof ft, "%d/%d  ; . line  , / page  ` back", top + 1, total);
    footer(ft);
    present();
    delay(15);
  }
}

// ---------- картинки ----------

static bool imgSize(const String &path, const String &ext, int &w, int &h) {
  w = h = 0;
  File f = SD.open(path, FILE_READ);
  if (!f) return false;
  uint8_t b[28];
  if (ext == "png") {
    if (f.read(b, 24) == 24 && b[0] == 0x89 && b[1] == 'P') {
      w = ((int)b[16] << 24) | (b[17] << 16) | (b[18] << 8) | b[19];
      h = ((int)b[20] << 24) | (b[21] << 16) | (b[22] << 8) | b[23];
    }
  } else if (ext == "bmp") {
    if (f.read(b, 26) == 26 && b[0] == 'B' && b[1] == 'M') {
      w = b[18] | (b[19] << 8) | (b[20] << 16) | ((int)b[21] << 24);
      int hh = b[22] | (b[23] << 8) | (b[24] << 16) | ((int)b[25] << 24);
      h = hh < 0 ? -hh : hh;
    }
  } else {  // jpeg: идём по маркерам до SOF
    uint8_t m[4];
    if (f.read(m, 2) == 2 && m[0] == 0xFF && m[1] == 0xD8) {
      for (int guard = 0; guard < 400; guard++) {
        uint8_t c;
        if (f.read(&c, 1) != 1) break;
        if (c != 0xFF) continue;
        if (f.read(&c, 1) != 1) break;
        while (c == 0xFF)
          if (f.read(&c, 1) != 1) break;
        if (c == 0xD8 || c == 0x01 || (c >= 0xD0 && c <= 0xD7)) continue;
        if (f.read(m, 2) != 2) break;
        int len = (m[0] << 8) | m[1];
        if (c >= 0xC0 && c <= 0xCF && c != 0xC4 && c != 0xC8 && c != 0xCC) {
          if (f.read(b, 5) == 5) {
            h = (b[1] << 8) | b[2];
            w = (b[3] << 8) | b[4];
          }
          break;
        }
        f.seek(f.position() + (len > 2 ? len - 2 : 0));
      }
    }
  }
  f.close();
  return w > 0 && h > 0;
}

static float fitScale(int w, int h) {
  if (w <= 0 || h <= 0) return 1.0f;
  float sx = 240.0f / w, sy = 135.0f / h;
  float s = sx < sy ? sx : sy;
  return s > 4.0f ? 4.0f : s;
}

static bool drawImg(const String &path, const String &ext, int w, int h) {
  float sc = fitScale(w, h);
  int dw = (int)(w * sc), dh = (int)(h * sc);
  int x = (240 - dw) / 2, y = (135 - dh) / 2;
  if (x < 0 || dw <= 0) x = 0;
  if (y < 0 || dh <= 0) y = 0;
  cv.fillSprite(TFT_BLACK);
  if (ext == "png") return cv.drawPngFile(SD, path.c_str(), x, y, 240, 135, 0, 0, sc, sc);
  if (ext == "bmp") return cv.drawBmpFile(SD, path.c_str(), x, y, 240, 135, 0, 0, sc, sc);
  return cv.drawJpgFile(SD, path.c_str(), x, y, 240, 135, 0, 0, sc, sc);
}

static void viewImage(const String &path) {
  String dir = parentDir(path);
  std::vector<String> imgs;
  int cur = 0;
  for (auto &e : listDir(dir)) {
    if (e.dir || !isImgExt(extOf(e.name))) continue;
    String p = joinPath(dir, e.name);
    if (p == path) cur = imgs.size();
    imgs.push_back(p);
  }
  bool found = false;
  for (auto &q : imgs)
    if (q == path) found = true;
  if (!found) {
    imgs.insert(imgs.begin(), path);
    cur = 0;
  }
  bool cap = true, need = true;
  while (true) {
    if (need) {
      need = false;
      const String &p = imgs[cur];
      String ext = sniffExt(p);
      if (ext != "png" && ext != "jpg" && ext != "bmp") ext = extOf(p);
      int w = 0, h = 0;
      imgSize(p, ext, w, h);
      toast("Loading...", 0, 1);
      bool ok = drawImg(p, ext, w, h);
      if (!ok) {
        cv.fillSprite(C_BG);
        txt("Can't decode", 120, 44, C_BAD, 2, A_C);
        txt("too big? use up to ~1000 px", 120, 70, C_DIM, 0, A_C);
      }
      if (cap) {
        cv.fillRect(0, 121, 240, 14, C_PANEL);
        txt(fit(baseName(p), 150, 0), 4, 125, C_TEXT, 0, A_L);
        char s[24];
        snprintf(s, sizeof s, "%dx%d  %d/%d", w, h, cur + 1, (int)imgs.size());
        txt(s, 236, 125, C_DIM, 0, A_R);
      }
      present();
    }
    Ev e = pollKeys();
    if (e.any) {
      int n = imgs.size();
      if (isBack(e)) return;
      if (e.left && n > 1) {
        cur = (cur + n - 1) % n;
        need = true;
      } else if (e.right && n > 1) {
        cur = (cur + 1) % n;
        need = true;
      } else if (e.enter) {
        cap = !cap;
        need = true;
      }
    }
    delay(15);
  }
}

// ---------- видео (MJPEG / AVI с MJPEG, без звука) ----------

static bool jpegDims(const uint8_t *d, size_t n, int &w, int &h) {
  size_t i = 2;
  while (i + 9 < n) {
    if (d[i] != 0xFF) {
      i++;
      continue;
    }
    uint8_t m = d[i + 1];
    if (m == 0xFF) {
      i++;
      continue;
    }
    if (m >= 0xC0 && m <= 0xCF && m != 0xC4 && m != 0xC8 && m != 0xCC) {
      h = (d[i + 5] << 8) | d[i + 6];
      w = (d[i + 7] << 8) | d[i + 8];
      return true;
    }
    if (m == 0xD8 || m == 0x01 || (m >= 0xD0 && m <= 0xD7)) {
      i += 2;
      continue;
    }
    i += 2 + ((d[i + 2] << 8) | d[i + 3]);
  }
  return false;
}

static uint32_t le32(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }

struct VidSrc {
  File f;
  bool avi = false;
  uint32_t startPos = 0, endPos = 0, usFrame = 0;
};

static bool vidOpen(VidSrc &v, const String &path) {
  v.f = SD.open(path, FILE_READ);
  if (!v.f) return false;
  uint32_t size = v.f.size();
  v.avi = false;
  v.startPos = 0;
  v.endPos = size;
  v.usFrame = 0;
  uint8_t h[12];
  if (v.f.read(h, 12) == 12 && memcmp(h, "RIFF", 4) == 0 && memcmp(h + 8, "AVI ", 4) == 0) {
    v.avi = true;
    static uint8_t hd[8192];
    v.f.seek(0);
    int n = v.f.read(hd, sizeof hd);
    if (n < 64) return false;
    if (memcmp(hd + 24, "avih", 4) == 0) v.usFrame = le32(hd + 32);
    int movi = -1;
    for (int i = 12; i + 12 < n; i++)
      if (memcmp(hd + i, "movi", 4) == 0 && memcmp(hd + i - 8, "LIST", 4) == 0) {
        movi = i;
        break;
      }
    if (movi < 0) return false;
    v.startPos = movi + 4;
    uint32_t end = (movi - 8) + 8 + le32(hd + movi - 4);
    v.endPos = end < size ? end : size;
  }
  v.f.seek(v.startPos);
  return true;
}

// Читает следующий кадр JPEG в fb. Возвращает длину, 0 - конец, -1 - кадр пропущен (слишком большой).
static int vidNext(VidSrc &v, uint8_t *fb, size_t cap) {
  if (v.avi) {
    while (v.f.position() + 8 <= v.endPos) {
      uint8_t ch[8];
      if (v.f.read(ch, 8) != 8) return 0;
      uint32_t sz = le32(ch + 4);
      if (memcmp(ch, "LIST", 4) == 0) {  // вложенный список (rec), заходим внутрь
        v.f.seek(v.f.position() + 4);
        continue;
      }
      uint32_t skip = sz + (sz & 1);
      if (ch[2] == 'd' && (ch[3] == 'c' || ch[3] == 'b') && sz > 4) {
        if (sz > cap) {
          v.f.seek(v.f.position() + skip);
          return -1;
        }
        if (v.f.read(fb, sz) != (int)sz) return 0;
        if (sz & 1) v.f.seek(v.f.position() + 1);
        return sz;
      }
      v.f.seek(v.f.position() + skip);
    }
    return 0;
  }
  uint32_t start = v.f.position();
  size_t have = 0, scanned = 1;
  while (have < cap) {
    size_t want = cap - have < 2048 ? cap - have : 2048;
    int r = v.f.read(fb + have, want);
    if (r <= 0) break;
    have += r;
    if (have >= 2 && !(fb[0] == 0xFF && fb[1] == 0xD8)) return 0;
    for (; scanned + 1 < have; scanned++)
      if (fb[scanned] == 0xFF && fb[scanned + 1] == 0xD9) {
        v.f.seek(start + scanned + 2);
        return scanned + 2;
      }
  }
  return 0;
}

static void viewVideo(const String &path) {
  VidSrc v;
  if (!vidOpen(v, path)) {
    toast("Can't read video", C_BAD);
    return;
  }
  size_t cap = 49152;
  uint8_t *fb = (uint8_t *)malloc(cap);
  if (!fb) {
    cap = 28672;
    fb = (uint8_t *)malloc(cap);
  }
  if (!fb) {
    v.f.close();
    toast("No memory", C_BAD);
    return;
  }
  int fps = v.usFrame > 1000 ? (int)(1000000UL / v.usFrame) : 15;
  fps = clampi(fps, 1, 30);
  float sc = 1.0f;
  int vw = 0, vh = 0, dx = 0, dy = 0;
  bool first = true, paused = false, ended = false;
  uint32_t next = micros();
  cv.fillSprite(TFT_BLACK);
  while (true) {
    Ev e = pollKeys();
    if (e.any) {
      if (isBack(e)) break;
      if (e.enter) {
        if (ended) {
          v.f.seek(v.startPos);
          ended = false;
          first = true;
          next = micros();
        } else {
          paused = !paused;
          if (paused) {
            cv.fillRect(8, 8, 4, 12, TFT_WHITE);
            cv.fillRect(15, 8, 4, 12, TFT_WHITE);
            present();
          } else {
            next = micros();
          }
        }
      } else if (e.up) {
        fps = clampi(fps + 1, 1, 30);
      } else if (e.down) {
        fps = clampi(fps - 1, 1, 30);
      } else if (e.left) {
        v.f.seek(v.startPos);
        first = true;
        ended = false;
      }
    }
    if (paused || ended) {
      delay(15);
      continue;
    }
    if ((int32_t)(micros() - next) < 0) {
      delay(1);
      continue;
    }
    int len = vidNext(v, fb, cap);
    if (len == 0) {
      ended = true;
      cv.fillRect(60, 56, 120, 22, C_PANEL);
      txt("End  Enter - replay", 120, 61, C_TEXT, 0, A_C);
      present();
      continue;
    }
    if (len > 0) {
      if (first) {
        first = false;
        if (jpegDims(fb, len, vw, vh)) {
          sc = fitScale(vw, vh);
          if (sc > 1.0f) sc = 1.0f;  // вверх не растягиваем: медленно
          dx = (240 - (int)(vw * sc)) / 2;
          dy = (135 - (int)(vh * sc)) / 2;
          if (dx < 0) dx = 0;
          if (dy < 0) dy = 0;
        }
        cv.fillSprite(TFT_BLACK);
      }
      cv.drawJpg(fb, len, dx, dy, 240, 135, 0, 0, sc, sc);
      present();
    }
    next += 1000000UL / fps;
    if ((int32_t)(micros() - next) > 200000) next = micros();  // отстали, не догоняем
  }
  free(fb);
  v.f.close();
}

// ---------- прошивки (.bin) ----------

struct BinInfo {
  bool ok = false, merged = false;
  uint32_t off = 0, len = 0;
  String why;
};

// Длина образа приложения по его заголовку (сегменты + контрольная сумма + sha256).
static uint32_t appImageLen(File &f, uint32_t off, uint32_t limit) {
  uint8_t h[24];
  f.seek(off);
  if (f.read(h, 24) != 24) return 0;
  int segs = h[1];
  if (segs < 1 || segs > 16) return 0;
  uint32_t pos = off + 24;
  for (int i = 0; i < segs; i++) {
    uint8_t sh[8];
    f.seek(pos);
    if (f.read(sh, 8) != 8) return 0;
    pos += 8 + le32(sh + 4);
    if (pos > limit) return 0;
  }
  pos += 15 - ((pos - off) % 16);  // дополнение до 16 байт, последний байт - контрольная сумма
  pos += 1;
  if (h[23] == 1) pos += 32;  // sha256 в конце
  if (pos > limit) return 0;
  return pos - off;
}

static BinInfo binProbe(File &f) {
  BinInfo r;
  uint32_t fs = f.size();
  uint8_t b[32];
  f.seek(0);
  if (f.read(b, 16) != 16 || b[0] != 0xE9) {
    r.why = "Not an ESP image (no 0xE9)";
    return r;
  }
  r.off = 0;
  if (fs > 0x8040) {
    f.seek(0x8000);
    if (f.read(b, 2) == 2 && b[0] == 0xAA && b[1] == 0x50) {  // таблица разделов: склеенный образ
      bool found = false;
      for (int i = 0; i < 95; i++) {
        f.seek(0x8000 + i * 32);
        if (f.read(b, 32) != 32 || b[0] != 0xAA || b[1] != 0x50) break;
        if (b[2] == 0 && (b[3] == 0x00 || b[3] == 0x10)) {
          r.off = le32(b + 4);
          found = true;
          break;
        }
      }
      if (!found || r.off + 16 >= fs) {
        r.why = "Merged bin: app not found";
        return r;
      }
      r.merged = true;
    }
  }
  uint8_t h[16];
  f.seek(r.off);
  if (f.read(h, 16) != 16 || h[0] != 0xE9) {
    r.why = "App image broken";
    return r;
  }
  int chip = h[12] | (h[13] << 8);
  if (chip != 9) {  // 9 = ESP32-S3
    char m[40];
    snprintf(m, sizeof m, "Wrong chip id %d (need 9)", chip);
    r.why = m;
    return r;
  }
  uint32_t len = appImageLen(f, r.off, fs);
  if (len == 0) len = fs - r.off;  // не смогли разобрать - пишем всё до конца
  r.len = len;
  r.ok = true;
  return r;
}

// ---------- лаунчер: запуск чужих .bin ----------
// Kit живёт в разделе test, чужое приложение лежит в ota_0.
// Наш загрузчик (boot/bootloader_kit.bin) грузит приложение только после программного
// перезапуска, когда otadata выбирает его. Любой другой сброс (питание, RST, USB) грузит Kit.

static const esp_partition_t *appSlot() {
  return esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, NULL);
}

static const esp_partition_t *otaDataPart() {
  return esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_OTA, NULL);
}

// то же, что crc32_le из ROM чипа (так считает загрузчик)
static uint32_t crcLe(uint32_t crc, const uint8_t *p, size_t n) {
  crc = ~crc;
  while (n--) {
    crc ^= *p++;
    for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
  }
  return ~crc;
}

// В загрузчике Kit зашита метка CPKIT-BL1. Нет метки - стоит обычный загрузчик, запускать нельзя.
static bool bootloaderIsKit() {
  static int cached = -1;
  if (cached >= 0) return cached == 1;
  static const char tag[] = "CPKIT-BL1";
  const int TL = 9, CH = 2048;
  static uint8_t buf[CH + 16];
  int found = 0;
  for (uint32_t off = 0; off < 0x8000 && !found; off += CH) {
    if (esp_flash_read(NULL, buf, off, CH + TL) != ESP_OK) break;
    for (int i = 0; i < CH && !found; i++)
      if (buf[i] == 'C' && !memcmp(buf + i, tag, TL)) found = 1;
  }
  cached = found;
  return found == 1;
}

static bool launcherReady(String &why) {
  const esp_partition_t *run = esp_ota_get_running_partition();
  if (!run || run->subtype != ESP_PARTITION_SUBTYPE_APP_TEST) {
    why = "Kit is not in launcher layout";
    return false;
  }
  if (!appSlot() || !otaDataPart()) {
    why = "No app slot or otadata";
    return false;
  }
  if (!bootloaderIsKit()) {
    why = "Standard bootloader";
    return false;
  }
  return true;
}

static bool appValid() {
  const esp_partition_t *t = appSlot();
  uint8_t m = 0;
  return t && pf.getUInt("lsize", 0) > 0 && esp_partition_read(t, 0, &m, 1) == ESP_OK && m == 0xE9;
}

// Kit работает - выбора запуска быть не должно (иначе после рестарта Kit загрузится чужая программа)
static void clearBootSel() {
  const esp_partition_t *o = otaDataPart();
  if (!o) return;
  bool dirty = false;
  for (int s = 0; s < 2 && !dirty; s++) {
    uint8_t b[32];
    if (esp_partition_read(o, s * 0x1000, b, 32) != ESP_OK) continue;
    for (int i = 0; i < 32; i++)
      if (b[i] != 0xFF) dirty = true;
  }
  if (dirty) esp_partition_erase_range(o, 0, o->size);
}

static bool setBootSel() {
  const esp_partition_t *o = otaDataPart();
  if (!o || esp_partition_erase_range(o, 0, o->size) != ESP_OK) return false;
  uint8_t e[32];
  memset(e, 0xFF, sizeof e);
  uint32_t seq = 1;  // (seq - 1) % 1 = слот ota_0
  memcpy(e, &seq, 4);
  uint32_t crc = crcLe(0xFFFFFFFFu, e, 4);
  memcpy(e + 28, &crc, 4);  // состояние (e+24) остаётся 0xFFFFFFFF = UNDEFINED
  if (esp_partition_write(o, 0, e, 32) != ESP_OK) return false;
  uint8_t r[32];
  return esp_partition_read(o, 0, r, 32) == ESP_OK && !memcmp(r, e, 32);
}

static void runApp() {
  String why;
  if (!launcherReady(why)) {
    infoCard("Can't start", {why});
    return;
  }
  if (!appValid()) {
    toast("Nothing installed", C_BAD);
    return;
  }
  if (!setBootSel()) {
    toast("Can't set boot choice", C_BAD);
    return;
  }
  cv.fillSprite(C_BG);
  txt("Starting...", 120, 60, C_TEXT, 2, A_C);
  present();
  delay(250);
  M5Cardputer.Display.fillScreen(TFT_BLACK);
  M5Cardputer.Display.setBrightness(0);
  ESP.restart();
}

static void flashBar(const char *title, const String &name, uint32_t done, uint32_t total) {
  header(title);
  txt(fit(name, 220), 120, 40, C_TEXT, 2, A_C);
  cv.fillRoundRect(10, 62, 220, 12, 5, C_PANEL2);
  if (total) cv.fillRoundRect(10, 62, (int)((uint64_t)done * 220 / total), 12, 5, ACC);
  char s[32];
  snprintf(s, sizeof s, "%u%%  %s", (unsigned)(total ? (uint64_t)done * 100 / total : 0), fmtSize(done).c_str());
  txt(s, 120, 84, C_DIM, 2, A_C);
  footer("Do not power off");
  present();
}

static bool installApp(const String &path, bool run) {
  String why;
  if (!launcherReady(why)) {
    infoCard("Can't install", {why, "Flash cardputer_kit_full.bin", "(launcher bootloader)", "see README"});
    return false;
  }
  File f = SD.open(path, FILE_READ);
  if (!f) {
    toast("Can't open", C_BAD);
    return false;
  }
  BinInfo bi = binProbe(f);
  if (!bi.ok) {
    f.close();
    infoCard("Can't install", {bi.why});
    return false;
  }
  const esp_partition_t *t = appSlot();
  if (bi.len > t->size) {
    f.close();
    infoCard("Too big", {"App " + fmtSize(bi.len), "Slot " + fmtSize(t->size)});
    return false;
  }
  String cur = pf.getString("lapp", "");
  String rq = "Replace " + fit(cur, 120) + "?";
  if (appValid() && cur.length() && !confirmBox(rq.c_str())) {
    f.close();
    return false;
  }
  String name = baseName(path);
  pf.putUInt("lsize", 0);  // пока идёт запись, приложение считается отсутствующим
  clearBootSel();
  // стирание кусками по 64 КБ
  uint32_t eraseLen = (bi.len + 0xFFF) & ~0xFFFu;
  for (uint32_t o = 0; o < eraseLen; o += 0x10000) {
    uint32_t n = eraseLen - o < 0x10000 ? eraseLen - o : 0x10000;
    if (esp_partition_erase_range(t, o, n) != ESP_OK) {
      f.close();
      infoCard("Flash failed", {"Erase error"});
      return false;
    }
    flashBar("Erasing", name, o + n, eraseLen);
  }
  static uint8_t buf[4096];
  f.seek(bi.off);
  uint32_t done = 0, lastDraw = 0, crc = 0xFFFFFFFFu;
  bool fail = false, cancel = false;
  while (done < bi.len) {
    uint32_t want = bi.len - done < sizeof buf ? bi.len - done : sizeof buf;
    int n = f.read(buf, want);
    if (n <= 0) {
      fail = true;
      break;
    }
    crc = crcLe(crc, buf, n);
    uint32_t n4 = ((uint32_t)n + 3) & ~3u;
    for (uint32_t k = n; k < n4; k++) buf[k] = 0xFF;
    if (esp_partition_write(t, done, buf, n4) != ESP_OK) {
      fail = true;
      break;
    }
    done += n;
    if (millis() - lastDraw > 120) {
      lastDraw = millis();
      flashBar("Installing", name, done, bi.len);
    }
  }
  f.close();
  if (fail || cancel) {
    infoCard("Flash failed", {"Read or write error", "Try again"});
    return false;
  }
  // проверка: читаем флеш назад и сверяем контрольную сумму
  uint32_t vcrc = 0xFFFFFFFFu;
  for (uint32_t o = 0; o < bi.len; o += sizeof buf) {
    uint32_t n = bi.len - o < sizeof buf ? bi.len - o : sizeof buf;
    if (esp_partition_read(t, o, buf, n) != ESP_OK) {
      infoCard("Verify failed", {"Read error"});
      return false;
    }
    vcrc = crcLe(vcrc, buf, n);
    if (((o / sizeof buf) & 15) == 0) flashBar("Verifying", name, o + n, bi.len);
  }
  if (vcrc != crc) {
    infoCard("Verify failed", {"Checksum mismatch", "Try again"});
    return false;
  }
  pf.putString("lapp", name);
  pf.putUInt("lsize", bi.len);
  if (run) {
    runApp();
  } else {
    toast("Installed", C_OK);
  }
  return true;
}

static void removeApp() {
  const esp_partition_t *t = appSlot();
  pf.putUInt("lsize", 0);
  pf.remove("lapp");
  clearBootSel();
  if (t) esp_partition_erase_range(t, 0, 0x1000);
}

// Экран после включения: приложение запустится само, любая клавиша открывает меню Kit
static void autoStart() {
  if (esp_reset_reason() == ESP_RST_SW) return;  // Kit перезапустился сам
  if (!pf.getBool("lauto", true)) return;
  String why;
  if (!launcherReady(why) || !appValid()) return;
  String nm = pf.getString("lapp", "");
  uint32_t t0 = millis();
  while (millis() - t0 < 3000) {
    Ev e = pollKeys();
    if (e.any) return;
    uint32_t el = millis() - t0;
    header("Cardputer Kit");
    txt("Starting", 120, 34, C_DIM, 2, A_C);
    txt(fit(nm, 220), 120, 56, C_TEXT, 2, A_C);
    cv.fillRoundRect(30, 84, 180, 6, 3, C_PANEL2);
    cv.fillRoundRect(30, 84, (int)(180 * el / 3000), 6, 3, ACC);
    footer("Any key - Kit menu");
    present();
    delay(20);
  }
  runApp();
}

static void binInfo(const String &path) {
  File f = SD.open(path, FILE_READ);
  if (!f) return;
  BinInfo bi = binProbe(f);
  uint32_t sz = f.size();
  f.close();
  std::vector<String> l;
  l.push_back(fit(baseName(path), 200, 0));
  l.push_back("file: " + fmtSize(sz));
  if (bi.ok) {
    char m[40];
    if (bi.merged) snprintf(m, sizeof m, "merged image, app at 0x%X", (unsigned)bi.off);
    else snprintf(m, sizeof m, "plain app image");
    l.push_back(m);
    l.push_back("app size: " + fmtSize(bi.len));
  } else {
    l.push_back(bi.why);
  }
  infoCard("Firmware", l);
}

static void binMenu(const String &path) {
  int r = popup("Firmware", {"Install and run", "Install only", "Info", "Hex view"});
  if (r == 0) installApp(path, true);
  else if (r == 1) installApp(path, false);
  else if (r == 2) binInfo(path);
  else if (r == 3) viewHex(path);
}

// ---------- определение типа файла по содержимому ----------

// Возвращает тип по первым байтам (png, jpg, bmp, wav, avi, bin, gif, zip, pdf, elf, mp3, ogg, flac, gz) или "".
static String sniffExt(const String &path) {
  File f = SD.open(path, FILE_READ);
  if (!f) return "";
  uint8_t b[16] = {0};
  int n = f.isDirectory() ? 0 : f.read(b, 16);
  f.close();
  if (n < 4) return "";
  if (b[0] == 0x89 && b[1] == 'P' && b[2] == 'N' && b[3] == 'G') return "png";
  if (b[0] == 0xFF && b[1] == 0xD8 && b[2] == 0xFF) return "jpg";
  if (n >= 10 && b[0] == 'B' && b[1] == 'M' && b[6] == 0 && b[7] == 0 && b[8] == 0 && b[9] == 0) return "bmp";
  if (n >= 12 && !memcmp(b, "RIFF", 4)) {
    if (!memcmp(b + 8, "WAVE", 4)) return "wav";
    if (!memcmp(b + 8, "AVI ", 4)) return "avi";
    return "";
  }
  if (!memcmp(b, "GIF8", 4)) return "gif";
  if (!memcmp(b, "PK\x03\x04", 4)) return "zip";
  if (!memcmp(b, "%PDF", 4)) return "pdf";
  if (b[0] == 0x7F && b[1] == 'E' && b[2] == 'L' && b[3] == 'F') return "elf";
  if (!memcmp(b, "OggS", 4)) return "ogg";
  if (!memcmp(b, "fLaC", 4)) return "flac";
  if (!memcmp(b, "ID3", 3) || (b[0] == 0xFF && (b[1] & 0xE0) == 0xE0)) return "mp3";
  if (b[0] == 0x1F && b[1] == 0x8B) return "gz";
  if (b[0] == 0xE9 && b[1] >= 1 && b[1] <= 16 && b[2] < 4) return "bin";  // образ приложения ESP32
  return "";
}

// Итоговый тип: содержимое важнее расширения
static String kindOf(const String &path) {
  String s = sniffExt(path);
  return s.length() ? s : extOf(path);
}

static const char *kindName(const String &k) {
  if (k == "png" || k == "jpg" || k == "jpeg" || k == "bmp") return "Image";
  if (k == "mjpeg" || k == "mjpg" || k == "avi") return "Video (MJPEG)";
  if (k == "wav") return "Audio (WAV)";
  if (k == "bin") return "Firmware / binary";
  if (k == "gif") return "GIF (not supported)";
  if (k == "zip") return "ZIP archive";
  if (k == "pdf") return "PDF document";
  if (k == "elf") return "ELF executable";
  if (k == "mp3" || k == "ogg" || k == "flac") return "Audio (not supported)";
  if (k == "gz") return "GZ archive";
  if (isTxtExt(k)) return "Text";
  return "Unknown";
}

static uint16_t kindColor(const String &e) {
  if (isImgExt(e)) return C_OK;
  if (isVidExt(e)) return C_BAD;
  if (e == "wav" || e == "bin") return ACC;
  if (isTxtExt(e)) return C_TEXT;
  return C_DIM;
}

// ---------- информация о файле ----------

static void fileInfo(const String &path, bool dir) {
  std::vector<String> l;
  l.push_back(fit(baseName(path), 206, 0));
  l.push_back(fit(parentDir(path), 206, 0));
  File f = SD.open(path, FILE_READ);
  if (f) {
    time_t t = f.getLastWrite();
    if (t > 86400L * 365) {
      struct tm tmv;
      localtime_r(&t, &tmv);
      char d[24];
      strftime(d, sizeof d, "%Y-%m-%d %H:%M", &tmv);
      l.push_back(String("changed: ") + d);
    }
    if (!dir) l.push_back("size: " + fmtSize(f.size()) + " (" + String((unsigned)f.size()) + " B)");
    f.close();
  }
  if (dir) {
    l.push_back("type: folder");
  } else {
    String k = kindOf(path);
    l.push_back(String("type: ") + kindName(k) + (k.length() ? " ." + k : ""));
    if (isImgExt(k)) {
      int w, h;
      if (imgSize(path, k, w, h)) l.push_back("pixels: " + String(w) + " x " + String(h));
    } else if (k == "bin") {
      File g = SD.open(path, FILE_READ);
      if (g) {
        BinInfo bi = binProbe(g);
        g.close();
        l.push_back(bi.ok ? (bi.merged ? "merged image" : "app image") : bi.why);
      }
    }
  }
  infoCard("Info", l);
}

// ---------- копирование ----------

static String clipPath;
static bool clipCut = false, clipDir = false;

static void copyBar(const char *title, uint32_t done, uint32_t total) {
  header(title);
  cv.drawRoundRect(20, 60, 200, 14, 5, ACC);
  int w = total ? (int)((uint64_t)196 * done / total) : 0;
  if (w > 0) cv.fillRoundRect(22, 62, w, 10, 3, ACC);
  char t[32];
  snprintf(t, sizeof t, "%u / %u KB", (unsigned)(done / 1024), (unsigned)(total / 1024));
  txt(t, 120, 84, C_DIM, 0, A_C);
  present();
}

static bool copyFileTo(const String &src, const String &dst) {
  File in = SD.open(src, FILE_READ);
  if (!in) return false;
  File out = SD.open(dst, FILE_WRITE);
  if (!out) {
    in.close();
    return false;
  }
  const size_t B = 8192;
  uint8_t *buf = (uint8_t *)malloc(B);
  if (!buf) {
    in.close();
    out.close();
    return false;
  }
  uint32_t total = in.size(), done = 0, shown = 0;
  bool ok = true;
  while (done < total) {
    int n = in.read(buf, B);
    if (n <= 0) {
      ok = false;
      break;
    }
    if ((int)out.write(buf, n) != n) {
      ok = false;
      break;
    }
    done += n;
    if (millis() - shown > 120) {
      shown = millis();
      copyBar("Copying...", done, total);
    }
  }
  free(buf);
  in.close();
  out.close();
  if (!ok) SD.remove(dst);
  return ok;
}

static String freeName(const String &dir, const String &name) {
  String p = joinPath(dir, name);
  if (!SD.exists(p)) return p;
  int d = name.lastIndexOf('.');
  String stem = d > 0 ? name.substring(0, d) : name;
  String ext = d > 0 ? name.substring(d) : String("");
  for (int i = 1; i < 100; i++) {
    p = joinPath(dir, stem + "_" + String(i) + ext);
    if (!SD.exists(p)) return p;
  }
  return p;
}

static void pasteHere(const String &dir) {
  if (!clipPath.length()) {
    toast("Clipboard is empty", C_WARN);
    return;
  }
  if (!SD.exists(clipPath)) {
    toast("Source is gone", C_BAD);
    clipPath = "";
    return;
  }
  if (clipDir && (dir == clipPath || dir.startsWith(clipPath + "/"))) {
    toast("Can't move folder into itself", C_BAD, 1500);
    return;
  }
  String dst = freeName(dir, baseName(clipPath));
  bool ok;
  if (clipCut) {
    ok = SD.rename(clipPath, dst);
    if (!ok && !clipDir) {
      ok = copyFileTo(clipPath, dst);
      if (ok) SD.remove(clipPath);
    }
  } else {
    if (clipDir) {
      toast("Folders: use Cut (X)", C_WARN, 1500);
      return;
    }
    ok = copyFileTo(clipPath, dst);
  }
  if (ok) {
    toast(clipCut ? "Moved" : "Copied", C_OK);
    if (clipCut) clipPath = "";
  } else {
    toast("Failed (no space?)", C_BAD, 1500);
  }
}

// ---------- открыть файл ----------

static void openAs(const String &path, const String &k) {
  if (isImgExt(k)) viewImage(path);
  else if (isVidExt(k)) viewVideo(path);
  else if (k == "wav") playFile(path);
  else if (k == "bin") binMenu(path);
  else viewText(path);  // текст; если это не текст, сам перейдёт в hex
}

static void viewFile(const String &path) {
  String k = kindOf(path);
  if (k == "gif" || k == "zip" || k == "pdf" || k == "elf" || k == "mp3" || k == "ogg" || k == "flac" || k == "gz") {
    int r = popup(kindName(k), {"Info", "Hex view", "As text"});
    if (r == 0) fileInfo(path, false);
    else if (r == 1) viewHex(path);
    else if (r == 2) viewText(path);
    return;
  }
  openAs(path, k);
}

// меню файла: Tab
static void fileMenu(const String &dir, const FEnt &it, bool &changed) {
  String p = joinPath(dir, it.name);
  std::vector<String> m;
  if (!it.dir) {
    m.push_back("Open");
    m.push_back("Open as text");
    m.push_back("Hex view");
  }
  m.push_back("Info");
  m.push_back("Rename");
  if (!it.dir) m.push_back("Copy");
  m.push_back("Cut (move)");
  m.push_back("Delete");
  int r = popup(fit(it.name, 170).c_str(), m);
  if (r < 0) return;
  String c = m[r];
  if (c == "Open") viewFile(p);
  else if (c == "Open as text") viewText(p);
  else if (c == "Hex view") viewHex(p);
  else if (c == "Info") fileInfo(p, it.dir);
  else if (c == "Copy" || c == "Cut (move)") {
    clipPath = p;
    clipCut = (c != "Copy");
    clipDir = it.dir;
    toast(clipCut ? "Cut. V to paste" : "Copied. V to paste", C_OK);
  } else if (c == "Rename") {
    String nn = it.name;
    if (textInput("Rename", nn, false, 60, 0) && nn.length() && nn != it.name && nn.indexOf('/') < 0) {
      bool ok = SD.rename(p, joinPath(dir, nn));
      toast(ok ? "Renamed" : "Failed", ok ? C_OK : C_BAD);
      changed = true;
    }
  } else if (c == "Delete") {
    if (confirmBox("Delete?")) {
      bool ok = it.dir ? SD.rmdir(p) : SD.remove(p);
      toast(ok ? "Deleted" : "Failed (folder not empty?)", ok ? C_OK : C_BAD);
      changed = true;
    }
  }
}

static void modFiles() {
  if (!sdMount()) {
    toast("No SD card (FAT32)", C_BAD, 1500);
    return;
  }
  String path = "/";
  std::vector<FEnt> list = listDir(path);
  int sel = 0, top = 0;
  std::vector<int> selStack;  // где стоял курсор в родительских папках
  while (true) {
    Ev e = pollKeys();
    int total = list.size();
    bool reload = false;
    if (e.any) {
      if (isBack(e)) {
        if (path == "/") break;
        path = parentDir(path);
        list = listDir(path);
        sel = selStack.empty() ? 0 : selStack.back();
        if (!selStack.empty()) selStack.pop_back();
        if (sel >= (int)list.size()) sel = list.size() ? list.size() - 1 : 0;
        top = 0;
      } else if (e.up && total) sel = (sel + total - 1) % total;
      else if (e.down && total) sel = (sel + 1) % total;
      else if (e.left && total) sel = sel > 6 ? sel - 6 : 0;
      else if (e.right && total) sel = sel + 6 < total ? sel + 6 : total - 1;
      else if (e.enter && total) {
        FEnt &it = list[sel];
        String p = joinPath(path, it.name);
        if (it.dir) {
          selStack.push_back(sel);
          path = p;
          list = listDir(path);
          sel = 0;
          top = 0;
        } else {
          viewFile(p);
        }
      } else if (e.tab && total) {
        FEnt it = list[sel];
        fileMenu(path, it, reload);
      } else if (e.chars.length()) {
        char c = e.chars[0];
        if (c == 'd' && total) {
          FEnt &it = list[sel];
          if (confirmBox("Delete?")) {
            String p = joinPath(path, it.name);
            bool ok = it.dir ? SD.rmdir(p) : SD.remove(p);
            toast(ok ? "Deleted" : "Failed (folder not empty?)", ok ? C_OK : C_BAD);
            reload = true;
          }
        } else if (c == 'i' && total) {
          fileInfo(joinPath(path, list[sel].name), list[sel].dir);
        } else if ((c == 'c' || c == 'x') && total) {
          clipPath = joinPath(path, list[sel].name);
          clipCut = (c == 'x');
          clipDir = list[sel].dir;
          toast(clipCut ? "Cut. V to paste" : "Copied. V to paste", C_OK);
        } else if (c == 'v') {
          pasteHere(path);
          reload = true;
        } else if (c == 'n') {
          String nn;
          if (textInput("New folder", nn, false, 40, 2) && nn.length()) {
            bool ok = SD.mkdir(joinPath(path, nn));
            toast(ok ? "Created" : "Failed", ok ? C_OK : C_BAD);
            reload = true;
          }
        } else if (c == 'r' && total) {
          FEnt it = list[sel];
          String nn = it.name;
          if (textInput("Rename", nn, false, 60, 0) && nn.length() && nn != it.name && nn.indexOf('/') < 0) {
            bool ok = SD.rename(joinPath(path, it.name), joinPath(path, nn));
            toast(ok ? "Renamed" : "Failed", ok ? C_OK : C_BAD);
            reload = true;
          }
        }
      }
    }
    if (reload) {
      list = listDir(path);
      if (sel >= (int)list.size()) sel = list.size() ? list.size() - 1 : 0;
    }
    total = list.size();
    const int vis = 6;
    if (sel < top) top = sel;
    if (sel >= top + vis) top = sel - vis + 1;
    header(fit(path, 170).c_str());
    if (clipPath.length()) {
      cv.fillRoundRect(206, 4, 28, 12, 3, clipCut ? C_WARN : C_OK);
      txt(clipCut ? "CUT" : "COPY", 220, 5, C_BG, 0, A_C);
    }
    if (!total) txt("Empty folder", 120, 62, C_DIM, 2, A_C);
    for (int i = 0; i < vis && top + i < total; i++) {
      FEnt &it = list[top + i];
      int y = 22 + i * 16;
      bool s = (top + i == sel);
      rowBG(y, s);
      if (it.dir) {
        cv.fillRoundRect(9, y + 4, 12, 8, 1, C_WARN);
        cv.fillRect(9, y + 2, 5, 3, C_WARN);
      } else {
        cv.drawRoundRect(10, y + 2, 9, 12, 1, kindColor(extOf(it.name)));
        cv.drawFastHLine(12, y + 6, 5, kindColor(extOf(it.name)));
        cv.drawFastHLine(12, y + 9, 5, kindColor(extOf(it.name)));
      }
      txt(fit(it.name, 150), 26, y, s ? C_TEXT : C_DIM, 2, A_L);
      if (!it.dir) txt(fmtSize(it.size), 226, y + 4, C_DIM, 0, A_R);
    }
    scrollbar(total, top, vis, 22, 96);
    footer("Enter open  Tab menu  N new  V paste  ` up");
    present();
    delay(12);
  }
}

// =====================================================================
//  Модуль: Apps (лаунчер: запуск прошивок .bin с SD)
// =====================================================================

struct AppEnt {
  String path, name;
  uint32_t size;
};

static int appScanFrame = 0;

static void appScanDir(std::vector<AppEnt> &v, const String &d, int depth) {
  for (auto &e : listDir(d)) {
    if ((++appScanFrame & 7) == 0) {
      char lbl[28];
      snprintf(lbl, sizeof lbl, "Scanning SD... %u", (unsigned)v.size());
      loadingScreen(lbl, appScanFrame);
    }
    String p = joinPath(d, e.name);
    if (e.dir) {
      if (depth < 2 && e.name != "System Volume Information" && e.name[0] != '.') appScanDir(v, p, depth + 1);
    } else if (extOf(e.name) == "bin" && e.size > 0x4000) {
      v.push_back({p, e.name, e.size});
    }
    if (v.size() >= 120) return;
  }
}

static std::vector<AppEnt> appScan() {
  std::vector<AppEnt> v;
  appScanFrame = 0;
  loadingScreen("Scanning SD...", 0);
  String root = "/";
  appScanDir(v, root, 0);
  std::sort(v.begin(), v.end(), [](const AppEnt &a, const AppEnt &b) { return strcasecmp(a.name.c_str(), b.name.c_str()) < 0; });
  return v;
}

static void appsStatus() {
  String why;
  bool can = launcherReady(why);
  const esp_partition_t *run = esp_ota_get_running_partition();
  const esp_partition_t *slot = appSlot();
  esp_reset_reason_t rr = esp_reset_reason();
  const char *rs = rr == ESP_RST_POWERON ? "power-on" : rr == ESP_RST_SW ? "restart" : rr == ESP_RST_PANIC ? "PANIC" : rr == ESP_RST_EXT ? "reset pin" : rr == ESP_RST_BROWNOUT ? "brownout" : "other";
  std::vector<String> L;
  L.push_back(String("Kit runs from: ") + (run && run->subtype == ESP_PARTITION_SUBTYPE_APP_TEST ? "test slot" : "other slot"));
  L.push_back(String("Bootloader: ") + (bootloaderIsKit() ? "Kit launcher" : "standard"));
  L.push_back(String("App slot: ") + (slot ? fmtSize(slot->size) : String("none")));
  L.push_back(String("Installed: ") + (appValid() ? pf.getString("lapp", "?") : String("nothing")));
  L.push_back(String("Last reset: ") + rs);
  L.push_back(String("Launcher: ") + (can ? "ready" : why));
  infoCard("Launcher", L);
}

static void modApps() {
  if (!sdMount()) {
    toast("No SD card (FAT32)", C_BAD, 1500);
    return;
  }
  std::vector<AppEnt> list = appScan();
  String why;
  bool can = launcherReady(why);
  int sel = 0, top = 0;
  while (true) {
    bool inst = appValid();
    String instName = pf.getString("lapp", "");
    int base = inst ? 1 : 0;
    int total = base + (int)list.size();
    Ev e = pollKeys();
    if (e.any) {
      if (isBack(e)) break;
      if (e.up && total) sel = (sel + total - 1) % total;
      else if (e.down && total) sel = (sel + 1) % total;
      else if (e.enter && total) {
        if (sel < base) {
          if (!can) infoCard("Can't start", {why});
          else runApp();
        } else {
          binMenu(list[sel - base].path);
        }
      } else if (e.tab && sel < base && inst) {
        int r = popup(fit(instName, 170).c_str(), {"Run", "Remove"});
        if (r == 0) runApp();
        else if (r == 1 && confirmBox("Remove app?")) removeApp();
      } else if (e.chars.length()) {
        char c = e.chars[0];
        if (c == 'r') {
          list = appScan();
          sel = 0;
          top = 0;
        } else if (c == 'i') {
          appsStatus();
        } else if (c == 'a') {
          bool on = !pf.getBool("lauto", true);
          pf.putBool("lauto", on);
          toast(on ? "Autostart on" : "Autostart off", on ? C_OK : C_DIM, 700);
        }
      }
    }
    inst = appValid();
    base = inst ? 1 : 0;
    total = base + (int)list.size();
    if (sel >= total) sel = total ? total - 1 : 0;
    const int vis = 5;
    if (sel < top) top = sel;
    if (sel >= top + vis) top = sel - vis + 1;
    header("Apps");
    if (!can) txt("view only", 232, 5, C_WARN, 0, A_R);
    if (!total) {
      txt("No .bin files", 120, 46, C_DIM, 2, A_C);
      txt("Put firmware on the SD card", 120, 70, C_DIM, 0, A_C);
    }
    for (int i = 0; i < vis && top + i < total; i++) {
      int r = top + i;
      int y = 22 + i * 19;
      bool s = (r == sel);
      cv.fillRoundRect(3, y, 226, 17, 4, s ? shade(ACC, 38) : C_PANEL);
      if (s) cv.fillRect(3, y + 3, 2, 11, ACC);
      if (r < base) {
        txt(fit("> " + pf.getString("lapp", ""), 214), 10, y + 1, s ? C_TEXT : ACC, 2, A_L);
      } else {
        AppEnt &a = list[r - base];
        txt(fit(a.name, 150), 10, y + 1, s ? C_TEXT : C_DIM, 2, A_L);
        txt(fmtSize(a.size), 224, y + 5, C_DIM, 0, A_R);
      }
    }
    scrollbar(total, top, vis, 22, 95);
    footer(pf.getBool("lauto", true) ? "Enter  R rescan  A auto:on  I info" : "Enter  R rescan  A auto:off  I info");
    present();
    delay(12);
  }
}

// =====================================================================
//  Модуль: USB (клавиатура, мышь-гироскоп, SD-карта как флешка)
//  Выход из любого режима перезапускает Kit (USB-стек нельзя выгрузить).
// =====================================================================

typedef std::remove_cv<std::remove_reference<decltype(M5Cardputer.Keyboard.keysState())>::type>::type KS;

static USBHIDKeyboard hidKb;
static USBHIDMouse hidMouse;
static USBMSC msc;
static volatile uint32_t mscR = 0, mscW = 0;

static void usbBegin(const char *product) {
  USB.manufacturerName("M5Stack");
  USB.productName(product);
  USB.begin();
}

static void usbLeave() {
  header("USB");
  txt("Restarting...", 120, 56, C_TEXT, 2, A_C);
  present();
  delay(300);
  ESP.restart();
}

// ---------- клавиатура ----------

static void kbSend(const KS &st) {
  if (st.ctrl) hidKb.press(KEY_LEFT_CTRL);
  if (st.alt) hidKb.press(KEY_LEFT_ALT);
  if (st.opt) hidKb.press(KEY_LEFT_GUI);
  bool sp = false;
  for (char c : st.word) {
    uint8_t k = 0;
    if (c == ' ') sp = true;
    if (st.fn) {  // Fn: стрелки ; . , /   Esc `   F1-F12 на цифрах
      if (c == ';') k = KEY_UP_ARROW;
      else if (c == '.') k = KEY_DOWN_ARROW;
      else if (c == ',') k = KEY_LEFT_ARROW;
      else if (c == '/') k = KEY_RIGHT_ARROW;
      else if (c == '`') k = KEY_ESC;
      else if (c >= '1' && c <= '9') k = KEY_F1 + (c - '1');
      else if (c == '0') k = KEY_F10;
      else if (c == '-') k = KEY_F11;
      else if (c == '=') k = KEY_F12;
    }
    if (!k) k = (uint8_t)c;
    hidKb.write(k);
  }
  if (st.space && !sp) hidKb.write(' ');
  if (st.tab) hidKb.write(KEY_TAB);
  if (st.enter) hidKb.write(KEY_RETURN);
  if (st.del) hidKb.write(st.fn ? KEY_DELETE : KEY_BACKSPACE);
  hidKb.releaseAll();
}

static void usbKeyboard() {
  hidKb.begin();
  usbBegin("Cardputer Keyboard");
  KS cur;
  bool have = false;
  uint32_t n = 0, heldAt = 0, lastRep = 0, drawAt = 0;
  String last = "-";
  while (true) {
    M5Cardputer.update();
    bool pressed = M5Cardputer.Keyboard.isPressed();
    uint32_t now = millis();
    if (M5Cardputer.Keyboard.isChange() && pressed) {
      cur = M5Cardputer.Keyboard.keysState();
      have = true;
      wake();
      if (cur.fn && cur.enter) break;
      kbSend(cur);
      n++;
      last = "";
      if (cur.ctrl) last += "Ctrl+";
      if (cur.alt) last += "Alt+";
      if (cur.opt) last += "Opt+";
      if (cur.fn) last += "Fn+";
      for (char c : cur.word) last += c;
      if (cur.tab) last += "Tab";
      if (cur.enter) last += "Enter";
      if (cur.del) last += "Del";
      if (cur.space && last.indexOf(' ') < 0) last += "Space";
      heldAt = lastRep = now;
    } else if (!pressed) {
      have = false;
    } else if (have && now - heldAt > 450 && now - lastRep > 60) {  // повтор при удержании
      lastRep = now;
      kbSend(cur);
    }
    if (now - drawAt > 60) {
      drawAt = now;
      header("USB Keyboard");
      txt("Cardputer is a keyboard now", 120, 28, C_TEXT, 2, A_C);
      txt("Plug USB-C into the computer", 120, 46, C_DIM, 0, A_C);
      cv.fillRoundRect(20, 62, 200, 30, 6, C_PANEL);
      cv.drawRoundRect(20, 62, 200, 30, 6, ACC);
      txt(fit(last, 188), 120, 77, ACC, 2, A_MC);
      char b[32];
      snprintf(b, sizeof b, "keys sent: %u", (unsigned)n);
      txt(b, 120, 98, C_DIM, 0, A_C);
      footer("Fn: arrows ; . , /   Esc `   F1-F12   |   Fn+Enter exit");
      present();
    }
    delay(3);
  }
  hidKb.releaseAll();
  usbLeave();
}

// ---------- BadUSB: Ducky Script со своей SD-карты ----------
// Автоматизация СВОЕГО компьютера: макросы, настройка, резервные скрипты.
// Kit не притворяется другим устройством и не обходит защиту - это та же USB-клавиатура,
// что и выше, просто текст для неё берётся из файла, а не с клавиш.

static uint8_t duckyKeyCode(const String &w) {
  if (w == "ENTER") return KEY_RETURN;
  if (w == "TAB") return KEY_TAB;
  if (w == "SPACE") return ' ';
  if (w == "ESC" || w == "ESCAPE") return KEY_ESC;
  if (w == "BACKSPACE") return KEY_BACKSPACE;
  if (w == "DELETE" || w == "DEL") return KEY_DELETE;
  if (w == "HOME") return KEY_HOME;
  if (w == "END") return KEY_END;
  if (w == "INSERT") return KEY_INSERT;
  if (w == "PAGEUP") return KEY_PAGE_UP;
  if (w == "PAGEDOWN") return KEY_PAGE_DOWN;
  if (w == "CAPSLOCK") return KEY_CAPS_LOCK;
  if (w == "UP" || w == "UPARROW") return KEY_UP_ARROW;
  if (w == "DOWN" || w == "DOWNARROW") return KEY_DOWN_ARROW;
  if (w == "LEFT" || w == "LEFTARROW") return KEY_LEFT_ARROW;
  if (w == "RIGHT" || w == "RIGHTARROW") return KEY_RIGHT_ARROW;
  if (w.length() >= 2 && w[0] == 'F') {
    int n = w.substring(1).toInt();
    if (n >= 1 && n <= 12) return KEY_F1 + (n - 1);
  }
  return 0;
}

static bool duckyModCode(const String &w, uint8_t &code) {
  if (w == "CTRL" || w == "CONTROL") code = KEY_LEFT_CTRL;
  else if (w == "SHIFT") code = KEY_LEFT_SHIFT;
  else if (w == "ALT") code = KEY_LEFT_ALT;
  else if (w == "GUI" || w == "WINDOWS" || w == "CMD") code = KEY_LEFT_GUI;
  else return false;
  return true;
}

static void duckyRun(const String &path) {
  File f = SD.open(path, FILE_READ);
  if (!f) {
    toast("Can't open file", C_BAD, 1000);
    return;
  }
  for (int s = 3; s > 0; s--) {  // время переключиться на нужное окно
    header("BadUSB");
    char b[20];
    snprintf(b, sizeof b, "Starting in %d...", s);
    txt(b, 120, 50, ACC, 2, A_C);
    txt("switch to the target window", 120, 76, C_DIM, 0, A_C);
    footer("` cancel");
    present();
    uint32_t t0 = millis();
    bool cancel = false;
    while (millis() - t0 < 1000) {
      Ev e = pollKeys();
      if (e.any && isBack(e)) {
        cancel = true;
        break;
      }
      delay(10);
    }
    if (cancel) {
      f.close();
      return;
    }
  }
  hidKb.begin();
  usbBegin("Cardputer Keyboard");
  delay(500);  // дать хосту опознать устройство
  uint32_t defDelay = 0;
  int line = 0;
  bool stop = false;
  while (f.available() && !stop) {
    String ln = f.readStringUntil('\n');
    ln.trim();
    line++;
    String cmd = ln;
    int sp = ln.indexOf(' ');
    String arg = "";
    if (sp >= 0) {
      cmd = ln.substring(0, sp);
      arg = ln.substring(sp + 1);
    }
    String cmdU = cmd;
    cmdU.toUpperCase();
    if (!ln.length() || cmdU == "REM") {
      // пусто или комментарий
    } else if (cmdU == "STRING" || cmdU == "STRINGLN") {
      for (size_t i = 0; i < arg.length(); i++) hidKb.write((uint8_t)arg[i]);
      if (cmdU == "STRINGLN") hidKb.write(KEY_RETURN);
    } else if (cmdU == "DELAY") {
      delay((uint32_t)arg.toInt());
    } else if (cmdU == "DEFAULTDELAY" || cmdU == "DEFAULT_DELAY") {
      defDelay = (uint32_t)arg.toInt();
    } else {
      // строка модификаторов и/или одной клавиши через пробел: CTRL ALT DEL, GUI r, ...
      std::vector<String> parts;
      String rest = ln;
      int p;
      while ((p = rest.indexOf(' ')) >= 0) {
        parts.push_back(rest.substring(0, p));
        rest = rest.substring(p + 1);
      }
      if (rest.length()) parts.push_back(rest);
      std::vector<uint8_t> mods;
      uint8_t finalCode = 0;
      for (auto &part : parts) {
        String w = part;
        w.toUpperCase();
        uint8_t mc;
        if (duckyModCode(w, mc)) mods.push_back(mc);
        else {
          uint8_t kc = duckyKeyCode(w);
          if (kc) finalCode = kc;
          else if (part.length() == 1) finalCode = (uint8_t)part[0];
        }
      }
      if (mods.size() || finalCode) {
        for (auto m : mods) hidKb.press(m);
        if (finalCode) hidKb.write(finalCode);
        hidKb.releaseAll();
      }
    }
    if (defDelay) delay(defDelay);
    else delay(4);
    if ((line & 7) == 0) {
      Ev e = pollKeys();
      header("BadUSB");
      char b[20];
      snprintf(b, sizeof b, "line %d", line);
      txt("Running...", 120, 50, ACC, 2, A_C);
      txt(b, 120, 74, C_DIM, 0, A_C);
      footer("` stop");
      present();
      if (e.any && isBack(e)) stop = true;
    }
  }
  f.close();
  hidKb.releaseAll();
  toast(stop ? "Stopped" : "Done", stop ? C_WARN : C_OK, 1000);
  usbLeave();
}

static void duckyList() {
  SD.mkdir("/ducky");
  File d = SD.open("/ducky");
  std::vector<String> names;
  if (d) {
    File e = d.openNextFile();
    while (e) {
      String n = e.name();
      if (!e.isDirectory() && (n.endsWith(".txt") || n.endsWith(".dd"))) names.push_back(n);
      e = d.openNextFile();
    }
  }
  if (names.empty()) {
    infoCard("BadUSB", {"No scripts in /ducky", "Put a Ducky Script .txt", "file on the SD card first"});
    return;
  }
  std::sort(names.begin(), names.end());
  int r = popup("Run script", names);
  if (r < 0) return;
  duckyRun("/ducky/" + names[r]);
}

static void modBadusb() {
  if (!sdMount()) {
    toast("No SD card", C_BAD, 1200);
    return;
  }
  int r = popup("BadUSB", {"Run script", "Syntax help"});
  if (r == 0) duckyList();
  else if (r == 1)
    infoCard("Ducky Script", {"STRING text   STRINGLN text", "ENTER TAB ESC SPACE DELETE", "DELAY ms   DEFAULTDELAY ms",
                               "CTRL ALT GUI SHIFT + key", "REM comment   /ducky/*.txt"});
}

// ---------- мышь на гироскопе ----------

static void usbMouse() {
  if (!M5.Imu.isEnabled()) {
    toast("IMU not found", C_BAD, 1500);
    return;
  }
  hidMouse.begin();
  usbBegin("Cardputer Mouse");
  float bias[3] = {0, 0, 0};
  gyroCalib(bias);
  uint8_t flags = pf.getUChar("msf", 0);  // 1 инверт X, 2 инверт Y, 4 обмен осей
  int sens = pf.getUChar("mss", 5);
  bool paused = false, lb = false, rb = false, mb = false;
  float accX = 0, accY = 0;
  uint32_t tPrev = micros(), drawAt = 0;
  while (true) {
    M5Cardputer.update();
    bool any = M5Cardputer.Keyboard.isPressed();
    auto &st = M5Cardputer.Keyboard.keysState();
    if (M5Cardputer.Keyboard.isChange() && any) {
      wake();
      bool leave = false;
      for (char c : st.word) {
        if (c == '`') leave = true;
        else if (c == 'x') flags ^= 1;
        else if (c == 'y') flags ^= 2;
        else if (c == 's') flags ^= 4;
        else if (c == '=' || c == '+') sens = clampi(sens + 1, 1, 10);
        else if (c == '-') sens = clampi(sens - 1, 1, 10);
        else if (c == ';') hidMouse.move(0, 0, 1);
        else if (c == '.') hidMouse.move(0, 0, -1);
        else if (c == 'c') {
          gyroCalib(bias);
          tPrev = micros();
        }
      }
      if (st.tab) paused = !paused;
      pf.putUChar("msf", flags);
      pf.putUChar("mss", (uint8_t)sens);
      if (leave) break;
    }
    bool wl = any && st.enter, wr = any && st.del, wm = any && st.space;
    if (wl != lb) {
      lb = wl;
      if (lb) hidMouse.press(MOUSE_LEFT);
      else hidMouse.release(MOUSE_LEFT);
    }
    if (wr != rb) {
      rb = wr;
      if (rb) hidMouse.press(MOUSE_RIGHT);
      else hidMouse.release(MOUSE_RIGHT);
    }
    if (wm != mb) {
      mb = wm;
      if (mb) hidMouse.press(MOUSE_MIDDLE);
      else hidMouse.release(MOUSE_MIDDLE);
    }
    M5.Imu.update();
    auto d = M5.Imu.getImuData();
    uint32_t nowU = micros();
    float dt = (nowU - tPrev) / 1e6f;
    tPrev = nowU;
    if (dt > 0.1f) dt = 0.1f;
    float hx = -(d.gyro.z - bias[2]), hy = -(d.gyro.x - bias[0]);
    if (flags & 4) std::swap(hx, hy);
    if (flags & 1) hx = -hx;
    if (flags & 2) hy = -hy;
    if (fabsf(hx) < 1.2f) hx = 0;
    if (fabsf(hy) < 1.2f) hy = 0;
    if (!paused) {
      accX += hx * dt * sens * 2.0f;
      accY += hy * dt * sens * 2.0f;
      int mx = (int)accX, my = (int)accY;
      accX -= mx;
      accY -= my;
      mx = clampi(mx, -127, 127);
      my = clampi(my, -127, 127);
      if (mx || my) hidMouse.move((int8_t)mx, (int8_t)my);
    }
    uint32_t now = millis();
    if (now - drawAt > 50) {
      drawAt = now;
      header("USB Mouse");
      txt(paused ? "PAUSED" : "Gyro mouse", 120, 24, paused ? C_WARN : C_OK, 4, A_C);
      char b[32];
      snprintf(b, sizeof b, "speed %d", sens);
      txt(b, 8, 60, C_TEXT, 2, A_L);
      cv.fillRoundRect(80, 64, 120, 7, 3, C_PANEL2);
      cv.fillRoundRect(80, 64, sens * 12, 7, 3, ACC);
      txt("Enter left   Del right   Space middle", 120, 82, C_DIM, 0, A_C);
      txt("; . scroll   Tab pause   C calibrate", 120, 93, C_DIM, 0, A_C);
      txt("X Y S flip axes   - = speed", 120, 104, C_DIM, 0, A_C);
      footer("tilt and turn the Cardputer   ` exit");
      present();
    }
    delay(3);
  }
  hidMouse.release(MOUSE_ALL);
  usbLeave();
}

// ---------- SD-карта как флешка ----------

static int32_t mscRead(uint32_t lba, uint32_t offset, void *buf, uint32_t size) {
  uint8_t *p = (uint8_t *)buf;
  for (uint32_t i = 0; i < size / 512; i++)
    if (!SD.readRAW(p + i * 512, lba + i)) return -1;
  mscR += size;
  return (int32_t)size;
}

static int32_t mscWrite(uint32_t lba, uint32_t offset, uint8_t *buf, uint32_t size) {
  for (uint32_t i = 0; i < size / 512; i++)
    if (!SD.writeRAW(buf + i * 512, lba + i)) return -1;
  mscW += size;
  return (int32_t)size;
}

static bool mscStartStop(uint8_t power, bool start, bool eject) { return true; }

static void usbDisk() {
  if (!sdMount()) {
    toast("No SD card (FAT32)", C_BAD, 1500);
    return;
  }
  uint32_t sectors = SD.numSectors();
  if (!sectors) {
    toast("Card not readable", C_BAD, 1500);
    return;
  }
  msc.vendorID("M5Stack");
  msc.productID("Cardputer SD");
  msc.productRevision("1.0");
  msc.onRead(mscRead);
  msc.onWrite(mscWrite);
  msc.onStartStop(mscStartStop);
  msc.mediaPresent(true);
  msc.begin(sectors, 512);
  usbBegin("Cardputer SD");
  uint32_t drawAt = 0;
  while (true) {
    Ev e = pollKeys();
    if (e.any && isBack(e)) {
      if (confirmBox("Ejected on the PC?")) break;
    }
    uint32_t now = millis();
    if (now - drawAt > 150) {
      drawAt = now;
      header("USB Drive");
      txt("SD card is a USB drive", 120, 26, C_TEXT, 2, A_C);
      char b[48];
      txt("size " + fmtSize((uint64_t)sectors * 512), 120, 48, C_DIM, 0, A_C);
      snprintf(b, sizeof b, "read %lu KB", (unsigned long)(mscR / 1024));
      txt(b, 60, 70, C_OK, 2, A_C);
      snprintf(b, sizeof b, "write %lu KB", (unsigned long)(mscW / 1024));
      txt(b, 180, 70, C_WARN, 2, A_C);
      txt("Eject the drive on the PC first,", 120, 96, C_DIM, 0, A_C);
      txt("then exit. Kit restarts after exit.", 120, 107, C_DIM, 0, A_C);
      footer("` exit");
      present();
    }
    delay(10);
  }
  msc.mediaPresent(false);
  usbLeave();
}

static void modUsb() {
  int r = popup("USB mode", {"Keyboard", "BadUSB script", "Mouse (gyro)", "SD card drive"});
  if (r < 0) return;
  if (r == 0) usbKeyboard();
  else if (r == 1) modBadusb();
  else if (r == 2) usbMouse();
  else usbDisk();
}

// =====================================================================
//  Модуль: точка доступа и веб-панель для телефона
// =====================================================================

static WebServer web(80);
static String apSsid, apPass, apMsg, apEvent;
static uint32_t apMsgAt = 0;
static bool apOn = false;
static bool apRoutesDone = false;
static File upFile;
static String upName;

static const char AP_CSS[] =
    "body{font-family:system-ui,sans-serif;background:#0b0e18;color:#e9edfa;margin:0 auto;padding:14px;max-width:560px}"
    "a{color:#4cd2f5;text-decoration:none}h1{font-size:20px;margin:6px 0 10px}h2{font-size:15px;margin:14px 0 4px;color:#8a92b0}"
    ".nav{display:flex;gap:8px;flex-wrap:wrap;margin-bottom:8px}.nav a{background:#161a2a;padding:8px 12px;border-radius:10px}"
    ".card{background:#161a2a;border-radius:12px;padding:12px;margin:8px 0;word-break:break-word}"
    ".row{display:flex;justify-content:space-between;gap:10px;align-items:center}"
    "input[type=text]{width:100%;box-sizing:border-box;padding:11px;border-radius:8px;border:1px solid #2a3050;"
    "background:#0b0e18;color:#fff;font-size:16px;margin-bottom:8px}"
    "input[type=submit]{background:#28c8f0;color:#041018;border:0;border-radius:8px;padding:10px 14px;font-size:15px;margin:3px 2px}"
    "small{color:#8a92b0}";

static String htmlEsc(const String &s) {
  String o;
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '&') o += "&amp;";
    else if (c == '<') o += "&lt;";
    else if (c == '>') o += "&gt;";
    else if (c == '"') o += "&quot;";
    else if (c == '\'') o += "&#39;";
    else o += c;
  }
  return o;
}

static String urlEnc(const String &s) {
  String o;
  char b[4];
  for (size_t i = 0; i < s.length(); i++) {
    unsigned char c = s[i];
    if (isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~' || c == '/') {
      o += (char)c;
    } else {
      snprintf(b, sizeof b, "%%%02X", c);
      o += b;
    }
  }
  return o;
}

static bool safePath(const String &p) { return p.length() > 0 && p[0] == '/' && p.indexOf("..") < 0; }

// русский текст -> латиница (шрифт экрана знает только ASCII)
static String translit(const String &in) {
  static const char *const TR[32] = {"A", "B", "V", "G", "D", "E", "Zh", "Z", "I", "Y", "K", "L", "M", "N", "O", "P",
                                     "R", "S", "T", "U", "F", "Kh", "Ts", "Ch", "Sh", "Sch", "'", "Y", "'", "E", "Yu", "Ya"};
  String o;
  size_t n = in.length();
  for (size_t i = 0; i < n; i++) {
    unsigned char c = in[i];
    if (c < 0x80) {
      if (c >= 32 && c < 127) o += (char)c;
    } else if ((c == 0xD0 || c == 0xD1) && i + 1 < n) {
      unsigned char d = in[i + 1];
      i++;
      uint16_t cp = ((c & 0x1F) << 6) | (d & 0x3F);
      if (cp == 0x0401) o += "Yo";
      else if (cp == 0x0451) o += "yo";
      else if (cp >= 0x0410 && cp <= 0x042F) o += TR[cp - 0x0410];
      else if (cp >= 0x0430 && cp <= 0x044F) {
        String t = TR[cp - 0x0430];
        t.toLowerCase();
        o += t;
      } else o += '?';
    } else if (c >= 0xC0) {
      o += '?';
      while (i + 1 < n && ((unsigned char)in[i + 1] & 0xC0) == 0x80) i++;
    }
  }
  return o;
}

static void sendPage(const String &title, const String &body) {
  String h = "<!doctype html><html lang=ru><head><meta charset=utf-8>"
             "<meta name=viewport content='width=device-width,initial-scale=1'><title>" +
             htmlEsc(title) + "</title><style>" + String(AP_CSS) + "</style></head><body><h1>Cardputer · " + htmlEsc(title) +
             "</h1><div class=nav><a href=/>Главная</a><a href=/notes>Заметки</a><a href=/ir>ИК-пульт</a>"
             "<a href=/files>Файлы</a></div>" +
             body + "</body></html>";
  web.send(200, "text/html; charset=utf-8", h);
}

static void apUpload() {
  HTTPUpload &u = web.upload();
  if (u.status == UPLOAD_FILE_START) {
    upName = "";
    for (size_t i = 0; i < u.filename.length() && i < 40; i++) {
      char c = u.filename[i];
      upName += (isalnum((unsigned char)c) || c == '.' || c == '-' || c == '_') ? c : '_';
    }
    if (!upName.length()) upName = "file.bin";
    if (sdMount()) {
      SD.mkdir("/cpkit");
      SD.mkdir("/cpkit/upload");
      upFile = SD.open("/cpkit/upload/" + upName, FILE_WRITE);
    }
  } else if (u.status == UPLOAD_FILE_WRITE) {
    if (upFile) upFile.write(u.buf, u.currentSize);
  } else if (u.status == UPLOAD_FILE_END) {
    if (upFile) {
      upFile.close();
      apEvent = "uploaded " + upName;
    }
  }
}

static void apRoutes() {
  if (apRoutesDone) return;
  apRoutesDone = true;

  web.on("/", HTTP_GET, []() {
    batRefresh(true);
    char bt[16];
    if (batPct >= 0) snprintf(bt, sizeof bt, "%d%%", batPct);
    else snprintf(bt, sizeof bt, "?");
    char b1[220];
    snprintf(b1, sizeof b1, "Батарея: %s (%.2f В)%s<br>Свободная память: %u КБ<br>Работает: %u мин<br>Телефонов подключено: %d", bt,
             batMv / 1000.0f, batChg ? ", заряжается" : "", (unsigned)(ESP.getFreeHeap() / 1024), (unsigned)(millis() / 60000),
             (int)WiFi.softAPgetStationNum());
    String b = String("<div class=card><b>Состояние</b><br>") + b1 + "</div>";
    b += "<div class=card><b>Сообщение на экран</b><form method=post action=/msg>"
         "<input type=text name=t placeholder='Текст' maxlength=80><input type=submit value='Показать на экране'></form>"
         "<small>Русский текст превращается в латиницу.</small></div>";
    sendPage("Главная", b);
  });

  web.on("/msg", HTTP_POST, []() {
    String t = translit(web.arg("t"));
    if (t.length() > 80) t = t.substring(0, 80);
    if (t.length()) {
      apMsg = t;
      apMsgAt = millis();
      apEvent = "message";
    }
    web.sendHeader("Location", "/");
    web.send(303);
  });

  web.on("/notes", HTTP_GET, []() {
    std::vector<String> v = notesLoad();
    String b = "<div class=card><form method=post action=/notes/add><input type=text name=t placeholder='Новая заметка' "
               "maxlength=100><input type=submit value='Добавить'></form>"
               "<small>Русский текст сохраняется латиницей: экран устройства показывает только латиницу.</small></div>";
    for (size_t i = 0; i < v.size(); i++) {
      b += "<div class='card row'><span>" + htmlEsc(v[i]) + "</span><form method=post action=/notes/del>"
           "<input type=hidden name=i value=" + String((int)i) + "><input type=submit value='Удалить'></form></div>";
    }
    if (v.empty()) b += "<div class=card><small>Заметок пока нет.</small></div>";
    sendPage("Заметки", b);
  });

  web.on("/notes/add", HTTP_POST, []() {
    String t = translit(web.arg("t"));
    if (t.length() > 100) t = t.substring(0, 100);
    if (t.length()) {
      std::vector<String> v = notesLoad();
      v.insert(v.begin(), t);
      if (notesStore(v, true)) apEvent = "note added";
    }
    web.sendHeader("Location", "/notes");
    web.send(303);
  });

  web.on("/notes/del", HTTP_POST, []() {
    int i = web.arg("i").toInt();
    std::vector<String> v = notesLoad();
    if (i >= 0 && i < (int)v.size()) {
      v.erase(v.begin() + i);
      notesStore(v, true);
      apEvent = "note deleted";
    }
    web.sendHeader("Location", "/notes");
    web.send(303);
  });

  web.on("/ir", HTTP_GET, []() {
    String b;
    std::vector<String> rem = irRemotes();
    if (rem.empty()) b = "<div class=card>Кнопок пока нет. Добавьте их на устройстве: модуль IR.</div>";
    for (auto &r : rem) {
      b += "<h2>" + htmlEsc(r) + "</h2><div class=card>";
      for (size_t i = 0; i < irb.size(); i++) {
        if (r != irb[i].remote) continue;
        b += "<form method=post action=/ir/send style='display:inline'><input type=hidden name=i value=" + String((int)i) +
             "><input type=submit value='" + htmlEsc(String(irb[i].name)) + "'></form>";
      }
      b += "</div>";
    }
    sendPage("ИК-пульт", b);
  });

  web.on("/ir/send", HTTP_POST, []() {
    int i = web.arg("i").toInt();
    if (i >= 0 && i < (int)irb.size()) {
      irSend(irb[i]);
      apEvent = "IR " + String(irb[i].name);
    }
    web.sendHeader("Location", "/ir");
    web.send(303);
  });

  web.on("/files", HTTP_GET, []() {
    if (!sdMount()) {
      sendPage("Файлы", "<div class=card>SD-карта не найдена.</div>");
      return;
    }
    String p = web.hasArg("p") ? web.arg("p") : String("/");
    if (!safePath(p)) p = "/";
    std::vector<FEnt> list = listDir(p);
    String b = "<div class=card><small>" + htmlEsc(p) + "</small></div>";
    if (p != "/") {
      int sl = p.lastIndexOf('/');
      String up = sl <= 0 ? String("/") : p.substring(0, sl);
      b += "<div class=card><a href='/files?p=" + urlEnc(up) + "'>← Вверх</a></div>";
    }
    for (auto &e : list) {
      String fp = joinPath(p, e.name);
      if (e.dir) b += "<div class=card><a href='/files?p=" + urlEnc(fp) + "'>[папка] " + htmlEsc(e.name) + "</a></div>";
      else b += "<div class='card row'><a href='/dl?p=" + urlEnc(fp) + "'>" + htmlEsc(e.name) + "</a><small>" + fmtSize(e.size) + "</small></div>";
    }
    b += "<div class=card><b>Загрузить на устройство</b><br><small>Файл попадёт в /cpkit/upload/</small>"
         "<form method=post action=/up enctype=multipart/form-data><input type=file name=f> "
         "<input type=submit value='Загрузить'></form></div>";
    sendPage("Файлы", b);
  });

  web.on("/dl", HTTP_GET, []() {
    String p = web.arg("p");
    if (!safePath(p) || !sdMount()) {
      web.send(404, "text/plain", "not found");
      return;
    }
    File f = SD.open(p, FILE_READ);
    if (!f || f.isDirectory()) {
      web.send(404, "text/plain", "not found");
      return;
    }
    String n = p.substring(p.lastIndexOf('/') + 1);
    web.sendHeader("Content-Disposition", "attachment; filename=\"" + n + "\"");
    web.streamFile(f, "application/octet-stream");
    f.close();
  });

  web.on(
      "/up", HTTP_POST,
      []() {
        web.sendHeader("Location", "/files?p=/cpkit/upload");
        web.send(303);
      },
      apUpload);

  web.onNotFound([]() { web.send(404, "text/plain", "404"); });
}

static String randDigits() {
  char b[9];
  for (int i = 0; i < 8; i++) b[i] = '0' + (esp_random() % 10);
  b[8] = 0;
  return String(b);
}

static bool apStart() {
  WiFi.mode(wifiConnected() ? WIFI_AP_STA : WIFI_AP);
  bool ok = WiFi.softAP(apSsid.c_str(), apPass.c_str(), 6, 0, 4);
  if (!ok) return false;
  delay(100);
  apRoutes();
  web.begin();
  apOn = true;
  return true;
}

static void apStop() {
  if (!apOn) return;
  web.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(wifiConnected() ? WIFI_STA : WIFI_OFF);
  apOn = false;
}

static void apRestart() {
  apStop();
  delay(200);
  if (!apStart()) toast("Hotspot failed", C_BAD);
}

static void modHotspot() {
  irLoad();
  apSsid = pf.getString("apn", "");
  if (!apSsid.length()) {
    char b[24];
    snprintf(b, sizeof b, "Cardputer-%04X", (unsigned)((ESP.getEfuseMac() >> 32) & 0xFFFF));
    apSsid = b;
  }
  apPass = pf.getString("app", "");
  if (apPass.length() < 8) {
    apPass = randDigits();
    pf.putString("app", apPass);
  }
  apMsg = "";
  apEvent = "";
  header("Hotspot");
  txt("Starting...", 120, 60, C_DIM, 2, A_C);
  present();
  if (!apStart()) toast("Hotspot failed to start", C_BAD, 1500);
  while (true) {
    Ev e = pollKeys();
    if (apOn) web.handleClient();
    if (e.any) {
      if (isBack(e)) break;
      if (e.enter) {
        std::vector<String> items;
        if (apOn) items = {"Join QR (Wi-Fi)", "Open QR (web page)", "Change name", "Change password", "New random password", "Stop hotspot"};
        else items = {"Start hotspot", "Change name", "Change password"};
        int r = popup("Hotspot", items);
        if (r >= 0) {
          String c = items[r];
          if (c == "Join QR (Wi-Fi)") {
            showQR("WIFI:T:WPA;S:" + qrEscape(apSsid) + ";P:" + qrEscape(apPass) + ";;", apSsid, "Scan to join");
          } else if (c == "Open QR (web page)") {
            showQR("http://" + WiFi.softAPIP().toString() + "/", "Open page", "after joining Wi-Fi");
          } else if (c == "Change name") {
            String t = apSsid;
            if (textInput("Hotspot name", t, false, 24, 2) && t.length()) {
              apSsid = t;
              pf.putString("apn", apSsid);
              if (apOn) apRestart();
            }
          } else if (c == "Change password") {
            String t = apPass;
            if (textInput("Hotspot password", t, false, 32, 0)) {
              if (t.length() >= 8) {
                apPass = t;
                pf.putString("app", apPass);
                if (apOn) apRestart();
              } else {
                toast("Min 8 characters", C_BAD);
              }
            }
          } else if (c == "New random password") {
            apPass = randDigits();
            pf.putString("app", apPass);
            apRestart();
          } else if (c == "Stop hotspot") {
            apStop();
          } else if (c == "Start hotspot") {
            if (!apStart()) toast("Hotspot failed", C_BAD);
          }
        }
      }
    }
    int clients = apOn ? (int)WiFi.softAPgetStationNum() : 0;
    header("Hotspot");
    cv.fillRoundRect(6, 22, 228, 56, 6, C_PANEL);
    cv.fillCircle(222, 32, 4, apOn ? C_OK : C_BAD);
    txt("Wi-Fi name", 14, 25, C_DIM, 0, A_L);
    txt(fit(apSsid, 190), 14, 34, C_TEXT, 2, A_L);
    txt("Password", 14, 51, C_DIM, 0, A_L);
    txt(fit(apPass, 210), 14, 60, ACC, 2, A_L);
    char b[40];
    if (apOn) {
      txt("Page: http://" + WiFi.softAPIP().toString(), 8, 84, C_TEXT, 0, A_L);
      snprintf(b, sizeof b, "Phones connected: %d", clients);
      txt(b, 8, 96, clients ? C_OK : C_DIM, 0, A_L);
    } else {
      txt("Hotspot is off. Press Enter.", 8, 84, C_DIM, 0, A_L);
    }
    if (apEvent.length()) txt(fit("Last: " + apEvent, 228, 0), 8, 108, C_WARN, 0, A_L);
    if (apMsg.length() && millis() - apMsgAt < 6000) {
      cv.fillRoundRect(10, 38, 220, 54, 8, C_PANEL2);
      cv.drawRoundRect(10, 38, 220, 54, 8, ACC);
      txt("Message from phone", 120, 44, C_DIM, 0, A_C);
      txt(fit(apMsg, 204), 120, 68, C_TEXT, 2, A_MC);
    }
    footer("Enter menu   ` stop and exit");
    present();
    delay(8);
  }
  apStop();
}

// =====================================================================
//  Модуль: система
// =====================================================================

static void batteryPage() {
  while (true) {
    Ev e = pollKeys();
    if (e.any) return;
    batRefresh(true);
    header("Battery");
    int pct = batPct < 0 ? 0 : batPct;
    uint16_t c = pct > 40 ? C_OK : (pct > 15 ? C_WARN : C_BAD);
    arcGauge(62, 78, 36, 46, pct, c);
    char b[24];
    if (batPct >= 0 && batPct <= 100) snprintf(b, sizeof b, "%d%%", batPct);
    else snprintf(b, sizeof b, "--");
    txt(b, 62, 70, C_TEXT, 4, A_C);
    snprintf(b, sizeof b, "%.2f V", batMv / 1000.0f);
    txt("Voltage", 130, 40, C_DIM, 0, A_L);
    txt(b, 130, 50, C_TEXT, 2, A_L);
    txt("Status", 130, 74, C_DIM, 0, A_L);
    txt(batChg ? "Charging" : "On battery", 130, 84, batChg ? C_OK : C_TEXT, 2, A_L);
    footer("any key - back");
    present();
    delay(300);
  }
}

static void devicePage() {
  while (true) {
    Ev e = pollKeys();
    if (e.any) return;
    header("Device");
    char b[48];
    int y = 24;
    auto row = [&](const char *k, const String &v) {
      txt(k, 8, y, C_DIM, 0, A_L);
      txt(fit(v, 160, 0), 232, y, C_TEXT, 0, A_R);
      y += 13;
    };
    row("Chip", String(ESP.getChipModel()) + " @ " + String(ESP.getCpuFreqMHz()) + " MHz");
    row("Flash", fmtSize(ESP.getFlashChipSize()));
    snprintf(b, sizeof b, "%s / %s", fmtSize(ESP.getFreeHeap()).c_str(), fmtSize(ESP.getHeapSize()).c_str());
    row("Free heap", String(b));
    uint32_t up = millis() / 1000;
    snprintf(b, sizeof b, "%02u:%02u:%02u", (unsigned)(up / 3600), (unsigned)((up / 60) % 60), (unsigned)(up % 60));
    row("Uptime", String(b));
    row("Wi-Fi MAC", WiFi.macAddress());
    row("IP", wifiConnected() ? WiFi.localIP().toString() : String("not connected"));
    row("IMU", M5.Imu.isEnabled() ? String("ok") : String("not found"));
    row("SD card", sdOk ? fmtSize(SD.cardSize()) : String("not mounted"));
    row("Kit version", KIT_VERSION);
    footer("any key - back");
    present();
    delay(300);
  }
}

static void modSystem() {
  const int N = 12;
  int sel = 0, top = 0;
  bool dirty = false;
  while (true) {
    Ev e = pollKeys();
    if (e.any) {
      if (isBack(e)) break;
      if (e.up) sel = (sel + N - 1) % N;
      else if (e.down) sel = (sel + 1) % N;
      int dir = e.left ? -1 : (e.right ? 1 : 0);
      bool en = e.enter;
      switch (sel) {
        case 0:
          if (dir) {
            S.bright = clampi(S.bright + dir * 16, 8, 255);
            M5Cardputer.Display.setBrightness(S.bright);
            dirty = true;
          }
          break;
        case 1:
          if (dir) {
            S.vol = clampi(S.vol + dir * 16, 0, 255);
            M5.Speaker.setVolume(S.vol);
            beep(1500, 60);
            dirty = true;
          }
          break;
        case 2:
          if (dir) {
            S.theme = (S.theme + THEME_N + dir) % THEME_N;
            dirty = true;
          }
          break;
        case 3:
          if (dir || en) {
            S.flip = !S.flip;
            dirty = true;
          }
          break;
        case 4:
          if (dir) {
            S.dim = (S.dim + DIM_COUNT + dir) % DIM_COUNT;
            dirty = true;
          }
          break;
        case 5:
          if (dir || en) {
            S.click = !S.click;
            dirty = true;
          }
          break;
        case 6:
          if (dir) {
            S.tz = clampi(S.tz + dir, -12, 14);
            dirty = true;
            if (wifiConnected()) configTime((long)S.tz * 3600, 0, "pool.ntp.org", "time.google.com");
          }
          break;
        case 7:
          if (en) {
            if (wifiConnected()) {
              configTime((long)S.tz * 3600, 0, "pool.ntp.org", "time.google.com");
              toast("Syncing clock...", ACC, 1500);
            } else {
              toast("Connect to Wi-Fi first", C_WARN);
            }
          }
          break;
        case 8:
          if (en) batteryPage();
          break;
        case 9:
          if (en) devicePage();
          break;
        case 10:
          if (en) {
            sdOk = false;
            SD.end();
            if (sdMount()) toast("SD ok: " + fmtSize(SD.cardSize()), C_OK, 1300);
            else toast("SD not found", C_BAD, 1300);
          }
          break;
        case 11:
          if (en && confirmBox("Reset settings?")) {
            S = Settings();
            dirty = true;
            applySettings();
            toast("Settings reset", C_WARN);
          }
          break;
      }
    }
    const int vis = 6;
    if (sel < top) top = sel;
    if (sel >= top + vis) top = sel - vis + 1;
    header("System");
    static const char *lab[] = {"Brightness", "Volume", "Theme", "Flip screen", "Auto-dim", "Key click",
                                "Time zone", "Sync clock", "Battery", "Device info", "SD card", "Reset settings"};
    for (int i = 0; i < vis && top + i < N; i++) {
      int idx = top + i, y = 22 + i * 16;
      bool s = idx == sel;
      rowBG(y, s);
      txt(lab[idx], 10, y, s ? C_TEXT : C_DIM, 2, A_L);
      int rx = 226;
      char b[24];
      switch (idx) {
        case 0:
          cv.fillRoundRect(136, y + 5, 90, 5, 2, C_PANEL2);
          cv.fillRoundRect(136, y + 5, 90 * (S.bright - 8) / 247 + 2, 5, 2, ACC);
          break;
        case 1:
          cv.fillRoundRect(136, y + 5, 90, 5, 2, C_PANEL2);
          cv.fillRoundRect(136, y + 5, 90 * S.vol / 255 + 2, 5, 2, ACC);
          break;
        case 2:
          for (int t = 0; t < THEME_N; t++) {
            int sx = 114 + t * 14;
            cv.fillRoundRect(sx, y + 3, 11, 9, 2, THEMES[t].c);
            if (t == S.theme) cv.drawRoundRect(sx - 2, y + 1, 15, 13, 3, C_TEXT);
          }
          break;
        case 3: txt(S.flip ? "ON" : "OFF", rx, y, S.flip ? C_OK : C_DIM, 2, A_R); break;
        case 4: txt(DIM_N[S.dim], rx, y, C_TEXT, 2, A_R); break;
        case 5: txt(S.click ? "ON" : "OFF", rx, y, S.click ? C_OK : C_DIM, 2, A_R); break;
        case 6:
          snprintf(b, sizeof b, "UTC%+d", S.tz);
          txt(b, rx, y, C_TEXT, 2, A_R);
          break;
        case 7: {
          struct tm t;
          if (haveTime(t)) {
            snprintf(b, sizeof b, "%02d:%02d", t.tm_hour, t.tm_min);
            txt(b, rx, y, C_OK, 2, A_R);
          } else txt("not set", rx, y, C_DIM, 2, A_R);
          break;
        }
        case 8:
          if (batPct >= 0) {
            snprintf(b, sizeof b, "%d%%", batPct);
            txt(b, rx, y, C_TEXT, 2, A_R);
          }
          break;
        case 10: txt(sdOk ? "mounted" : "not mounted", rx, y, sdOk ? C_OK : C_DIM, 2, A_R); break;
        default: break;
      }
    }
    scrollbar(N, top, vis, 22, 96);
    footer(", / change   Enter action   ` back");
    present();
    delay(12);
  }
  if (dirty) saveSettings();
  applySettings();
}

// =====================================================================
//  Главное меню
// =====================================================================

struct MenuItem { const char *name; int icon; };
static const MenuItem MENU[] = {{"Wi-Fi", 0}, {"Hotspot", 8}, {"BLE", 1}, {"Motion", 2}, {"Sound", 3},
                                {"IR", 4},    {"Notes", 5},   {"Files", 6}, {"USB", 9}, {"System", 7}, {"Apps", 10}, {"Tools", 11}, {"GPIO", 12}};
static const int MENU_N = 13;

// =====================================================================
//  Модуль: Tools (секундомер, таймер, калькулятор)
// =====================================================================

static String fmtSw(uint32_t ms) {
  uint32_t cs = (ms / 10) % 100, s = (ms / 1000) % 60, m = (ms / 60000) % 60, h = ms / 3600000;
  char b[24];
  if (h) snprintf(b, sizeof b, "%u:%02u:%02u", (unsigned)h, (unsigned)m, (unsigned)s);
  else snprintf(b, sizeof b, "%02u:%02u.%02u", (unsigned)m, (unsigned)s, (unsigned)cs);
  return String(b);
}

static void toolStopwatch() {
  bool run = false;
  uint32_t acc = 0, t0 = 0;
  std::vector<uint32_t> laps;
  while (true) {
    Ev e = pollKeys();
    uint32_t cur = acc + (run ? millis() - t0 : 0);
    if (e.any) {
      if (e.back) break;
      else if (e.enter) {
        if (run) acc += millis() - t0;
        else t0 = millis();
        run = !run;
      } else if ((e.tab || e.chars.indexOf('l') >= 0) && run) {
        laps.push_back(cur);
      } else if (e.del && !run) {
        acc = 0;
        laps.clear();
      }
    }
    if (run) lastAct = millis();  // пока идёт отсчёт, экран не гаснет
    header("Stopwatch");
    txt(fmtSw(cur), 120, 24, run ? ACC : C_TEXT, 4, A_C);
    int n = laps.size();
    for (int i = 0; i < 4 && i < n; i++) {
      int k = n - 1 - i;
      uint32_t d = laps[k] - (k ? laps[k - 1] : 0);
      char b[40];
      snprintf(b, sizeof b, "#%d  %s", k + 1, fmtSw(laps[k]).c_str());
      txt(b, 30, 58 + i * 14, i == 0 ? C_TEXT : C_DIM, 2, A_L);
      txt("+" + fmtSw(d), 214, 58 + i * 14, C_DIM, 2, A_R);
    }
    if (!n) txt(run ? "Tab - lap" : "Enter - start", 120, 78, C_DIM, 2, A_C);
    footer(run ? "Enter stop   Tab lap   ` exit" : "Enter start   Del reset   ` exit");
    present();
    delay(12);
  }
}

static void timerAlarm(const String &what, bool beepOn) {
  uint32_t t0 = millis(), lastB = 0;
  wake();
  while (true) {
    Ev e = pollKeys();
    if (e.any) break;
    bool on = ((millis() - t0) / 350) % 2 == 0;
    cv.fillSprite(on ? ACC : C_BG);
    txt("TIME IS UP", 120, 48, on ? C_BG : ACC, 4, A_C);
    txt(what, 120, 84, on ? C_BG : C_TEXT, 2, A_C);
    present();
    if (beepOn && !micActive && millis() - lastB > 700) {
      lastB = millis();
      M5.Speaker.tone(2200, 160);
    }
    lastAct = millis();
    delay(20);
  }
}

static void toolTimer() {
  uint32_t set = pf.getUInt("tset", 300);
  if (set < 5) set = 300;
  bool beepOn = pf.getBool("tbeep", false);
  bool run = false;
  uint32_t endAt = 0, leftMs = set * 1000UL;
  while (true) {
    Ev e = pollKeys();
    if (e.any) {
      if (e.back) break;
      else if (e.enter) {
        if (run) {
          leftMs = endAt > millis() ? endAt - millis() : 0;
          run = false;
        } else {
          if (leftMs < 1000) leftMs = set * 1000UL;
          endAt = millis() + leftMs;
          run = true;
        }
      } else if (e.del) {
        run = false;
        leftMs = set * 1000UL;
      } else if (!run) {
        bool ch = false;
        if (e.up) { set += 60; ch = true; }
        else if (e.down) { set = set > 65 ? set - 60 : 5; ch = true; }
        else if (e.right) { set += 10; ch = true; }
        else if (e.left) { set = set > 15 ? set - 10 : 5; ch = true; }
        else if (e.chars.length()) {
          char c = e.chars[0];
          if (c >= '1' && c <= '9') { set = (c - '0') * 60; ch = true; }
          else if (c == '0') { set = 600; ch = true; }
          else if (c == 'b') { beepOn = !beepOn; pf.putBool("tbeep", beepOn); }
        }
        if (set > 99 * 60 + 59) set = 99 * 60 + 59;
        if (ch) {
          leftMs = set * 1000UL;
          pf.putUInt("tset", set);
        }
      }
    }
    uint32_t left = run ? (endAt > millis() ? endAt - millis() : 0) : leftMs;
    if (run && left == 0) {
      run = false;
      leftMs = set * 1000UL;
      timerAlarm(String(set / 60) + " min timer", beepOn);
      continue;
    }
    if (run) lastAct = millis();
    uint32_t sec = (left + 999) / 1000;
    char b[16];
    snprintf(b, sizeof b, "%02u:%02u", (unsigned)(sec / 60), (unsigned)(sec % 60));
    header("Timer");
    txt(b, 120, 28, run ? ACC : C_TEXT, 4, A_C);
    cv.fillRoundRect(20, 70, 200, 8, 4, C_PANEL2);
    int w = set ? (int)((uint64_t)200 * left / (set * 1000UL)) : 0;
    if (w > 0) cv.fillRoundRect(20, 70, w, 8, 4, run ? ACC : C_DIM);
    txt(String("Beep: ") + (beepOn ? "on" : "off") + (run ? "" : "   (B)"), 120, 88, C_DIM, 2, A_C);
    footer(run ? "Enter pause   Del reset   ` exit" : "Enter start  ; . min  , / 10s  1-0 preset");
    present();
    delay(12);
  }
}

// ---- калькулятор ----
struct Calc {
  const char *p;
  bool err;
  double ans;
  void ws() { while (*p == ' ') p++; }
  double prim() {
    ws();
    if (*p == '(') {
      p++;
      double v = expr();
      ws();
      if (*p == ')') p++;
      else err = true;
      return v;
    }
    if (*p == 'a') { p++; return ans; }
    if ((*p >= '0' && *p <= '9') || *p == '.') {
      char *end;
      double v = strtod(p, &end);
      if (end == p) { err = true; return 0; }
      p = end;
      return v;
    }
    err = true;
    return 0;
  }
  double unary() {
    ws();
    if (*p == '-') { p++; return -unary(); }
    if (*p == '+') { p++; return unary(); }
    return prim();
  }
  double power() {
    double b = unary();
    ws();
    if (*p == '^') {
      p++;
      double e = power();
      return pow(b, e);
    }
    return b;
  }
  double term() {
    double v = power();
    while (!err) {
      ws();
      if (*p == '*') { p++; v *= power(); }
      else if (*p == '/') {
        p++;
        double d = power();
        if (d == 0) { err = true; return 0; }
        v /= d;
      } else if (*p == '%') {
        p++;
        double d = power();
        if (d == 0) { err = true; return 0; }
        v = fmod(v, d);
      } else break;
    }
    return v;
  }
  double expr() {
    double v = term();
    while (!err) {
      ws();
      if (*p == '+') { p++; v += term(); }
      else if (*p == '-') { p++; v -= term(); }
      else break;
    }
    return v;
  }
  bool eval(const String &s, double &out) {
    p = s.c_str();
    err = false;
    double v = expr();
    ws();
    if (*p) err = true;
    out = v;
    return !err;
  }
};

static String fmtNum(double v) {
  char b[32];
  snprintf(b, sizeof b, "%.10g", v);
  return String(b);
}

static void toolCalc() {
  String in;
  std::vector<String> hist;
  Calc c;
  c.ans = 0;
  String msg;
  while (true) {
    Ev e = pollKeys();
    if (e.any) {
      if (e.back) break;
      else if (e.del) {
        if (in.length()) in.remove(in.length() - 1);
        msg = "";
      } else if (e.enter || e.chars.indexOf('=') >= 0) {
        if (in.length()) {
          double v;
          if (c.eval(in, v)) {
            c.ans = v;
            hist.push_back(in + " = " + fmtNum(v));
            if (hist.size() > 3) hist.erase(hist.begin());
            in = "";
            msg = "";
          } else {
            msg = "error";
          }
        }
      } else {
        for (size_t i = 0; i < e.chars.length(); i++) {
          char ch = e.chars[i];
          if (ch == 'x') ch = '*';
          if (ch == 'c') {
            in = "";
            msg = "";
          } else if (strchr("0123456789.+-*/%^()a ", ch) && ch != ' ' && in.length() < 60) {
            in += ch;
            msg = "";
          }
        }
      }
    }
    header("Calculator");
    for (size_t i = 0; i < hist.size(); i++) txt(fit(hist[i], 226), 234, 24 + i * 15, i + 1 == hist.size() ? C_TEXT : C_DIM, 2, A_R);
    cv.fillRoundRect(6, 74, 228, 26, 6, C_PANEL2);
    cv.drawRoundRect(6, 74, 228, 26, 6, msg.length() ? C_BAD : ACC);
    String shown = in;
    setF(2);
    while (shown.length() > 1 && cv.textWidth(shown.c_str()) > 212) shown.remove(0, 1);
    bool blink = (millis() / 450) % 2 == 0;
    txt(shown + (blink ? "_" : ""), 12, 80, msg.length() ? C_BAD : C_TEXT, 2, A_L);
    if (msg.length()) txt(msg, 228, 80, C_BAD, 2, A_R);
    footer("Enter =  C clear  A ans  Del erase  ` exit");
    present();
    delay(12);
  }
}

// ---- QR-код на экране: свой текст/ссылка, или Wi-Fi точки доступа Kit для подключения телефона ----
static void toolQr() {
  int r = popup("QR code", {"Text / URL", apOn ? "Wi-Fi join (hotspot)" : "Wi-Fi join (not running)"});
  if (r < 0) return;
  String data;
  if (r == 0) {
    if (!textInput("Text", data, false, 140, 2) || !data.length()) return;
  } else {
    if (!apOn) {
      toast("Start hotspot first", C_WARN, 1200);
      return;
    }
    data = "WIFI:T:WPA;S:" + apSsid + ";P:" + apPass + ";;";
  }
  uint8_t tmp[qrcodegen_BUFFER_LEN_MAX], qr[qrcodegen_BUFFER_LEN_MAX];
  bool ok = qrcodegen_encodeText(data.c_str(), tmp, qr, qrcodegen_Ecc_LOW, qrcodegen_VERSION_MIN, 14,
                                  qrcodegen_Mask_AUTO, true);
  if (!ok) {
    toast("Too long for a QR code", C_BAD, 1300);
    return;
  }
  int size = qrcodegen_getSize(qr);
  int px = 124 / size;
  if (px < 1) px = 1;
  int w = size * px;
  int ox = (240 - w) / 2, oy = (135 - w) / 2 - 3;
  cv.fillSprite(0xFFFF);
  for (int y = 0; y < size; y++)
    for (int x = 0; x < size; x++)
      if (qrcodegen_getModule(qr, x, y)) cv.fillRect(ox + x * px, oy + y * px, px, px, 0x0000);
  present();
  while (true) {
    Ev e = pollKeys();
    if (e.any) break;
    delay(20);
  }
}

static void modTools() {
  while (true) {
    int r = popup("Tools", {"Stopwatch", "Timer", "Calculator", "QR code"});
    if (r == 0) toolStopwatch();
    else if (r == 1) toolTimer();
    else if (r == 2) toolCalc();
    else if (r == 3) toolQr();
    else break;
  }
}

// =====================================================================
//  Модуль: GPIO (разъём EXT, Grove, I2C, CC1101, nRF24)
// =====================================================================

// kind: 0 свободный GPIO, 1 питание, 2 GND, 3 общий с SD (SPI), 4 занят (I2C клавиатуры, IMU, звука)
struct GPin { const char *name; int8_t gpio; uint8_t kind; };
static const GPin GP[] = {
    {"RST", 3, 0}, {"INT", 4, 0}, {"BUSY", 6, 0}, {"SCK", 40, 3}, {"MOSI", 14, 3}, {"MISO", 39, 3}, {"CS", 5, 0},
    {"5VIN", -1, 1}, {"GND", -1, 2}, {"5VOUT", -1, 1}, {"SDA", 8, 4}, {"SCL", 9, 4}, {"TX", 13, 0}, {"RX", 15, 0},
    {"G1", 1, 0}, {"G2", 2, 0}, {"5V", -1, 1}, {"GND", -1, 2}};
static const int GP_N = 18;
static const int GP_COL_START[4] = {0, 7, 14, 18};

enum { GM_IN = 0, GM_PU, GM_PD, GM_OUT, GM_PWM, GM_ADC };
struct GState { uint8_t mode; bool out; uint8_t duty; uint8_t drv; };
static GState gs[GP_N];
static int gpPwmPin = -1;
static const uint16_t GP_FREQ[] = {100, 500, 1000, 5000, 10000, 20000, 40000};
static uint8_t gpFi = 2;
static bool gpSdTouched = false;
#define GP_CH 4

#if ESP_ARDUINO_VERSION_MAJOR >= 3
#define GP_PWM_ATTACH(pin, hz) ledcAttach(pin, hz, 8)
#define GP_PWM_DUTY(pin, d) ledcWrite(pin, d)
#define GP_PWM_DETACH(pin) ledcDetach(pin)
#else
#define GP_PWM_ATTACH(pin, hz) \
  do { \
    ledcSetup(GP_CH, hz, 8); \
    ledcAttachPin(pin, GP_CH); \
  } while (0)
#define GP_PWM_DUTY(pin, d) ledcWrite(GP_CH, d)
#define GP_PWM_DETACH(pin) ledcDetachPin(pin)
#endif

static const char *gpModeName(const GState &s) {
  switch (s.mode) {
    case GM_IN: return "INPUT";
    case GM_PU: return "INPUT pull-up";
    case GM_PD: return "INPUT pull-down";
    case GM_OUT: return s.out ? "OUTPUT HIGH" : "OUTPUT LOW";
    case GM_PWM: return "PWM";
    default: return "ANALOG";
  }
}

static void gpApply(int i) {
  int g = GP[i].gpio;
  if (g < 0) return;
  GState &s = gs[i];
  if (GP[i].kind == 3) gpSdTouched = true;
  if (gpPwmPin == i && s.mode != GM_PWM) {
    GP_PWM_DETACH(g);
    gpPwmPin = -1;
  }
  switch (s.mode) {
    case GM_IN: pinMode(g, INPUT); break;
    case GM_PU: pinMode(g, INPUT_PULLUP); break;
    case GM_PD: pinMode(g, INPUT_PULLDOWN); break;
    case GM_OUT:
      pinMode(g, OUTPUT);
      gpio_set_drive_capability((gpio_num_t)g, (gpio_drive_cap_t)s.drv);
      digitalWrite(g, s.out ? HIGH : LOW);
      break;
    case GM_PWM:
      if (gpPwmPin >= 0 && gpPwmPin != i) {  // ШИМ только на одном пине
        int o = gpPwmPin;
        gs[o].mode = GM_IN;
        gpApply(o);
      }
      pinMode(g, OUTPUT);
      gpio_set_drive_capability((gpio_num_t)g, (gpio_drive_cap_t)s.drv);
      if (gpPwmPin != i) GP_PWM_ATTACH(g, GP_FREQ[gpFi]);
      gpPwmPin = i;
      GP_PWM_DUTY(g, s.duty * 255 / 100);
      break;
    default: pinMode(g, INPUT); break;
  }
}

static void gpRelease(int i) {
  gs[i].mode = GM_IN;
  gpApply(i);
}

static int gpDrvMa(int d) {
  static const int ma[4] = {5, 10, 20, 40};
  return ma[d & 3];
}

// живое значение пина: 0/1 для цифры, мВ для АЦП
static int gpRead(int i) {
  int g = GP[i].gpio;
  if (gs[i].mode == GM_ADC) return (int)analogReadMilliVolts(g);
  if (gs[i].mode == GM_OUT) return gs[i].out ? 1 : 0;
  if (gs[i].mode == GM_PWM) return 1;
  return digitalRead(g);
}

static void gpCellXY(int i, int &cx, int &cy) {
  int col = i < 7 ? 0 : (i < 14 ? 1 : 2);
  int row = i - GP_COL_START[col];
  if (col == 0) cx = 36;
  else if (col == 1) cx = 56;
  else cx = 104;
  cy = 36 + row * 13;
}

static uint16_t gpKindColor(int kind) {
  switch (kind) {
    case 1: return C_WARN;
    case 2: return C_DIM;
    case 3: return shade(ACC, 40);
    case 4: return C_BAD;
    default: return C_TEXT;
  }
}

static void toolPins() {
  int sel = 0;
  float curX = 36, curY = 36;
  uint32_t last = millis(), t0 = millis();
  float lvlF[GP_N];
  for (int i = 0; i < GP_N; i++) lvlF[i] = 0;
  while (true) {
    Ev e = pollKeys();
    int col = sel < 7 ? 0 : (sel < 14 ? 1 : 2);
    int row = sel - GP_COL_START[col];
    if (e.any) {
      if (e.back || e.del) break;
      if (e.up) {
        int n = GP_COL_START[col + 1] - GP_COL_START[col];
        row = (row + n - 1) % n;
        sel = GP_COL_START[col] + row;
      } else if (e.down) {
        int n = GP_COL_START[col + 1] - GP_COL_START[col];
        row = (row + 1) % n;
        sel = GP_COL_START[col] + row;
      } else if (e.left || e.right) {
        col = (col + (e.right ? 1 : 2)) % 3;
        int n = GP_COL_START[col + 1] - GP_COL_START[col];
        if (row >= n) row = n - 1;
        sel = GP_COL_START[col] + row;
      } else {
        const GPin &p = GP[sel];
        GState &s = gs[sel];
        bool usable = p.gpio >= 0 && p.kind != 4;
        char c = 0;
        if (e.chars.length()) c = tolower(e.chars[0]);
        if (e.enter && usable && (s.mode == GM_OUT)) c = 't';
        else if (e.enter && usable) c = 'i';
        if (usable && c) {
          bool ask = (p.kind == 3 && !gpSdTouched && strchr("iopahltd", c));
          if (ask && !confirmBox("Pin shared with SD. Use?")) c = 0;
          if (c == 'i') {
            s.mode = (s.mode == GM_IN) ? GM_PU : (s.mode == GM_PU ? GM_PD : GM_IN);
            gpApply(sel);
          } else if (c == 'o') {
            s.mode = GM_OUT;
            gpApply(sel);
          } else if (c == 'h' || c == 'l') {
            s.mode = GM_OUT;
            s.out = (c == 'h');
            gpApply(sel);
          } else if (c == 't') {
            s.out = !s.out;
            gpApply(sel);
          } else if (c == 'p') {
            s.mode = GM_PWM;
            gpApply(sel);
          } else if (c == 'a') {
            s.mode = GM_ADC;
            gpApply(sel);
          } else if (c == 'd') {
            s.drv = (s.drv + 1) & 3;
            if (s.mode == GM_OUT || s.mode == GM_PWM) gpApply(sel);
          } else if (c == '-' || c == '=') {
            if (s.mode == GM_PWM) {
              int d = s.duty + (c == '=' ? 5 : -5);
              s.duty = d < 0 ? 0 : (d > 100 ? 100 : d);
              gpApply(sel);
            }
          } else if (c == '[' || c == ']') {
            if (s.mode == GM_PWM) {
              if (c == ']' && gpFi < 6) gpFi++;
              if (c == '[' && gpFi > 0) gpFi--;
              GP_PWM_DETACH(p.gpio);
              gpPwmPin = -1;
              gpApply(sel);
            }
          }
        } else if (usable == false && c && p.kind == 4) {
          toast("Busy: keyboard/IMU I2C", C_WARN, 900);
        }
      }
    }
    // ---- рисование ----
    uint32_t now = millis();
    float dt = (float)(now - last);
    if (dt > 80) dt = 80;
    last = now;
    int tx, ty;
    gpCellXY(sel, tx, ty);
    curX = smoothTo(curX, (float)tx, dt);
    curY = smoothTo(curY, (float)ty, dt);
    header("GPIO pins");
    // корпуса разъёмов
    cv.fillRoundRect(26, 29, 40, 90, 5, C_PANEL);
    cv.drawRoundRect(26, 29, 40, 90, 5, C_PANEL2);
    cv.fillRoundRect(92, 29, 24, 4 * 13 + 4, 5, C_PANEL);
    cv.drawRoundRect(92, 29, 24, 4 * 13 + 4, 5, C_PANEL2);
    txt("EXT", 46, 20, C_DIM, 0, A_C);
    txt("GROVE", 104, 20, C_DIM, 0, A_C);
    // курсор
    cv.fillRoundRect((int)curX - 8, (int)curY - 7, 16, 14, 4, shade(ACC, 40));
    cv.drawRoundRect((int)curX - 8, (int)curY - 7, 16, 14, 4, ACC);
    for (int i = 0; i < GP_N; i++) {
      int cx, cy;
      gpCellXY(i, cx, cy);
      const GPin &p = GP[i];
      GState &s = gs[i];
      uint16_t lc = gpKindColor(p.kind);
      uint16_t dot = C_PANEL2, ring = lc;
      bool active = p.gpio >= 0 && p.kind != 4;
      if (active) {
        int v = gpRead(i);
        float want = (s.mode == GM_ADC) ? v / 3100.0f : (float)(v ? 1 : 0);
        lvlF[i] = smoothTo(lvlF[i], want, dt);
        if (s.mode == GM_ADC) dot = shade(C_OK, (int)(lvlF[i] * 100));
        else if (s.mode == GM_PWM) dot = ((now / (60 + 10 * (int)gpFi)) & 1) && s.duty > 0 ? ACC : shade(ACC, 40);
        else if (lvlF[i] > 0.5f) dot = (s.mode == GM_OUT) ? C_OK : ACC;
      } else if (p.kind == 1) {
        dot = shade(C_WARN, 40);
      }
      cv.fillCircle(cx, cy, 4, dot);
      cv.drawCircle(cx, cy, 4, ring);
      if (active && s.mode == GM_OUT && s.out) {  // пульс выхода
        int r = 5 + (int)((now / 90) % 4);
        cv.drawCircle(cx, cy, r, shade(C_OK, 50));
      }
      if (p.kind == 4) cv.drawLine(cx - 2, cy - 2, cx + 2, cy + 2, C_BAD);
      uint16_t tc = (i == sel) ? C_TEXT : (p.kind == 0 || p.kind == 3 ? C_DIM : lc);
      if (i < 7) txt(p.name, cx - 11, cy - 3, tc, 0, A_R);
      else if (i < 14) txt(p.name, cx + 9, cy - 3, tc, 0, A_L);
      else txt(p.name, cx + 19, cy - 3, tc, 0, A_L);
    }
    // ---- панель выбранного пина ----
    const GPin &p = GP[sel];
    GState &s = gs[sel];
    int px = 144;
    cv.fillRoundRect(px, 22, 92, 96, 6, C_PANEL);
    char b[24];
    if (p.gpio >= 0) snprintf(b, sizeof b, "G%d  %s", p.gpio, p.name);
    else snprintf(b, sizeof b, "%s", p.name);
    txt(b, px + 6, 26, ACC, 2, A_L);
    if (p.gpio < 0) {
      txt(p.kind == 2 ? "ground" : "power rail", px + 6, 46, C_DIM, 0, A_L);
      txt(p.kind == 2 ? "not a GPIO" : "not switchable", px + 6, 58, C_DIM, 0, A_L);
    } else if (p.kind == 4) {
      txt("busy:", px + 6, 46, C_BAD, 0, A_L);
      txt("keyboard, IMU,", px + 6, 58, C_DIM, 0, A_L);
      txt("audio I2C bus", px + 6, 70, C_DIM, 0, A_L);
    } else {
      txt(gpModeName(s), px + 6, 46, C_TEXT, 0, A_L);
      int v = gpRead(sel);
      if (s.mode == GM_ADC) {
        snprintf(b, sizeof b, "%.2f V", v / 1000.0);
        txt(b, px + 46, 60, C_OK, 2, A_C);
        cv.fillRoundRect(px + 6, 82, 80, 6, 3, C_PANEL2);
        cv.fillRoundRect(px + 6, 82, (int)(80 * lvlF[sel]), 6, 3, C_OK);
      } else if (s.mode == GM_PWM) {
        snprintf(b, sizeof b, "%u Hz", (unsigned)GP_FREQ[gpFi]);
        txt(b, px + 6, 58, C_DIM, 0, A_L);
        snprintf(b, sizeof b, "%u%%", (unsigned)s.duty);
        txt(b, px + 46, 68, ACC, 2, A_C);
        cv.fillRoundRect(px + 6, 90, 80, 6, 3, C_PANEL2);
        cv.fillRoundRect(px + 6, 90, 80 * s.duty / 100, 6, 3, ACC);
      } else {
        bool hi = v != 0;
        cv.fillRoundRect(px + 6, 62, 80, 22, 6, hi ? shade(C_OK, 45) : C_PANEL2);
        cv.drawRoundRect(px + 6, 62, 80, 22, 6, hi ? C_OK : C_DIM);
        txt(hi ? "HIGH" : "LOW", px + 46, 66, hi ? C_OK : C_DIM, 2, A_C);
      }
      if (s.mode == GM_OUT || s.mode == GM_PWM) {
        snprintf(b, sizeof b, "drive %d mA", gpDrvMa(s.drv));
        txt(b, px + 6, 104, C_DIM, 0, A_L);
      }
      if (p.kind == 3) txt("shared: SD", px + 6, 106 - ((s.mode == GM_OUT || s.mode == GM_PWM) ? 10 : 0), C_WARN, 0, A_L);
    }
    footer(p.kind == 4 || p.gpio < 0 ? "arrows move   ` back" : "I in O out H L P pwm A adc D drive");
    present();
    delay(8);
    (void)t0;
  }
  // выход: оставить включённые выходы?
  int active = 0;
  for (int i = 0; i < GP_N; i++)
    if (gs[i].mode == GM_OUT || gs[i].mode == GM_PWM) active++;
  bool keep = false;
  if (active) {
    keep = popup("Outputs stay?", {"Turn all off", "Keep on"}, 0) == 1;
  }
  for (int i = 0; i < GP_N; i++) {
    if (GP[i].gpio < 0) continue;
    bool outp = (gs[i].mode == GM_OUT || gs[i].mode == GM_PWM);
    if (keep && outp && GP[i].kind == 0) continue;
    if (gs[i].mode != GM_IN || GP[i].kind == 3) {
      if (gpPwmPin == i) {
        GP_PWM_DETACH(GP[i].gpio);
        gpPwmPin = -1;
      }
      gs[i].mode = GM_IN;
      if (GP[i].kind != 3 || gpSdTouched) pinMode(GP[i].gpio, INPUT);
    }
  }
  if (gpSdTouched) {  // линии SD трогали: монтируем заново при следующем обращении
    SD.end();
    sdOk = false;
    gpSdTouched = false;
  }
}

// ---------------------------------------------------------------- I2C

static bool swProbe(int sda, int scl, uint8_t addr) {
  auto hi = [](int p) { pinMode(p, INPUT_PULLUP); };
  auto lo = [](int p) {
    pinMode(p, OUTPUT);
    digitalWrite(p, LOW);
  };
  const int D = 5;
  hi(sda);
  hi(scl);
  delayMicroseconds(D);
  lo(sda);  // START
  delayMicroseconds(D);
  lo(scl);
  uint8_t bits = (uint8_t)(addr << 1);
  for (int i = 7; i >= 0; i--) {
    if (bits & (1 << i)) hi(sda);
    else lo(sda);
    delayMicroseconds(D);
    hi(scl);
    delayMicroseconds(D);
    lo(scl);
  }
  hi(sda);  // слот ACK
  delayMicroseconds(D);
  hi(scl);
  delayMicroseconds(D);
  bool ack = digitalRead(sda) == 0;
  lo(scl);
  lo(sda);  // STOP
  delayMicroseconds(D);
  hi(scl);
  delayMicroseconds(D);
  hi(sda);
  delayMicroseconds(D);
  return ack;
}

static const char *i2cName(uint8_t a) {
  switch (a) {
    case 0x10: return "VEML7700";
    case 0x18: return "ES8311 codec / LIS3DH";
    case 0x1E: return "HMC5883 / LSM303";
    case 0x23: return "BH1750";
    case 0x29: return "VL53L0X / TSL2561";
    case 0x34: return "TCA8418 keyboard";
    case 0x38: return "AHT10 / FT6336";
    case 0x39: return "APDS9960";
    case 0x3C: case 0x3D: return "OLED SSD1306";
    case 0x40: return "INA219 / SHT / HDC";
    case 0x44: case 0x45: return "SHT3x";
    case 0x48: case 0x49: return "ADS1115 / TMP102";
    case 0x50: case 0x51: return "EEPROM 24Cxx";
    case 0x53: return "ADXL345";
    case 0x5A: return "MLX90614 / CCS811";
    case 0x5C: return "AM2320 / BH1750";
    case 0x62: return "SCD4x";
    case 0x68: case 0x69: return "BMI270 / MPU6050 / DS3231";
    case 0x6A: case 0x6B: return "LSM6DS / IMU";
    case 0x76: case 0x77: return "BME280 / BMP280";
    default: return "";
  }
}

static void toolI2c() {
  static const char *buses[] = {"EXT  G8 / G9", "Grove  G1 / G2", "Grove  G2 / G1", "EXT UART  G13 / G15"};
  int bsel = popup("I2C bus", {buses[0], buses[1], buses[2], buses[3]}, 1);
  if (bsel < 0) return;
  std::vector<uint8_t> found;
  float scrollF = 0;
  int top = 0;
  bool scanned = false;
  uint32_t last = millis(), doneAt = 0;
  uint32_t scanT0 = 0;
  int prog = 0;
  bool scanning = true;
  static const int8_t I2C_SDA_[4] = {8, 1, 2, 13};
  static const int8_t I2C_SCL_[4] = {9, 2, 1, 15};
  while (true) {
    Ev e = pollKeys();
    if (e.any) {
      if (e.back || e.del) break;
      if (e.up && top > 0) top--;
      if (e.down && top < (int)found.size() - 1) top++;
      if (!e.nav() && e.chars.length() && tolower(e.chars[0]) == 'r' && !scanning) {
        scanning = true;
        scanned = false;
      }
    }
    if (scanning && !scanned) {
      found.clear();
      if (bsel == 0) {
        bool res[128];
        for (int i = 0; i < 128; i++) res[i] = false;
        M5.In_I2C.scanID(res, 100000);
        for (int a = 8; a < 120; a++)
          if (res[a]) found.push_back(a);
        prog = 112;
      } else {
        for (int a = 8; a < 120; a++) {
          if (swProbe(I2C_SDA_[bsel], I2C_SCL_[bsel], a)) found.push_back(a);
          prog = a - 7;
          if ((a & 7) == 0) {  // анимация прогресса во время скана
            header("I2C scan");
            cv.fillRoundRect(30, 60, 180, 8, 4, C_PANEL2);
            cv.fillRoundRect(30, 60, 180 * prog / 112, 8, 4, ACC);
            txt(buses[bsel], 120, 80, C_DIM, 2, A_C);
            present();
          }
        }
        pinMode(I2C_SDA_[bsel], INPUT);
        pinMode(I2C_SCL_[bsel], INPUT);
      }
      scanned = true;
      scanning = false;
      top = 0;
      doneAt = millis();
      scanT0 = doneAt;
    }
    uint32_t now = millis();
    float dt = (float)(now - last);
    if (dt > 80) dt = 80;
    last = now;
    scrollF = smoothTo(scrollF, (float)top, dt);
    header("I2C scan");
    char b[32];
    snprintf(b, sizeof b, "%s", buses[bsel]);
    txt(b, 8, 22, C_DIM, 0, A_L);
    snprintf(b, sizeof b, "%u found", (unsigned)found.size());
    txt(b, 232, 22, found.empty() ? C_WARN : C_OK, 0, A_R);
    cv.setClipRect(0, 32, 240, 88);
    if (found.empty()) {
      txt("nothing answers", 120, 62, C_DIM, 2, A_C);
      txt(bsel == 0 ? "internal chips should show" : "add pull-ups, check wires", 120, 82, C_DIM, 0, A_C);
    }
    for (size_t i = 0; i < found.size(); i++) {
      float p = ((float)(now - scanT0) - i * 60) / 200.0f;  // карточки въезжают по очереди
      if (p <= 0) continue;
      int ry = 34 + (int)lroundf(((float)i - scrollF) * 20) + (int)((1 - easeOut(p)) * 30);
      if (ry < 14 || ry > 122) continue;
      bool s = ((int)i == top);
      cv.fillRoundRect(8, ry, 224, 18, 5, s ? shade(ACC, 38) : C_PANEL);
      snprintf(b, sizeof b, "0x%02X", found[i]);
      txt(b, 16, ry + 2, s ? ACC : C_TEXT, 2, A_L);
      snprintf(b, sizeof b, "%u", (unsigned)found[i]);
      txt(b, 70, ry + 5, C_DIM, 0, A_L);
      txt(fit(i2cName(found[i]), 140, 0), 224, ry + 5, C_DIM, 0, A_R);
    }
    cv.clearClipRect();
    footer("R rescan   ; . scroll   ` back");
    present();
    delay(10);
    (void)doneAt;
  }
}

// ---------------------------------------------------------------- Радио: общее

static uint8_t rfCcCs = 5, rfNrCs = 5, rfNrCe = 6, rfCcGdo = 15;
static uint8_t rfRcCs = 4, rfRcRst = 3, rfPnCs = 13;
static const int8_t RF_CAND[] = {5, 6, 4, 3, 13, 15, 1, 2};

static void rfPinsLoad() {
  rfCcCs = pf.getUChar("gcc", 5);
  rfNrCs = pf.getUChar("gnc", 5);
  rfNrCe = pf.getUChar("gne", 6);
  rfCcGdo = pf.getUChar("ggd", 15);
  rfRcCs = pf.getUChar("grc", 4);
  rfRcRst = pf.getUChar("grr", 3);
  rfPnCs = pf.getUChar("gpn", 13);
}

static void rfPickPin(const char *title, uint8_t &pin, const char *key) {
  std::vector<String> items;
  int sel = 0;
  for (size_t i = 0; i < sizeof RF_CAND; i++) {
    char b[24];
    const char *nm = "";
    for (int k = 0; k < GP_N; k++)
      if (GP[k].gpio == RF_CAND[i]) {
        nm = GP[k].name;
        break;
      }
    snprintf(b, sizeof b, "G%d  %s", RF_CAND[i], nm);
    items.push_back(b);
    if (RF_CAND[i] == pin) sel = i;
  }
  int r = popup(title, items, sel);
  if (r >= 0) {
    pin = RF_CAND[r];
    pf.putUChar(key, pin);
  }
}

static void rfBus() {
  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, -1);
  pinMode(5, OUTPUT);
  digitalWrite(5, HIGH);
  pinMode(6, OUTPUT);
  digitalWrite(6, HIGH);
  pinMode(rfCcCs, OUTPUT);
  digitalWrite(rfCcCs, HIGH);
  pinMode(rfNrCs, OUTPUT);
  digitalWrite(rfNrCs, HIGH);
  pinMode(rfRcCs, OUTPUT);
  digitalWrite(rfRcCs, HIGH);
  pinMode(rfRcRst, OUTPUT);
  digitalWrite(rfRcRst, HIGH);
  pinMode(rfPnCs, OUTPUT);
  digitalWrite(rfPnCs, HIGH);
}

static void rfBusDone() {
  pinMode(5, INPUT);
  pinMode(6, INPUT);
  pinMode(rfCcCs, INPUT);
  pinMode(rfNrCs, INPUT);
  pinMode(rfNrCe, INPUT);
  pinMode(rfRcCs, INPUT);
  pinMode(rfRcRst, INPUT);
  pinMode(rfPnCs, INPUT);
}

// ---------------------------------------------------------------- CC1101

static uint8_t ccXfer(uint8_t hdr, uint8_t val, bool two) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(rfCcCs, LOW);
  delayMicroseconds(15);
  SPI.transfer(hdr);
  uint8_t r = two ? SPI.transfer(val) : 0;
  digitalWrite(rfCcCs, HIGH);
  SPI.endTransaction();
  return r;
}
static uint8_t ccRead(uint8_t a) { return ccXfer(a | (a >= 0x30 ? 0xC0 : 0x80), 0, true); }
static void ccWrite(uint8_t a, uint8_t v) { ccXfer(a, v, true); }
static void ccStrobe(uint8_t s) { ccXfer(s, 0, false); }

static void ccSetFreq(double mhz) {
  uint32_t w = (uint32_t)(mhz * 1e6 * 65536.0 / 26000000.0);
  ccWrite(0x0D, (w >> 16) & 0xFF);
  ccWrite(0x0E, (w >> 8) & 0xFF);
  ccWrite(0x0F, w & 0xFF);
}

static int ccRssiDbm(uint8_t raw) {
  int r = raw >= 128 ? ((int)raw - 256) / 2 - 74 : (int)raw / 2 - 74;
  return r;
}

static bool ccDetect(uint8_t &part, uint8_t &ver) {
  ccStrobe(0x30);  // SRES
  delay(5);
  part = ccRead(0x30);
  ver = ccRead(0x31);
  return ver != 0x00 && ver != 0xFF && part != 0xFF;
}

static void cc1101Spectrum() {
  struct Band { const char *name; double lo, hi; };
  static const Band BANDS[3] = {{"315", 300, 348}, {"433", 387, 464}, {"868/915", 779, 928}};
  const int N = 56;
  int bi = 1;
  double lo = BANDS[bi].lo, hi = BANDS[bi].hi;
  bool zoom = false;
  float val[N], peak[N];
  for (int i = 0; i < N; i++) val[i] = peak[i] = -120;
  int mk = N / 2;
  float mkF = (float)mk;
  uint32_t last = millis();
  ccWrite(0x18, 0x18);  // MCSM0: автокалибровка при входе в RX
  while (true) {
    Ev e = pollKeys();
    if (e.any) {
      if (e.back || e.del) break;
      if (e.left && mk > 0) mk--;
      if (e.right && mk < N - 1) mk++;
      if (e.enter) {
        double f = lo + (hi - lo) * mk / (N - 1);
        if (!zoom) {
          double span = (BANDS[bi].hi - BANDS[bi].lo) / 8.0;
          lo = f - span / 2;
          hi = f + span / 2;
          if (lo < BANDS[bi].lo) { hi += BANDS[bi].lo - lo; lo = BANDS[bi].lo; }
          if (hi > BANDS[bi].hi) { lo -= hi - BANDS[bi].hi; hi = BANDS[bi].hi; }
          zoom = true;
        } else {
          lo = BANDS[bi].lo;
          hi = BANDS[bi].hi;
          zoom = false;
        }
        for (int i = 0; i < N; i++) val[i] = peak[i] = -120;
      }
      if (e.tab) {
        for (int i = 0; i < N; i++) peak[i] = -120;
      }
      for (size_t k = 0; k < e.chars.length(); k++) {
        char c = e.chars[k];
        if (c >= '1' && c <= '3') {
          bi = c - '1';
          lo = BANDS[bi].lo;
          hi = BANDS[bi].hi;
          zoom = false;
          for (int i = 0; i < N; i++) val[i] = peak[i] = -120;
        }
      }
    }
    // ---- один проход по частотам ----
    for (int i = 0; i < N; i++) {
      double f = lo + (hi - lo) * i / (N - 1);
      ccStrobe(0x36);  // SIDLE
      ccSetFreq(f);
      ccStrobe(0x34);  // SRX
      delayMicroseconds(1000);
      float d = (float)ccRssiDbm(ccRead(0x34));
      val[i] = val[i] * 0.4f + d * 0.6f;
      if (val[i] > peak[i]) peak[i] = val[i];
      else peak[i] -= 0.15f;
    }
    ccStrobe(0x36);
    uint32_t now = millis();
    float dt = (float)(now - last);
    if (dt > 100) dt = 100;
    last = now;
    mkF = smoothTo(mkF, (float)mk, dt);
    header("CC1101");
    char b[40];
    snprintf(b, sizeof b, "%s MHz%s", BANDS[bi].name, zoom ? " zoom" : "");
    txt(b, 6, 22, C_DIM, 0, A_L);
    snprintf(b, sizeof b, "%.1f-%.1f", lo, hi);
    txt(b, 234, 22, C_DIM, 0, A_R);
    // сетка и график: -110..-30 дБм
    const int gx = 8, gy = 36, gw = 224, gh = 60;
    cv.fillRoundRect(gx - 2, gy - 3, gw + 4, gh + 6, 4, C_PANEL);
    for (int k = 1; k < 4; k++) cv.drawFastHLine(gx, gy + gh * k / 4, gw, C_PANEL2);
    float bw = gw / (float)N;
    for (int i = 0; i < N; i++) {
      float hv = (val[i] + 110) / 80.0f, hp = (peak[i] + 110) / 80.0f;
      hv = hv < 0 ? 0 : (hv > 1 ? 1 : hv);
      hp = hp < 0 ? 0 : (hp > 1 ? 1 : hp);
      int x = gx + (int)(i * bw), h = (int)(hv * gh), hpp = (int)(hp * gh);
      uint16_t col = hv > 0.66f ? C_BAD : (hv > 0.4f ? C_WARN : C_OK);
      if (h > 0) cv.fillRect(x, gy + gh - h, (int)bw - 1 > 0 ? (int)bw - 1 : 1, h, col);
      if (hpp > 0) cv.fillRect(x, gy + gh - hpp, (int)bw - 1 > 0 ? (int)bw - 1 : 1, 1, C_TEXT);
    }
    int mx = gx + (int)(mkF * bw) + (int)(bw / 2);
    cv.drawFastVLine(mx, gy, gh, ACC);
    double mf = lo + (hi - lo) * mk / (N - 1);
    snprintf(b, sizeof b, "%.2f MHz  %d dBm", mf, (int)lroundf(val[mk]));
    txt(b, 120, 101, ACC, 2, A_C);
    footer("1-3 band  <> marker  Enter zoom  Tab peaks");
    present();
    delay(2);
  }
}

// ---------------------------------------------------------------- Sub-GHz: запись и повтор своего пульта
// Только для своих ворот/шлагбаумов/розеток: записывает сырые импульсы OOK-пульта и повторяет их же.
// Код с плавающей частотой (rolling code), как у современных автомобилей, так не открыть.

#define SG_MAX 600
static uint16_t sgPulse[SG_MAX];
static int sgN = 0;
static bool sgStartHigh = false;
static double sgMhz = 433.92;

static void sgRxMode() {
  ccStrobe(0x36);          // SIDLE
  ccWrite(0x02, 0x0D);     // IOCFG0: serial data output (async)
  ccWrite(0x08, 0x32);     // PKTCTRL0: async serial mode
  ccWrite(0x12, 0x30);     // MDMCFG2: OOK, без sync-слова
  ccWrite(0x17, 0x30);     // MCSM1: остаться в RX
  ccSetFreq(sgMhz);
  pinMode(rfCcGdo, INPUT);
  ccStrobe(0x34);          // SRX
}

static void sgTxMode() {
  ccStrobe(0x36);
  ccWrite(0x08, 0x32);
  ccWrite(0x12, 0x30);
  ccSetFreq(sgMhz);
  pinMode(rfCcGdo, OUTPUT);
  digitalWrite(rfCcGdo, LOW);
}

// слушает эфир до paузы в сигнале или таймаута; возвращает true, если что-то записалось
static bool sgCapture(uint32_t timeoutMs) {
  sgN = 0;
  sgRxMode();
  delay(2);
  uint32_t t0 = millis();
  bool last = digitalRead(rfCcGdo);
  sgStartHigh = last;
  uint32_t lastT = micros(), idleFrom = 0;
  while (millis() - t0 < timeoutMs && sgN < SG_MAX) {
    bool v = digitalRead(rfCcGdo);
    if (v != last) {
      uint32_t now = micros();
      uint32_t d = now - lastT;
      lastT = now;
      last = v;
      idleFrom = 0;
      if (d > 40 && d < 60000) sgPulse[sgN++] = (uint16_t)(d > 65535 ? 65535 : d);
    } else if (sgN > 8) {
      if (!idleFrom) idleFrom = micros();
      else if (micros() - idleFrom > 12000) break;  // 12 мс тишины - конец посылки
    }
  }
  ccStrobe(0x36);
  return sgN > 8;
}

static void sgSend() {
  sgTxMode();
  ccStrobe(0x35);  // STX
  delayMicroseconds(300);
  bool lvl = sgStartHigh;
  digitalWrite(rfCcGdo, lvl);
  for (int i = 0; i < sgN; i++) {
    waitUs(sgPulse[i]);
    lvl = !lvl;
    digitalWrite(rfCcGdo, lvl);
  }
  ccStrobe(0x36);
  pinMode(rfCcGdo, INPUT);
}

static bool sgSave(const String &name) {
  SD.mkdir("/subghz");
  File f = SD.open("/subghz/" + name + ".sgc", FILE_WRITE);
  if (!f) return false;
  float mhz = (float)sgMhz;
  uint8_t sh = sgStartHigh ? 1 : 0;
  uint16_t n = (uint16_t)sgN;
  f.write((const uint8_t *)"SGC1", 4);
  f.write((const uint8_t *)&mhz, 4);
  f.write(&sh, 1);
  f.write((const uint8_t *)&n, 2);
  f.write((const uint8_t *)sgPulse, n * 2);
  f.close();
  return true;
}

static bool sgLoad(const String &path) {
  File f = SD.open(path, FILE_READ);
  if (!f) return false;
  char magic[4];
  float mhz;
  uint8_t sh;
  uint16_t n;
  bool ok = f.read((uint8_t *)magic, 4) == 4 && memcmp(magic, "SGC1", 4) == 0 && f.read((uint8_t *)&mhz, 4) == 4 &&
            f.read(&sh, 1) == 1 && f.read((uint8_t *)&n, 2) == 2 && n <= SG_MAX;
  if (ok) ok = f.read((uint8_t *)sgPulse, n * 2) == n * 2;
  f.close();
  if (!ok) return false;
  sgMhz = mhz;
  sgStartHigh = sh;
  sgN = n;
  return true;
}

static void sgPickFreq() {
  static const char *names[] = {"315.00 (US)", "390.00", "433.92 (EU)", "868.35 (EU)", "915.00 (US)"};
  static const double freqs[] = {315.00, 390.00, 433.92, 868.35, 915.00};
  int sel = 2;
  for (int i = 0; i < 5; i++)
    if (fabs(freqs[i] - sgMhz) < 0.01) sel = i;
  int r = popup("Frequency", {names[0], names[1], names[2], names[3], names[4]}, sel);
  if (r >= 0) sgMhz = freqs[r];
}

static void sgRecordScreen() {
  sgPickFreq();
  uint32_t t0 = millis();
  for (int i = 0; i <= 20; i++) {  // маленькая анимация ожидания
    header("Sub-GHz");
    txt("Listening...", 120, 40, ACC, 2, A_C);
    char b[24];
    snprintf(b, sizeof b, "%.2f MHz", sgMhz);
    txt(b, 120, 62, C_DIM, 0, A_C);
    cv.fillRoundRect(60, 86, 120, 6, 3, C_PANEL2);
    cv.fillRoundRect(60, 86, 6 * i, 6, 3, ACC);
    footer("press the remote's button now");
    present();
    delay(10);
  }
  bool ok = sgCapture(4000);
  (void)t0;
  if (!ok) {
    toast("No signal", C_WARN, 1200);
    return;
  }
  char info[32];
  snprintf(info, sizeof info, "%d pulses, %.2f MHz", sgN, sgMhz);
  if (!confirmBox("Save code?")) return;
  String name = "code";
  if (!textInput("Name", name, false, 16, 2) || !name.length()) return;
  bool ok2 = sgSave(name);
  toast(ok2 ? "Saved" : "SD error", ok2 ? C_OK : C_BAD, 900);
}

static void sgListScreen() {
  SD.mkdir("/subghz");
  File d = SD.open("/subghz");
  std::vector<String> names;
  if (d) {
    File e = d.openNextFile();
    while (e) {
      String n = e.name();
      if (!e.isDirectory() && n.endsWith(".sgc")) names.push_back(n);
      e = d.openNextFile();
    }
  }
  if (names.empty()) {
    toast("No saved codes", C_DIM, 1000);
    return;
  }
  std::sort(names.begin(), names.end());
  while (true) {
    int r = popup("Codes", names);
    if (r < 0) return;
    String path = names[r];
    if (!path.startsWith("/")) path = "/subghz/" + path;
    int act = popup(names[r].c_str(), {"Send", "Delete"});
    if (act == 0) {
      if (sgLoad(path) && confirmBox("Send now?")) {
        toast("Sending...", ACC, 10);
        sgSend();
        toast("Sent", C_OK, 800);
      }
    } else if (act == 1 && confirmBox("Delete code?")) {
      SD.remove(path);
      names.erase(names.begin() + r);
      if (names.empty()) return;
    }
  }
}

static void modCc1101() {
  rfBus();
  while (true) {
    int r = popup("CC1101", {"Spectrum", "Sub-GHz record", "Sub-GHz codes", "Chip info", "Pins"});
    if (r == 0) {
      uint8_t pt, vr;
      if (!ccDetect(pt, vr)) {
        char b[40];
        snprintf(b, sizeof b, "No chip on G%d", rfCcCs);
        toast(b, C_BAD, 1400);
        continue;
      }
      cc1101Spectrum();
    } else if (r == 1) {
      uint8_t pt, vr;
      if (!ccDetect(pt, vr)) {
        toast("No chip found", C_BAD, 1200);
        continue;
      }
      if (!sdMount()) {
        toast("No SD card", C_BAD, 1200);
        continue;
      }
      sgRecordScreen();
    } else if (r == 2) {
      if (!sdMount()) {
        toast("No SD card", C_BAD, 1200);
        continue;
      }
      sgListScreen();
    } else if (r == 3) {
      uint8_t pt = 0xFF, vr = 0xFF;
      bool ok = ccDetect(pt, vr);
      char l1[40], l2[40], l3[40], l4[40];
      snprintf(l1, sizeof l1, "chip: %s", ok ? "CC1101 found" : "not found");
      snprintf(l2, sizeof l2, "PARTNUM 0x%02X  VERSION 0x%02X (0x14 genuine)", pt, vr);
      snprintf(l3, sizeof l3, "VCC 3V3   GND GND   (не 5V!)");
      snprintf(l4, sizeof l4, "SCK G40  MOSI G14  MISO G39");
      char l5[32], l6[16];
      snprintf(l5, sizeof l5, "CSN G%-2d   GDO0 G%d", rfCcCs, rfCcGdo);
      snprintf(l6, sizeof l6, "GDO2 - не используется");
      infoCard("CC1101 wiring", {l1, l2, l3, l4, l5, l6, "RSSI scan: только приём"});
    } else if (r == 4) {
      int p = popup("Pin", {"CS pin", "GDO0 pin"});
      if (p == 0) rfPickPin("CS pin", rfCcCs, "gcc");
      else if (p == 1) rfPickPin("GDO0 pin", rfCcGdo, "ggd");
      rfBus();
    } else {
      break;
    }
  }
  rfBusDone();
}

// ---------------------------------------------------------------- nRF24

static uint8_t nrXfer(uint8_t cmd, uint8_t val, bool two) {
  SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));
  digitalWrite(rfNrCs, LOW);
  delayMicroseconds(2);
  SPI.transfer(cmd);
  uint8_t r = two ? SPI.transfer(val) : 0;
  digitalWrite(rfNrCs, HIGH);
  SPI.endTransaction();
  return r;
}
static uint8_t nrRead(uint8_t r) { return nrXfer(r & 0x1F, 0xFF, true); }
static void nrWrite(uint8_t r, uint8_t v) { nrXfer(0x20 | (r & 0x1F), v, true); }

static bool nrDetect() {
  pinMode(rfNrCe, OUTPUT);
  digitalWrite(rfNrCe, LOW);
  uint8_t aw = nrRead(0x03);
  nrWrite(0x05, 0x2A);
  uint8_t ch = nrRead(0x05);
  return aw >= 1 && aw <= 3 && ch == 0x2A;
}

static void nrfScanner() {
  float val[126], peak[126];
  for (int i = 0; i < 126; i++) val[i] = peak[i] = 0;
  nrWrite(0x00, 0x03);  // PWR_UP, PRIM_RX
  nrWrite(0x01, 0x00);  // без автоподтверждения
  nrWrite(0x06, 0x0F);  // 2 Мбит/с
  delay(5);
  bool paused = false;
  while (true) {
    Ev e = pollKeys();
    if (e.any) {
      if (e.back || e.del) break;
      if (e.tab) for (int i = 0; i < 126; i++) peak[i] = 0;
      if (e.enter) paused = !paused;
    }
    if (!paused) {
      uint8_t hits[126];
      for (int i = 0; i < 126; i++) hits[i] = 0;
      for (int pass = 0; pass < 4; pass++) {
        for (int ch = 0; ch < 126; ch++) {
          nrWrite(0x05, ch);
          digitalWrite(rfNrCe, HIGH);
          delayMicroseconds(140);
          digitalWrite(rfNrCe, LOW);
          if (nrRead(0x09) & 1) hits[ch]++;
        }
      }
      for (int i = 0; i < 126; i++) {
        float t = hits[i] / 4.0f;
        val[i] = val[i] * 0.7f + t * 0.3f;
        if (val[i] > peak[i]) peak[i] = val[i];
        else peak[i] = peak[i] > 0.004f ? peak[i] - 0.004f : 0;
      }
    }
    header("nRF24 2.4 GHz");
    txt(paused ? "paused" : "scanning", 6, 22, paused ? C_WARN : C_DIM, 0, A_L);
    txt("2400-2525 MHz", 234, 22, C_DIM, 0, A_R);
    const int gx = 8, gy = 34, gw = 224, gh = 70;
    cv.fillRoundRect(gx - 2, gy - 3, gw + 4, gh + 6, 4, C_PANEL);
    for (int i = 0; i < 126; i++) {
      int x = gx + i * gw / 126;
      int h = (int)(val[i] * gh), hp = (int)(peak[i] * gh);
      if (h > gh) h = gh;
      if (hp > gh) hp = gh;
      uint16_t col = val[i] > 0.6f ? C_BAD : (val[i] > 0.25f ? C_WARN : C_OK);
      if (h > 0) cv.fillRect(x, gy + gh - h, 2, h, col);
      if (hp > 0) cv.fillRect(x, gy + gh - hp, 2, 1, C_TEXT);
    }
    // метки Wi-Fi каналов 1, 6, 11
    for (int w = 1; w <= 13; w += 5) {
      int ch = 12 + 5 * (w - 1);
      int x = gx + ch * gw / 126;
      cv.drawFastVLine(x, gy + gh - 4, 4, ACC);
      char b[4];
      snprintf(b, sizeof b, "%d", w);
      txt(b, x, gy + gh + 4, ACC, 0, A_C);
    }
    footer("Enter pause   Tab clear peaks   ` back");
    present();
    delay(4);
  }
  digitalWrite(rfNrCe, LOW);
  nrWrite(0x00, 0x00);
}

static void modNrf24() {
  rfBus();
  while (true) {
    int r = popup("nRF24L01", {"2.4 GHz scan", "Chip info", "CS pin", "CE pin"});
    if (r == 0) {
      if (!nrDetect()) {
        char b[40];
        snprintf(b, sizeof b, "No chip CS G%d CE G%d", rfNrCs, rfNrCe);
        toast(b, C_BAD, 1500);
        continue;
      }
      nrfScanner();
    } else if (r == 1) {
      bool ok = nrDetect();
      char l1[40], l2[48], l3[40], l4[40], l5[32];
      snprintf(l1, sizeof l1, "chip: %s", ok ? "nRF24 found" : "not found");
      snprintf(l2, sizeof l2, "SETUP_AW 0x%02X  CONFIG 0x%02X", nrRead(0x03), nrRead(0x00));
      snprintf(l3, sizeof l3, "VCC 3V3   GND GND   (не 5V!)");
      snprintf(l4, sizeof l4, "SCK G40  MOSI G14  MISO G39");
      snprintf(l5, sizeof l5, "CSN G%-2d   CE G%d  IRQ - не нужен", rfNrCs, rfNrCe);
      infoCard("nRF24L01 wiring", {l1, l2, l3, l4, l5, "Carrier scan: только приём"});
    } else if (r == 2) {
      rfPickPin("CS pin", rfNrCs, "gnc");
      rfBus();
    } else if (r == 3) {
      rfPickPin("CE pin", rfNrCe, "gne");
      rfBus();
    } else {
      break;
    }
  }
  rfBusDone();
}

// ---------------------------------------------------------------- RFID/NFC: только чтение и сравнение UID
// Клонирование чужих карт (запись блоков, подбор ключей, magic-болванки) сюда не входит -
// только прочитать и узнать свою метку, как делает любой бесконтактный считыватель.

// ---- RC522 (SPI, 13.56 МГц, Mifare/NTAG, cascade level 1 и 2) ----
#define RC_COMMAND 0x01
#define RC_COMIRQ 0x04
#define RC_ERROR 0x06
#define RC_FIFODATA 0x09
#define RC_FIFOLEVEL 0x0A
#define RC_BITFRAMING 0x0D
#define RC_MODE 0x11
#define RC_TXCONTROL 0x14
#define RC_TXASK 0x15
#define RC_CRCRESULTM 0x21
#define RC_CRCRESULTL 0x22
#define RC_TMODE 0x2A
#define RC_TPRESCALER 0x2B
#define RC_TRELOADH 0x2C
#define RC_TRELOADL 0x2D
#define RC_VERSION 0x37

static uint8_t rcXfer(uint8_t a, uint8_t v, bool write) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(rfRcCs, LOW);
  SPI.transfer(write ? ((a << 1) & 0x7E) : (((a << 1) & 0x7E) | 0x80));
  uint8_t r = SPI.transfer(v);
  digitalWrite(rfRcCs, HIGH);
  SPI.endTransaction();
  return r;
}
static uint8_t rcRead(uint8_t a) { return rcXfer(a, 0, false); }
static void rcWrite(uint8_t a, uint8_t v) { rcXfer(a, v, true); }
static void rcMask(uint8_t a, uint8_t m, bool set) { rcWrite(a, set ? (rcRead(a) | m) : (rcRead(a) & ~m)); }

static bool rcInit() {
  digitalWrite(rfRcRst, LOW);
  delayMicroseconds(5);
  digitalWrite(rfRcRst, HIGH);
  delay(3);
  rcWrite(RC_COMMAND, 0x0F);  // SoftReset
  delay(50);
  rcWrite(RC_TMODE, 0x8D);
  rcWrite(RC_TPRESCALER, 0x3E);
  rcWrite(RC_TRELOADL, 30);
  rcWrite(RC_TRELOADH, 0);
  rcWrite(RC_TXASK, 0x40);
  rcWrite(RC_MODE, 0x3D);
  rcMask(RC_TXCONTROL, 0x03, true);  // антенна вкл
  return rcRead(RC_VERSION) != 0x00 && rcRead(RC_VERSION) != 0xFF;
}

// команда PCD_TRANSCEIVE: отправить sendData, получить до *backLen байт
static bool rcToCard(const uint8_t *send, uint8_t sendLen, uint8_t *back, uint8_t *backLen) {
  rcWrite(RC_COMMAND, 0x00);
  rcWrite(RC_COMIRQ, 0x7F);
  rcWrite(RC_FIFOLEVEL, 0x80);
  for (uint8_t i = 0; i < sendLen; i++) rcWrite(RC_FIFODATA, send[i]);
  rcWrite(RC_COMMAND, 0x0C);  // Transceive
  rcMask(RC_BITFRAMING, 0x80, true);
  uint32_t t0 = millis();
  uint8_t irq;
  do { irq = rcRead(RC_COMIRQ); } while (!(irq & 0x30) && millis() - t0 < 60);
  rcMask(RC_BITFRAMING, 0x80, false);
  if (millis() - t0 >= 60 || (rcRead(RC_ERROR) & 0x1B)) return false;
  uint8_t n = rcRead(RC_FIFOLEVEL);
  if (n > *backLen) n = *backLen;
  for (uint8_t i = 0; i < n; i++) back[i] = rcRead(RC_FIFODATA);
  *backLen = n;
  return n > 0;
}

static bool rcRequestA() {
  rcWrite(RC_BITFRAMING, 0x07);
  uint8_t cmd = 0x26, back[4], len = 4;
  bool ok = rcToCard(&cmd, 1, back, &len);
  rcWrite(RC_BITFRAMING, 0x00);
  return ok;
}

static bool rcCrc(const uint8_t *d, uint8_t n, uint8_t *out2) {
  rcWrite(RC_COMMAND, 0x00);
  rcMask(0x05, 0x04, false);  // DivIrqReg CRCIRq
  rcWrite(RC_FIFOLEVEL, 0x80);
  for (uint8_t i = 0; i < n; i++) rcWrite(RC_FIFODATA, d[i]);
  rcWrite(RC_COMMAND, 0x03);  // CalcCRC
  uint32_t t0 = millis();
  while (!(rcRead(0x05) & 0x04) && millis() - t0 < 50) {}
  if (millis() - t0 >= 50) return false;
  out2[0] = rcRead(RC_CRCRESULTL);
  out2[1] = rcRead(RC_CRCRESULTM);
  return true;
}

// один уровень каскада анти-коллизии+выбора; возвращает 4 полученных байта UID (или CT+3 байта) в out
static bool rcCascade(uint8_t level, uint8_t *out4, bool &isCascadeTag) {
  uint8_t sel = level == 1 ? 0x93 : (level == 2 ? 0x95 : 0x97);
  uint8_t req[2] = {sel, 0x20};
  uint8_t back[5], len = 5;
  if (!rcToCard(req, 2, back, &len) || len < 5) return false;
  uint8_t bcc = back[0] ^ back[1] ^ back[2] ^ back[3];
  if (bcc != back[4]) return false;
  memcpy(out4, back, 4);
  isCascadeTag = (back[0] == 0x88);
  uint8_t sframe[9] = {sel, 0x70, back[0], back[1], back[2], back[3], back[4]};
  if (!rcCrc(sframe, 7, sframe + 7)) return false;
  uint8_t sback[3], slen = 3;
  return rcToCard(sframe, 9, sback, &slen);
}

// полный UID 4 или 7 байт
static bool rcReadUid(uint8_t *uid, uint8_t &uidLen) {
  if (!rcRequestA()) return false;
  uint8_t l1[4];
  bool casc1;
  if (!rcCascade(1, l1, casc1)) return false;
  if (!casc1) {
    memcpy(uid, l1, 4);
    uidLen = 4;
    return true;
  }
  memcpy(uid, l1 + 1, 3);  // байт 0 был 0x88 (CT), не часть UID
  uint8_t l2[4];
  bool casc2;
  if (!rcCascade(2, l2, casc2)) return false;
  if (!casc2) {
    memcpy(uid + 3, l2, 4);
    uidLen = 7;
    return true;
  }
  memcpy(uid + 3, l2 + 1, 3);
  uint8_t l3[4];
  bool casc3;
  if (!rcCascade(3, l3, casc3) || casc3) return false;
  memcpy(uid + 6, l3, 4);
  uidLen = 10;
  return true;
}

// ---- PN532 (SPI, режим кадров 00 00 FF ...) ----
static void pnWriteByte(uint8_t b) {  // PN532 ждёт младший бит первым
  SPI.beginTransaction(SPISettings(1000000, LSBFIRST, SPI_MODE0));
  SPI.transfer(b);
  SPI.endTransaction();
}
static uint8_t pnReadByte() {
  SPI.beginTransaction(SPISettings(1000000, LSBFIRST, SPI_MODE0));
  uint8_t r = SPI.transfer(0x00);
  SPI.endTransaction();
  return r;
}

static bool pnReady() {
  digitalWrite(rfPnCs, LOW);
  pnWriteByte(0x02);
  uint8_t s = pnReadByte();
  digitalWrite(rfPnCs, HIGH);
  return s & 1;
}

static void pnCommand(const uint8_t *data, uint8_t len) {  // data[0] = код команды
  uint8_t sum = 0xD4;
  for (uint8_t i = 0; i < len; i++) sum += data[i];
  uint8_t lcs = (uint8_t)(~(len + 1) + 1);
  uint8_t dcs = (uint8_t)(~sum + 1);
  digitalWrite(rfPnCs, LOW);
  pnWriteByte(0x01);
  uint8_t pre[6] = {0x00, 0x00, 0xFF, (uint8_t)(len + 1), lcs, 0xD4};
  for (uint8_t i = 0; i < 6; i++) pnWriteByte(pre[i]);
  for (uint8_t i = 0; i < len; i++) pnWriteByte(data[i]);
  pnWriteByte(dcs);
  pnWriteByte(0x00);
  digitalWrite(rfPnCs, HIGH);
}

static bool pnWaitAck(uint32_t ms) {
  uint32_t t0 = millis();
  while (!pnReady()) {
    if (millis() - t0 > ms) return false;
    delay(2);
  }
  digitalWrite(rfPnCs, LOW);
  pnWriteByte(0x03);
  uint8_t ack[6];
  for (uint8_t i = 0; i < 6; i++) ack[i] = pnReadByte();
  digitalWrite(rfPnCs, HIGH);
  return ack[3] == 0xFF && ack[4] == 0x00;  // 00 00 FF 00 FF 00
}

// читает ответ в buf, возвращает длину полезных данных после TFI+код команды
static int pnReadResp(uint8_t *buf, uint8_t cap, uint32_t ms) {
  uint32_t t0 = millis();
  while (!pnReady()) {
    if (millis() - t0 > ms) return -1;
    delay(2);
  }
  digitalWrite(rfPnCs, LOW);
  pnWriteByte(0x03);
  uint8_t pre[5];
  for (uint8_t i = 0; i < 5; i++) pre[i] = pnReadByte();
  if (pre[0] != 0x00 || pre[1] != 0x00 || pre[2] != 0xFF) {
    digitalWrite(rfPnCs, HIGH);
    return -1;
  }
  uint8_t len = pre[3];  // TFI + данные
  if (len < 1) len = 1;
  uint8_t tfi = pnReadByte();
  uint8_t n = len - 1;
  if (n > cap) n = cap;
  for (uint8_t i = 0; i < n; i++) buf[i] = pnReadByte();
  pnReadByte();
  pnReadByte();  // DCS, postamble
  digitalWrite(rfPnCs, HIGH);
  (void)tfi;
  return n;
}

static bool pnWake() {
  uint8_t cmd[1] = {0x02};  // GetFirmwareVersion
  pnCommand(cmd, 1);
  if (!pnWaitAck(20)) return false;
  uint8_t resp[8];
  return pnReadResp(resp, 8, 100) >= 2;
}

static bool pnReadUid(uint8_t *uid, uint8_t &uidLen) {
  uint8_t cmd[3] = {0x4A, 1, 0x00};  // InListPassiveTarget, 1 карта, 106 кбит Type A
  pnCommand(cmd, 3);
  if (!pnWaitAck(20)) return false;
  uint8_t resp[24];
  int n = pnReadResp(resp, 24, 300);
  // resp: код-ответа(0x4B), NbTg, Tg, SENS_RES(2), SEL_RES, NFCIDLength, NFCID...
  if (n < 8 || resp[1] == 0) return false;
  uint8_t idLen = resp[6];
  if (idLen > 10) idLen = 10;
  memcpy(uid, resp + 7, idLen);
  uidLen = idLen;
  return true;
}

// ---- общий экран: один тип ридера, читать/сравнивать/сохранять UID ----
enum { NF_RC522 = 0, NF_PN532 = 1 };

static String uidHex(const uint8_t *u, uint8_t n) {
  String s;
  char b[4];
  for (uint8_t i = 0; i < n; i++) {
    snprintf(b, sizeof b, "%02X", u[i]);
    s += b;
    if (i + 1 < n) s += ':';
  }
  return s;
}

static bool nfReadOnce(int kind, uint8_t *uid, uint8_t &len) {
  if (kind == NF_RC522) return rcInit() && rcReadUid(uid, len);
  return pnWake() && pnReadUid(uid, len);
}

static void nfScanScreen(int kind) {
  uint8_t uid[10], len = 0;
  uint32_t t0 = millis();
  bool found = false;
  while (millis() - t0 < 4000) {
    Ev e = pollKeys();
    if (e.any && isBack(e)) return;
    if (nfReadOnce(kind, uid, len)) {
      found = true;
      break;
    }
    header("RFID/NFC");
    txt("Hold the tag...", 120, 50, ACC, 2, A_C);
    int p = (int)((millis() - t0) * 180 / 4000);
    cv.fillRoundRect(30, 76, 180, 6, 3, C_PANEL2);
    cv.fillRoundRect(30, 76, p, 6, 3, ACC);
    footer("` cancel");
    present();
  }
  if (!found) {
    toast("No tag found", C_WARN, 1100);
    return;
  }
  String hex = uidHex(uid, len);
  char l2[16];
  snprintf(l2, sizeof l2, "%u bytes", len);
  infoCard("Tag found", {hex, l2, "Enter/any key - back"});
  SD.mkdir("/rfid");
  if (confirmBox("Save UID?")) {
    String name = "tag";
    if (textInput("Name", name, false, 16, 2) && name.length()) {
      File f = SD.open("/rfid/" + name + ".uid", FILE_WRITE);
      if (f) {
        f.println(hex);
        f.close();
        toast("Saved", C_OK, 800);
      }
    }
  }
}

static void nfCompareScreen(int kind) {
  File d = SD.open("/rfid");
  std::vector<String> names;
  if (d) {
    File e = d.openNextFile();
    while (e) {
      String n = e.name();
      if (!e.isDirectory() && n.endsWith(".uid")) names.push_back(n);
      e = d.openNextFile();
    }
  }
  if (names.empty()) {
    toast("No saved tags", C_DIM, 1000);
    return;
  }
  std::sort(names.begin(), names.end());
  uint8_t uid[10], len = 0;
  uint32_t t0 = millis();
  bool found = false;
  while (millis() - t0 < 4000) {
    Ev e = pollKeys();
    if (e.any && isBack(e)) return;
    if (nfReadOnce(kind, uid, len)) {
      found = true;
      break;
    }
    header("RFID/NFC");
    txt("Hold the tag...", 120, 50, ACC, 2, A_C);
    footer("` cancel");
    present();
  }
  if (!found) {
    toast("No tag found", C_WARN, 1100);
    return;
  }
  String hex = uidHex(uid, len);
  for (auto &n : names) {
    String path = "/rfid/" + n;
    File f = SD.open(path, FILE_READ);
    if (!f) continue;
    String saved = f.readStringUntil('\n');
    f.close();
    saved.trim();
    if (saved == hex) {
      infoCard("Match", {n.substring(0, n.length() - 4), hex});
      return;
    }
  }
  infoCard("No match", {hex, "not in saved list"});
}

static void modRfid() {
  int kind = pf.getUChar("nfk", NF_RC522);
  while (true) {
    int r = popup("RFID/NFC", {kind == NF_RC522 ? "> RC522" : "RC522", kind == NF_PN532 ? "> PN532" : "PN532",
                                "Scan tag", "Compare to saved", "Pins", "Info"});
    if (r == 0 || r == 1) {
      kind = r;
      pf.putUChar("nfk", kind);
    } else if (r == 2) {
      rfBus();
      nfScanScreen(kind);
      rfBusDone();
    } else if (r == 3) {
      if (!sdMount()) {
        toast("No SD card", C_BAD, 1200);
        continue;
      }
      rfBus();
      nfCompareScreen(kind);
      rfBusDone();
    } else if (r == 4) {
      if (kind == NF_RC522) {
        int p = popup("Pin", {"CS pin", "RST pin"});
        if (p == 0) rfPickPin("CS pin", rfRcCs, "grc");
        else if (p == 1) rfPickPin("RST pin", rfRcRst, "grr");
      } else {
        rfPickPin("CS pin", rfPnCs, "gpn");
      }
    } else if (r == 5) {
      char lp[32];
      if (kind == NF_RC522) {
        snprintf(lp, sizeof lp, "SDA/CS G%-2d  RST G%d", rfRcCs, rfRcRst);
        infoCard("RC522 wiring", {"VCC 3.3V   GND GND   (не 5V!)", "SCK G40  MOSI G14  MISO G39", lp,
                                   "IRQ - не используется", "Mifare, NTAG, только UID"});
      } else {
        snprintf(lp, sizeof lp, "SS/CS G%d", rfPnCs);
        infoCard("PN532 wiring", {"VCC 3.3V   GND GND   (не 5V!)", "SCK G40  MOSI G14  MISO G39", lp,
                                   "переключатель на модуле: режим SPI", "Type A 106k, только UID"});
      }
    } else {
      break;
    }
  }
}

static void modGpio() {
  rfPinsLoad();
  while (true) {
    int r = popup("GPIO", {"Pins", "I2C scan", "CC1101 sub-GHz", "nRF24 2.4 GHz", "RFID/NFC", "Pin map"});
    if (r == 0) toolPins();
    else if (r == 1) toolI2c();
    else if (r == 2) modCc1101();
    else if (r == 3) modNrf24();
    else if (r == 4) modRfid();
    else if (r == 5)
      infoCard("EXT 14-pin / Grove",
               {"left : G3 G4 G6 G40 G14 G39 G5", "right: 5VIN GND 5VOUT G8 G9 G13 G15",
                "Grove: G1 G2 5V GND", "Busy: G8/G9 (kbd, IMU, audio I2C)", "Shared with SD: G40 G14 G39",
                "Free: G1-G6, G13, G15 (~20 mA max)"});
    else break;
  }
}

static uint32_t menuT0 = 0;       // момент появления меню (для въезда плиток)
static float mCurC = 0, mCurR = 0;  // анимированный курсор (колонка, ряд)
static float mScroll = 0;           // анимированная прокрутка рядов
static uint32_t mLast = 0;

static void tilePos(int i, float scroll, int &x, int &y) {
  x = 4 + (i % 5) * 47;
  y = 24 + (int)lroundf(((i / 5) - scroll) * 49);
}

// плитка раскрывается на весь экран, потом модуль рисует себя сам
static void openAnim(int sel) {
  int tx, ty;
  tilePos(sel, (sel / 5 >= 2) ? 1.0f : 0.0f, tx, ty);
  uint16_t col = shade(ACC, 30);
  for (int f = 1; f <= 6; f++) {
    float p = easeOut(f / 6.0f);
    int x = tx - (int)(tx * p), y = ty - (int)(ty * p);
    int w = 44 + (int)((240 - 44) * p), h = 46 + (int)((135 - 46) * p);
    cv.fillRoundRect(x, y, w, h, 7 - (int)(5 * p), col);
    cv.drawRoundRect(x, y, w, h, 7 - (int)(5 * p), ACC);
    present();
    delay(8);
  }
}

static void runModule(int i) {
  openAnim(i);
  switch (i) {
    case 0: modWifi(); break;
    case 1: modHotspot(); break;
    case 2: modBle(); break;
    case 3: modMotion(); break;
    case 4: modSound(); break;
    case 5: modIr(); break;
    case 6: modNotes(); break;
    case 7: modFiles(); break;
    case 8: modUsb(); break;
    case 9: modSystem(); break;
    case 10: modApps(); break;
    case 11: modTools(); break;
    default: modGpio(); break;
  }
  micOff();
  menuT0 = millis();
  mLast = 0;
}

static void drawMenu(int sel) {
  uint32_t now = millis();
  float dt = mLast ? (float)(now - mLast) : 16.0f;
  mLast = now;
  if (dt > 100) dt = 100;
  // плавный курсор и прокрутка (экспоненциальное сглаживание)
  float k = 1.0f - powf(0.5f, dt / 35.0f);
  float tc = (float)(sel % 5), tr = (float)(sel / 5);
  float ts = (sel / 5 >= 2) ? 1.0f : 0.0f;
  mCurC += (tc - mCurC) * k;
  mCurR += (tr - mCurR) * k;
  mScroll += (ts - mScroll) * k;
  if (fabsf(tc - mCurC) < 0.01f) mCurC = tc;
  if (fabsf(tr - mCurR) < 0.01f) mCurR = tr;
  if (fabsf(ts - mScroll) < 0.01f) mScroll = ts;

  header("Cardputer Kit");
  cv.setClipRect(0, 20, 240, 100);
  // основания плиток (с въездом снизу по очереди)
  int ox[MENU_N], oy[MENU_N];
  bool vis[MENU_N];
  for (int i = 0; i < MENU_N; i++) {
    int x, y;
    tilePos(i, mScroll, x, y);
    float p = ((float)(now - menuT0) - (i % 5) * 28 - (i / 5) * 45) / 240.0f;
    vis[i] = p > 0;
    ox[i] = x;
    oy[i] = y + (int)((1 - easeOut(p)) * 40);
    if (!vis[i] || oy[i] > 121 || oy[i] + 46 < 20) { vis[i] = false; continue; }
    cv.fillRoundRect(ox[i], oy[i], 44, 46, 7, C_PANEL);
  }
  // курсор — один скользящий прямоугольник
  int cx = 4 + (int)lroundf(mCurC * 47);
  int cy = 24 + (int)lroundf((mCurR - mScroll) * 49);
  bool settled = (now - menuT0) > 600;
  if (settled) {
    cv.fillRoundRect(cx, cy, 44, 46, 7, shade(ACC, 30));
    cv.drawRoundRect(cx, cy, 44, 46, 7, ACC);
    cv.drawRoundRect(cx + 1, cy + 1, 42, 44, 6, shade(ACC, 60));
  }
  // иконки и подписи
  int bob = (int)lroundf(sinf(now / 220.0f) * 1.5f);
  for (int i = 0; i < MENU_N; i++) {
    if (!vis[i]) continue;
    bool s = settled && (i == sel);
    int by = s ? bob : 0;
    drawIcon(MENU[i].icon, ox[i] + 22, oy[i] + 17 + by, s ? ACC : C_TEXT);
    txt(MENU[i].name, ox[i] + 22, oy[i] + 35, s ? C_TEXT : C_DIM, 0, A_C);
  }
  cv.clearClipRect();
  // индикатор рядов справа
  int rows = (MENU_N + 4) / 5;
  for (int r = 0; r < rows; r++)
    cv.fillCircle(238, 60 + r * 8, 1, (r == sel / 5) ? ACC : C_PANEL2);
  footer("; . , / move  Enter open  1-0 - quick");
}

static void splash() {
  for (int i = 0; i <= 20; i++) {
    cv.fillSprite(C_BG);
    txt("CARDPUTER", 120, 38, ACC, 4, A_C);
    txt("KIT", 120, 64, C_TEXT, 4, A_C);
    cv.fillRoundRect(60, 98, 120, 4, 2, C_PANEL2);
    cv.fillRoundRect(60, 98, 6 * i, 4, 2, ACC);
    txt("v" KIT_VERSION, 120, 110, C_DIM, 0, A_C);
    present();
    delay(25);
  }
}

void setup() {
  auto cfg = M5.config();
  M5Cardputer.begin(cfg, true);
  pf.begin("cpkit", false);
  clearBootSel();
  loadSettings();
  applySettings();
  M5Cardputer.Display.fillScreen(TFT_BLACK);
  cv.setColorDepth(16);
  cv.createSprite(240, 135);
  lastAct = millis();
  splash();
  autoStart();
  menuT0 = millis();
}

void loop() {
  static int sel = 0;
  Ev e = pollKeys();
  if (e.any) {
    if (e.left) sel = (sel + MENU_N - 1) % MENU_N;
    else if (e.right) sel = (sel + 1) % MENU_N;
    else if (e.up || e.down) {
      int rows = (MENU_N + 4) / 5, col = sel % 5, row = sel / 5;
      row = e.up ? (row + rows - 1) % rows : (row + 1) % rows;
      sel = row * 5 + col;
      if (sel >= MENU_N) sel = MENU_N - 1;
    } else if (e.enter) runModule(sel);
    else {
      for (size_t i = 0; i < e.chars.length(); i++) {
        char c = e.chars[i];
        if ((c >= '1' && c <= '9') || c == '0' || c == '-' || c == '=' || c == '\\') {
          sel = c == '0' ? 9 : c == '-' ? 10 : c == '=' ? 11 : c == '\\' ? 12 : c - '1';
          runModule(sel);
        }
      }
    }
  }
  drawMenu(sel);
  present();
  delay(12);
}
