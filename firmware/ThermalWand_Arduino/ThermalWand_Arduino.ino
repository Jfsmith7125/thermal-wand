/*
  Thermal Wand v1.2
  LilyGO T-Beam v1.2 (AXP2101) + ST7796 4.0" SPI 320x480 w/ XPT2046 touch + SparkFun MLX90640 (110x75)

  Wiring (as built):
    Display  CS=25 DC=2 MOSI=13 SCK=14 RESET=RST(EN) LED=3V3, SDO not connected
    Touch    T_CLK=14 T_DIN=13 T_DO=39(VN) T_CS=15, T_IRQ not connected
    MLX      SDA=21 SCL=22 (shared with AXP2101 @0x34), 3.3V, GND
    Button   IO38 (side button) = freeze / unfreeze. Hold IO38 while powering on = touch calibration.

  Libraries: TFT_eSPI (Bodmer), Adafruit MLX90640 (+ Adafruit BusIO), XPowersLib (lewisxhe)
  Arduino IDE: replace TFT_eSPI/User_Setup.h with the User_Setup.h shipped next to this sketch.
*/
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <TFT_eSPI.h>
// Adafruit keeps the Melexis per-subpage API private. Expose it so each half-frame is shown as soon as it arrives.
#define private public
#include <Adafruit_MLX90640.h>
#undef private
#define XPOWERS_CHIP_AXP2101
#include <XPowersLib.h>
#include <Preferences.h>

// ============================ USER CONFIG ============================
// Sensor mounting. The pod puts the sensor rotated 90° so the 110° axis is vertical.
// If the picture is sideways or mirrored: point at your hand, move it right, and fix with these.
#define SENSOR_ROTATION 90        // 0, 90, 180 or 270 (clockwise)
#define FLIP_X          0         // 1 = mirror left/right
#define FLIP_Y          0         // 1 = mirror up/down
#define MLX_RATE        MLX90640_16_HZ  // 16 Hz half-frames. 8_HZ = less noise but slower, 32_HZ = noisier
#define I2C_HZ          400000    // AXP2101 (battery chip) traffic stays at 400 kHz
#define MLX_I2C_HZ      1000000   // sensor reads at 1 MHz (drop to 800000 if you see glitches)
#define EMISSIVITY      0.95f     // 0.95 suits PCBs, plastic, skin, paint. Shiny metal reads low: tape it
#define MIN_SPAN_C      3.0f      // auto range never narrower than this (stops noise blowing up)
#define SMOOTH_DEFAULT  1         // 1 = remove chess-mode checkerboard (tap the readout area to toggle)
// =====================================================================

#define PIN_SDA 21
#define PIN_SCL 22
#define PIN_BTN 38

static const int SCR_W = 320, SCR_H = 480;
static const int IMG_AREA_H = 384;          // top 384 px for the image, bottom 96 px for UI
static const int UI_Y = IMG_AREA_H;

TFT_eSPI tft;
Adafruit_MLX90640 mlx;
XPowersPMU pmu;
Preferences prefs;

// ---------- shared state between sensor task (core 0) and UI (core 1) ----------
static float frameBuf[2][768];
static volatile int latest = -1;
static volatile uint32_t frameSeq = 0;
static SemaphoreHandle_t frameMux;
static SemaphoreHandle_t i2cMux;
static volatile bool frozen = false;
static volatile int battPct = -1;
static volatile bool charging = false;
static volatile float sensorTa = NAN;

// ---------- image geometry (after rotation) ----------
static int GW, GH;          // grid width/height after rotation (24x32 or 32x24)
static int S;               // integer upscale factor
static int IW, IH, X0, Y0;  // drawn image size/offset on screen
static float img[768];
static uint8_t  xi0[SCR_W], xi1[SCR_W];
static uint16_t xw[SCR_W];  // 0..256 weight
static uint16_t lineBuf[SCR_W * 8];

// ---------- palettes ----------
static uint16_t lut[256];
static int paletteIdx = 0;
static const char *paletteName[] = {"IRON", "RAINBOW", "GRAY"};

// ---------- UI state ----------
static bool rangeLocked = false;
static float lo = 20, hi = 35;
static int spotX = -1, spotY = -1;      // grid cell, -1 = centre
static uint16_t touchCal[5];
static bool smoothOn = SMOOTH_DEFAULT;
static float imgRaw[768];

// =================================================================
static uint16_t rgb(float r, float g, float b) { return tft.color565((uint8_t)r, (uint8_t)g, (uint8_t)b); }

static void buildPalette(int p) {
  struct Stop { float t, r, g, b; };
  static const Stop iron[] = {{0, 0, 0, 0}, {0.15, 30, 0, 90}, {0.35, 140, 0, 150}, {0.55, 220, 40, 60},
                              {0.75, 250, 140, 0}, {0.9, 255, 220, 40}, {1, 255, 255, 255}};
  static const Stop rainbow[] = {{0, 0, 0, 120}, {0.2, 0, 0, 255}, {0.4, 0, 220, 255}, {0.55, 0, 230, 0},
                                 {0.7, 255, 255, 0}, {0.85, 255, 100, 0}, {1, 255, 0, 0}};
  static const Stop gray[] = {{0, 0, 0, 0}, {1, 255, 255, 255}};
  const Stop *s = p == 0 ? iron : p == 1 ? rainbow : gray;
  int n = p == 0 ? 7 : p == 1 ? 7 : 2;
  for (int i = 0; i < 256; i++) {
    float t = i / 255.0f;
    int k = 0;
    while (k < n - 2 && t > s[k + 1].t) k++;
    float u = (t - s[k].t) / (s[k + 1].t - s[k].t);
    u = constrain(u, 0.f, 1.f);
    lut[i] = rgb(s[k].r + (s[k + 1].r - s[k].r) * u, s[k].g + (s[k + 1].g - s[k].g) * u,
                 s[k].b + (s[k + 1].b - s[k].b) * u);
  }
}

// ---------- sensor task ----------
// Reads ONE half-frame (chess subpage) at a time and publishes the merged image immediately,
// so the screen updates at the subpage rate instead of waiting for both halves.
static void sensorTask(void *) {
  static uint16_t mlxFrame[834];
  static float live[768];
  int w = 0, pagesSeen = 0;
  uint32_t lastBatt = 0;
  for (;;) {
    if (frozen) { vTaskDelay(pdMS_TO_TICKS(50)); }
    else {
      xSemaphoreTake(i2cMux, portMAX_DELAY);
      Wire.setClock(MLX_I2C_HZ);
      int rc = mlx.MLX90640_GetFrameData(0, mlxFrame);       // waits for the next subpage, returns 0/1
      Wire.setClock(I2C_HZ);
      xSemaphoreGive(i2cMux);
      if (rc >= 0) {
        float ta = mlx.MLX90640_GetTa(mlxFrame, &mlx._params);
        sensorTa = ta;
        mlx.MLX90640_CalculateTo(mlxFrame, &mlx._params, EMISSIVITY, ta - 8.0f, live);  // updates this half only
        mlx.MLX90640_BadPixelsCorrection(mlx._params.brokenPixels, live, 1, &mlx._params);
        mlx.MLX90640_BadPixelsCorrection(mlx._params.outlierPixels, live, 1, &mlx._params);
        if (pagesSeen < 2) pagesSeen++;
        if (pagesSeen >= 2) {                                   // both halves filled at least once
          memcpy(frameBuf[w], live, sizeof live);
          xSemaphoreTake(frameMux, portMAX_DELAY);
          latest = w; w ^= 1; frameSeq++;
          xSemaphoreGive(frameMux);
        }
      } else {
        vTaskDelay(pdMS_TO_TICKS(20));
      }
    }
    if (millis() - lastBatt > 5000) {
      lastBatt = millis();
      xSemaphoreTake(i2cMux, portMAX_DELAY);
      battPct = pmu.isBatteryConnect() ? pmu.getBatteryPercent() : -1;
      charging = pmu.isCharging();
      xSemaphoreGive(i2cMux);
    }
  }
}

// ---------- frame processing ----------
static void fixBadPixels(float *f) {
  for (int i = 0; i < 768; i++) {
    float v = f[i];
    if (isfinite(v) && v > -40 && v < 450) continue;
    int r = i / 32, c = i % 32;
    float sum = 0; int n = 0;
    const int dr[4] = {-1, 1, 0, 0}, dc[4] = {0, 0, -1, 1};
    for (int k = 0; k < 4; k++) {
      int rr = r + dr[k], cc = c + dc[k];
      if (rr < 0 || rr > 23 || cc < 0 || cc > 31) continue;
      float nv = f[rr * 32 + cc];
      if (isfinite(nv) && nv > -40 && nv < 450) { sum += nv; n++; }
    }
    f[i] = n ? sum / n : 25.0f;
  }
}

static void rotateInto(const float *src, float *dst) {
  for (int sy = 0; sy < 24; sy++)
    for (int sx = 0; sx < 32; sx++) {
      int dx, dy;
      switch (SENSOR_ROTATION) {
        case 90:  dx = 23 - sy; dy = sx; break;
        case 180: dx = 31 - sx; dy = 23 - sy; break;
        case 270: dx = sy; dy = 31 - sx; break;
        default:  dx = sx; dy = sy; break;
      }
      if (FLIP_X) dx = GW - 1 - dx;
      if (FLIP_Y) dy = GH - 1 - dy;
      dst[dy * GW + dx] = src[sy * 32 + sx];
    }
}

// 3x3 binomial blur [1 2 1; 2 4 2; 1 2 1]/16. Its response at the checkerboard frequency is exactly zero,
// so the chess-mode subpage pattern disappears with the least blur of any small kernel.
static void smoothChess(const float *src, float *dst) {
  for (int y = 0; y < GH; y++)
    for (int x = 0; x < GW; x++) {
      float acc = 0, wsum = 0;
      for (int dy = -1; dy <= 1; dy++) {
        int yy = y + dy; if (yy < 0 || yy >= GH) continue;
        for (int dx = -1; dx <= 1; dx++) {
          int xx = x + dx; if (xx < 0 || xx >= GW) continue;
          float w = (dx ? 1 : 2) * (dy ? 1 : 2);
          acc += src[yy * GW + xx] * w; wsum += w;
        }
      }
      dst[y * GW + x] = acc / wsum;
    }
}

static void setupGeometry() {
  bool sideways = (SENSOR_ROTATION == 90 || SENSOR_ROTATION == 270);
  GW = sideways ? 24 : 32;
  GH = sideways ? 32 : 24;
  S = min(SCR_W / GW, IMG_AREA_H / GH);
  IW = GW * S; IH = GH * S;
  X0 = (SCR_W - IW) / 2; Y0 = (IMG_AREA_H - IH) / 2;
  for (int ox = 0; ox < IW; ox++) {
    float fx = (ox + 0.5f) / S - 0.5f;
    if (fx < 0) fx = 0;
    if (fx > GW - 1) fx = GW - 1;
    int x0 = (int)fx;
    xi0[ox] = x0; xi1[ox] = min(x0 + 1, GW - 1);
    xw[ox] = (uint16_t)((fx - x0) * 256);
  }
}

// ---------- drawing ----------
static void drawImage(float l, float h) {
  float k = 255.0f / (h - l);
  tft.startWrite();
  for (int oy0 = 0; oy0 < IH; oy0 += 8) {
    int rows = min(8, IH - oy0);
    for (int r = 0; r < rows; r++) {
      int oy = oy0 + r;
      float fy = (oy + 0.5f) / S - 0.5f;
      if (fy < 0) fy = 0;
      if (fy > GH - 1) fy = GH - 1;
      int y0 = (int)fy, y1 = min(y0 + 1, GH - 1);
      float wy = fy - y0;
      const float *a = &img[y0 * GW], *b = &img[y1 * GW];
      uint16_t *out = &lineBuf[r * IW];
      for (int ox = 0; ox < IW; ox++) {
        float wx = xw[ox] * (1.0f / 256);
        float top = a[xi0[ox]] + (a[xi1[ox]] - a[xi0[ox]]) * wx;
        float bot = b[xi0[ox]] + (b[xi1[ox]] - b[xi0[ox]]) * wx;
        int idx = (int)((top + (bot - top) * wy - l) * k);
        out[ox] = lut[idx < 0 ? 0 : idx > 255 ? 255 : idx];
      }
    }
    tft.pushImage(X0, Y0 + oy0, IW, rows, lineBuf);
  }
  tft.endWrite();
}

static void cellCentre(int gx, int gy, int &px, int &py) { px = X0 + gx * S + S / 2; py = Y0 + gy * S + S / 2; }

static void drawMarker(int gx, int gy, uint16_t col, bool cross) {
  int px, py; cellCentre(gx, gy, px, py);
  tft.setViewport(X0, Y0, IW, IH, false);       // clip: markers at the edge must not spill into the margins
  if (cross) {
    tft.drawFastHLine(px - 10, py, 7, col); tft.drawFastHLine(px + 4, py, 7, col);
    tft.drawFastVLine(px, py - 10, 7, col); tft.drawFastVLine(px, py + 4, 7, col);
    tft.drawFastHLine(px - 10, py + 1, 7, TFT_BLACK); tft.drawFastHLine(px + 4, py + 1, 7, TFT_BLACK);
  } else {
    tft.drawCircle(px, py, 6, col); tft.drawCircle(px, py, 7, TFT_BLACK);
  }
  tft.resetViewport();
}

// UI layout (y from UI_Y):  colour bar | big readouts | 4 touch buttons
static const int BTN_Y = UI_Y + 62, BTN_H = 32, BTN_W = 76, BTN_GAP = 5;
static void btnRect(int i, int &x, int &y) { x = 4 + i * (BTN_W + BTN_GAP); y = BTN_Y; }

static void drawButton(int i, const char *label, bool active) {
  int x, y; btnRect(i, x, y);
  tft.fillRoundRect(x, y, BTN_W, BTN_H, 5, active ? TFT_ORANGE : 0x2945);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(active ? TFT_BLACK : TFT_WHITE);
  tft.drawString(label, x + BTN_W / 2, y + BTN_H / 2, 2);
}

static void drawUI(float l, float h, float spotT, float maxT, float minT, float fps) {
  char s[32];
  static int barPal = -1;                        // colour bar only redrawn when the palette changes
  if (barPal != paletteIdx) {
    for (int x = 0; x < 240; x++) tft.drawFastVLine(40 + x, UI_Y + 4, 10, lut[x * 255 / 239]);
    barPal = paletteIdx;
  }
  tft.fillRect(0, UI_Y + 2, 40, 16, TFT_BLACK); tft.fillRect(280, UI_Y + 2, 40, 16, TFT_BLACK);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextDatum(MR_DATUM); snprintf(s, sizeof s, "%.0f", l); tft.drawString(s, 37, UI_Y + 10, 2);
  tft.setTextDatum(ML_DATUM); snprintf(s, sizeof s, "%.0f", h); tft.drawString(s, 283, UI_Y + 10, 2);
  // readouts
  tft.fillRect(0, UI_Y + 18, SCR_W, 42, TFT_BLACK);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  snprintf(s, sizeof s, "%.1fC", spotT); tft.drawString(s, 6, UI_Y + 38, 4);
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.drawString(spotX < 0 ? "centre" : "spot", 6, UI_Y + 56, 1);
  tft.setTextDatum(MR_DATUM);
  tft.setTextColor(0xFC60, TFT_BLACK); snprintf(s, sizeof s, "max %.1f", maxT); tft.drawString(s, 314, UI_Y + 30, 2);
  tft.setTextColor(0x5DDF, TFT_BLACK); snprintf(s, sizeof s, "min %.1f", minT); tft.drawString(s, 314, UI_Y + 48, 2);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
  if (battPct >= 0) snprintf(s, sizeof s, "%s%d%%  %.1ffps", charging ? "+" : "", battPct, fps);
  else snprintf(s, sizeof s, "USB  %.1ffps", fps);
  tft.drawString(s, 200, UI_Y + 30, 1);
  tft.setTextColor(smoothOn ? TFT_GREEN : TFT_DARKGREY, TFT_BLACK);
  tft.drawString(smoothOn ? "SMOOTH" : "RAW", 200, UI_Y + 56, 1);
  if (frozen) { tft.setTextColor(TFT_CYAN, TFT_BLACK); tft.drawString("FROZEN", 200, UI_Y + 44, 2); }
}

static void drawButtons() {
  drawButton(0, rangeLocked ? "LOCKED" : "AUTO", rangeLocked);
  drawButton(1, paletteName[paletteIdx], false);
  drawButton(2, frozen ? "LIVE" : "FREEZE", frozen);
  drawButton(3, "CENTRE", false);
}

// ---------- touch ----------
static void calibrateTouch() {
  tft.fillScreen(TFT_BLACK);
  tft.setTextDatum(MC_DATUM); tft.setTextColor(TFT_WHITE);
  tft.drawString("Touch the arrow corners", SCR_W / 2, SCR_H / 2 - 20, 2);
  tft.drawString("(use a stylus / fingernail)", SCR_W / 2, SCR_H / 2 + 4, 2);
  tft.calibrateTouch(touchCal, TFT_MAGENTA, TFT_BLACK, 15);
  prefs.putBytes("cal", touchCal, sizeof touchCal);
  tft.fillScreen(TFT_BLACK);
}

static void handleTouch() {
  static uint32_t lastTouch = 0;
  static bool wasDown = false;
  uint16_t tx, ty;
  bool down = tft.getTouch(&tx, &ty, 500);
  if (!down) { wasDown = false; return; }
  if (wasDown || millis() - lastTouch < 200) return;
  wasDown = true; lastTouch = millis();

  if (ty < IMG_AREA_H) {                                   // tap on image = move spot meter
    int gx = ((int)tx - X0) / S, gy = ((int)ty - Y0) / S;
    if (gx >= 0 && gx < GW && gy >= 0 && gy < GH) { spotX = gx; spotY = gy; }
    return;
  }
  if (ty >= UI_Y + 18 && ty < BTN_Y) { smoothOn = !smoothOn; return; }   // tap readouts = smooth on/off
  for (int i = 0; i < 4; i++) {
    int x, y; btnRect(i, x, y);
    if (tx >= x && tx < x + BTN_W && ty >= y && ty < y + BTN_H) {
      if (i == 0) rangeLocked = !rangeLocked;
      if (i == 1) { paletteIdx = (paletteIdx + 1) % 3; buildPalette(paletteIdx); }
      if (i == 2) frozen = !frozen;
      if (i == 3) { spotX = spotY = -1; }
      drawButtons();
    }
  }
}

static void fatal(const char *a, const char *b) {
  tft.fillScreen(TFT_BLACK);
  tft.setTextDatum(MC_DATUM); tft.setTextColor(TFT_RED);
  tft.drawString(a, SCR_W / 2, SCR_H / 2 - 12, 4);
  tft.setTextColor(TFT_WHITE); tft.drawString(b, SCR_W / 2, SCR_H / 2 + 16, 2);
  Serial.printf("FATAL: %s - %s\n", a, b);
  for (;;) delay(1000);
}

static bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

// =================================================================
void setup() {
  Serial.begin(115200);
  pinMode(PIN_BTN, INPUT);                       // T-Beam has an external pull-up on IO38

  // --- power management first: turn off LoRa (ALDO2) and GPS (ALDO3) rails ---
  Wire.begin(PIN_SDA, PIN_SCL, I2C_HZ);
  bool pmuOk = pmu.begin(Wire, AXP2101_SLAVE_ADDRESS, PIN_SDA, PIN_SCL);
  if (pmuOk) {
    pmu.disableALDO2();       // LoRa radio: never powered without an antenna
    pmu.disableALDO3();       // GPS: saves ~25-30 mA
    pmu.enableBattDetection();
    pmu.enableBattVoltageMeasure();
    pmu.enableVbusVoltageMeasure();
    pmu.setChargerConstantCurr(XPOWERS_AXP2101_CHG_CUR_500MA);
    pmu.setChargeTargetVoltage(XPOWERS_AXP2101_CHG_VOL_4V2);
    pmu.setPowerKeyPressOffTime(XPOWERS_POWEROFF_4S);   // hold PWR 4 s to switch off
  }
  Wire.setClock(I2C_HZ);
  delay(50);

  // --- display ---
  tft.init();
  tft.setRotation(0);                            // portrait, J2 header at the bottom
  tft.setSwapBytes(true);
  tft.fillScreen(TFT_BLACK);
  tft.setTextDatum(MC_DATUM); tft.setTextColor(TFT_WHITE);
  tft.drawString("Thermal Wand", SCR_W / 2, SCR_H / 2 - 10, 4);
  tft.drawString(pmuOk ? "PMU ok" : "PMU not found (USB power?)", SCR_W / 2, SCR_H / 2 + 20, 2);

  // --- touch calibration (stored in flash; hold IO38 at power-on to redo) ---
  prefs.begin("wand", false);
  bool haveCal = prefs.getBytes("cal", touchCal, sizeof touchCal) == sizeof touchCal;
  if (!haveCal || digitalRead(PIN_BTN) == LOW) calibrateTouch();
  tft.setTouch(touchCal);

  // --- MLX90640 ---
  if (!i2cPresent(MLX90640_I2CADDR_DEFAULT)) {
    // fail-safe: if the sensor's 3.3 V pin turned out to be on a switched rail, turn the rails back on
    if (pmuOk) { pmu.enableALDO2(); pmu.enableALDO3(); delay(100); }
    if (!i2cPresent(MLX90640_I2CADDR_DEFAULT))
      fatal("MLX90640 not found", "check SDA=21 SCL=22, 3.3V, GND");
    Serial.println("WARNING: MLX only appeared after re-enabling ALDO2/3 - it is on a switched rail");
  }
  if (!mlx.begin(MLX90640_I2CADDR_DEFAULT, &Wire)) fatal("MLX90640 init failed", "EEPROM read error");
  mlx.setMode(MLX90640_CHESS);
  mlx.setResolution(MLX90640_ADC_18BIT);
  mlx.setRefreshRate(MLX_RATE);
  Wire.setClock(I2C_HZ);                         // libraries may reset it

  setupGeometry();
  buildPalette(paletteIdx);
  tft.fillScreen(TFT_BLACK);
  drawButtons();

  frameMux = xSemaphoreCreateMutex();
  i2cMux = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(sensorTask, "mlx", 6144, nullptr, 2, nullptr, 0);
  Serial.printf("grid %dx%d scale %d image %dx%d at %d,%d\n", GW, GH, S, IW, IH, X0, Y0);
}

void loop() {
  static uint32_t shownSeq = 0, fpsT0 = millis(), fpsN = 0;
  static float fps = 0;
  static float raw[768];
  static bool btnPrev = HIGH;

  // IO38 side button: freeze toggle
  bool b = digitalRead(PIN_BTN);
  if (btnPrev == HIGH && b == LOW) { frozen = !frozen; drawButtons(); delay(30); }
  btnPrev = b;

  handleTouch();

  if (latest < 0 || frameSeq == shownSeq) { delay(5); return; }
  xSemaphoreTake(frameMux, portMAX_DELAY);
  memcpy(raw, frameBuf[latest], sizeof raw);
  shownSeq = frameSeq;
  xSemaphoreGive(frameMux);

  fixBadPixels(raw);
  rotateInto(raw, imgRaw);
  if (smoothOn) smoothChess(imgRaw, img); else memcpy(img, imgRaw, sizeof(float) * GW * GH);

  float fmin = 1e9, fmax = -1e9; int imax = 0, imin = 0;
  for (int i = 0; i < GW * GH; i++) {          // readings come from the UNsmoothed data so small hot spots keep their true peak
    if (imgRaw[i] > fmax) { fmax = imgRaw[i]; imax = i; }
    if (imgRaw[i] < fmin) { fmin = imgRaw[i]; imin = i; }
  }
  float dmin = 1e9, dmax = -1e9;
  for (int i = 0; i < GW * GH; i++) { dmin = min(dmin, img[i]); dmax = max(dmax, img[i]); }
  if (!rangeLocked) {                            // smoothed auto range, avoids flicker
    float tl = dmin, th = dmax;
    if (th - tl < MIN_SPAN_C) { float m = (th + tl) / 2; tl = m - MIN_SPAN_C / 2; th = m + MIN_SPAN_C / 2; }
    lo += (tl - lo) * 0.35f; hi += (th - hi) * 0.35f;
  }

  int sx = spotX < 0 ? GW / 2 : spotX, sy = spotY < 0 ? GH / 2 : spotY;
  float spotT;
  if (spotX < 0) {                               // centre: average the 2x2 cells around the true centre
    spotT = (imgRaw[(sy - 1) * GW + sx - 1] + imgRaw[(sy - 1) * GW + sx] + imgRaw[sy * GW + sx - 1] + imgRaw[sy * GW + sx]) / 4;
  } else spotT = imgRaw[sy * GW + sx];

  drawImage(lo, hi);
  drawMarker(imax % GW, imax / GW, TFT_WHITE, false);
  if (spotX < 0) {
    int px = X0 + IW / 2, py = Y0 + IH / 2;
    tft.drawFastHLine(px - 12, py, 24, TFT_WHITE); tft.drawFastVLine(px, py - 12, 24, TFT_WHITE);
    tft.drawCircle(px, py, 4, TFT_BLACK);
  } else drawMarker(sx, sy, TFT_GREEN, true);

  fpsN++;
  if (millis() - fpsT0 > 2000) { fps = fpsN * 1000.0f / (millis() - fpsT0); fpsN = 0; fpsT0 = millis(); }
  static uint32_t lastUi = 0;                    // text readouts 4x/s: readable, and saves SPI time for the image
  if (millis() - lastUi > 250) { lastUi = millis(); drawUI(lo, hi, spotT, fmax, fmin, fps); }
}
