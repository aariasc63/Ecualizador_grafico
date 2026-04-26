#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <math.h>
#include <arduinoFFT.h>

/* =========================================================
   VU / EQ 10 Bandas (FFT) - SOLO (SIN ENCODER)
   - Parametros FIJOS
   - Barras LED (lineas), 3 colores
   - 10 bandas por bins (siempre validas)
   - LEDs apagados en gris (siempre visibles)
   - Auto-centrado DC + detector RMS (IDLE)
   - Peak LED (pico) que cae LED por LED (vúmetro profesional)
   STM32F103 + ST7735 160x128 (rot=1)
   PA0 = Audio con bias a 1.65V (recomendado)
   ========================================================= */

/* ================= TFT ================= */
#define TFT_CS   PA4
#define TFT_DC   PB0
#define TFT_RST  PB1

#define WIDTH   160
#define HEIGHT  128
#define UI_H    16

Adafruit_ST7735 tft(TFT_CS, TFT_DC, TFT_RST);

/* ================= ADC ================= */
#define ADC_PIN PA0

/* ================= PARÁMETROS FIJOS ================= */
static const uint16_t FIX_FS_HZ     = 30000;  // Frecuencia de muestreo
static const uint8_t  FIX_GAIN_X10  = 15;     // 2.0x (20 = 2.0)
static const uint8_t  FIX_DECAY     = 20;     // 0..100 (alto = cae mas lento)

/* ================= FFT ================= */
#define VU_SAMPLES 128
double vReal[VU_SAMPLES];
double vImag[VU_SAMPLES];

/* ================= LED barras ================= */
static const int LED_STEP  = 3;      // separacion vertical entre LEDs
static const int LED_THICK = 2;      // grosor del LED
static const uint16_t OFF_COLOR  = 0x18E3;    // gris oscuro LED apagado
static const uint16_t PEAK_COLOR = ST77XX_WHITE; // color del LED pico

/* ================= Estado ================= */
float bandLevel[10] = {0};  // 0..1 suavizado
int   lastSegOn[10] = {0};  // 0..NSEG

uint8_t bandBinStart[10];
uint8_t bandBinEnd[10];

unsigned long lastFrame = 0;

/* ================= Peak Hold (pico) =================
   - PEAK_HOLD_FRAMES: cuantos frames se queda el pico fijo antes de empezar a caer
   - PEAK_FALL_EVERY: cae 1 LED cada N frames (25 FPS -> 2 frames ~ 80 ms)
*/
static const uint8_t PEAK_HOLD_FRAMES = 12;
static const uint8_t PEAK_FALL_EVERY  = 2;

int peakSeg[10] = {0};            // segmento del pico (0..NSEG)
uint8_t peakHoldCnt[10] = {0};    // hold
uint8_t peakFallCnt[10] = {0};    // temporizador de caída

/* ================= Detector de silencio (RMS) ================= */
static const float RMS_TH_LOW  = 5.0f;
static const float RMS_TH_HIGH = 7.0f;

bool idleMode = false;
uint8_t idleLowCount = 0;
uint8_t idleHighCount = 0;
static const uint8_t IDLE_CONFIRM_FRAMES = 3;

/* ================= UI (sin parpadeo) ================= */
static const int UI_BG_Y = HEIGHT - UI_H;
static const int UI_ST_X = WIDTH - 34;
static const int UI_ST_Y = HEIGHT - 15;
static const int UI_ST_W = 34;
static const int UI_ST_H = 10;

bool uiDrawn = false;
bool uiLastIdle = false;

/* ================= Geometría barras ================= */
static inline void getBarGeom(int band, int &x, int &barW, int &innerY, int &innerH, int &yBottom) {
  const int frameX = 4;
  const int frameY = 26;
  const int frameW = WIDTH - 8;
  const int frameH = (HEIGHT - UI_H) - 30;

  const int innerX = frameX + 2;
  innerY = frameY + 2;
  const int innerW = frameW - 4;
  innerH = frameH - 4;

  const int gap = 2;
  barW = (innerW - gap * 9) / 10;
  x = innerX + band * (barW + gap);

  yBottom = innerY + innerH - 1;
}

static inline uint16_t colorForSeg(int segIndex1Based, int nSeg) {
  float p = (nSeg > 0) ? ((float)segIndex1Based / (float)nSeg) : 0.0f;
  if (p <= 0.60f) return ST77XX_GREEN;
  if (p <= 0.85f) return ST77XX_YELLOW;
  return ST77XX_RED;
}

/* =========================================================
   Bandas log alineadas a bins (>=1 bin por banda)
   ========================================================= */
void buildBandsFromBins() {
  const int binMax = (VU_SAMPLES / 2) - 1;  // 63 si N=128
  const double fs = (double)FIX_FS_HZ;
  const double fMin = fs / (double)VU_SAMPLES;     // bin1
  const double fMax = 0.95 * (fs / 2.0);           // cerca Nyquist
  const double ratio = pow(fMax / fMin, 1.0 / 10.0);

  uint8_t edges[11];
  edges[0] = 1;

  for (int i = 1; i < 10; i++) {
    double f = fMin * pow(ratio, (double)i);
    int bin = (int)lround((f * (double)VU_SAMPLES) / fs);
    if (bin < 1) bin = 1;
    if (bin > binMax) bin = binMax;
    edges[i] = (uint8_t)bin;
  }
  edges[10] = (uint8_t)(binMax + 1);

  for (int i = 1; i < 10; i++) {
    if (edges[i] <= edges[i - 1]) edges[i] = edges[i - 1] + 1;
    if (edges[i] > binMax) edges[i] = binMax;
  }
  edges[10] = (uint8_t)(binMax + 1);

  for (int b = 0; b < 10; b++) {
    int s = edges[b];
    int e = edges[b + 1] - 1;
    if (s < 1) s = 1;
    if (e > binMax) e = binMax;
    if (e < s) e = s;
    bandBinStart[b] = (uint8_t)s;
    bandBinEnd[b]   = (uint8_t)e;
  }
}

/* ================= Fondo LEDs apagados ================= */
void drawAllOffLEDs() {
  int tmpX, tmpW, innerY, innerH, yBottom;
  getBarGeom(0, tmpX, tmpW, innerY, innerH, yBottom);

  int nSeg = innerH / LED_STEP;
  if (nSeg < 1) nSeg = 1;

  for (int b = 0; b < 10; b++) {
    int x, barW, iY, iH, yB;
    getBarGeom(b, x, barW, iY, iH, yB);

    for (int s = 1; s <= nSeg; s++) {
      int y = yB - (s - 1) * LED_STEP;
      for (int th = 0; th < LED_THICK; th++) {
        int yy = y - th;
        if (yy < iY) continue;
        if (yy > yB) continue;
        tft.drawFastHLine(x, yy, barW, OFF_COLOR);
      }
    }
  }
}

void resetBarsAndPeaks() {
  for (int i = 0; i < 10; i++) {
    bandLevel[i] = 0.0f;
    lastSegOn[i] = 0;
    peakSeg[i] = 0;
    peakHoldCnt[i] = 0;
    peakFallCnt[i] = 0;
  }
}

/* ================= Segmentos barra ================= */
void drawSegmentColor(int band, int segIndex1Based, uint16_t color) {
  int x, barW, innerY, innerH, yBottom;
  getBarGeom(band, x, barW, innerY, innerH, yBottom);

  int nSeg = innerH / LED_STEP;
  if (nSeg < 1) nSeg = 1;
  if (segIndex1Based < 1 || segIndex1Based > nSeg) return;

  int y = yBottom - (segIndex1Based - 1) * LED_STEP;

  for (int th = 0; th < LED_THICK; th++) {
    int yy = y - th;
    if (yy < innerY) continue;
    if (yy > yBottom) continue;
    tft.drawFastHLine(x, yy, barW, color);
  }
}

void setBarSegment(int band, int segIndex1Based, bool on) {
  int tmpX, tmpW, innerY, innerH, yBottom;
  getBarGeom(band, tmpX, tmpW, innerY, innerH, yBottom);
  int nSeg = innerH / LED_STEP;
  if (nSeg < 1) nSeg = 1;

  if (segIndex1Based < 1 || segIndex1Based > nSeg) return;

  if (on) drawSegmentColor(band, segIndex1Based, colorForSeg(segIndex1Based, nSeg));
  else    drawSegmentColor(band, segIndex1Based, OFF_COLOR);
}

void drawDeltaBar(int band, int newSeg, int oldSeg) {
  int tmpX, tmpW, innerY, innerH, yBottom;
  getBarGeom(band, tmpX, tmpW, innerY, innerH, yBottom);
  int nSeg = innerH / LED_STEP;
  if (nSeg < 1) nSeg = 1;

  newSeg = constrain(newSeg, 0, nSeg);
  oldSeg = constrain(oldSeg, 0, nSeg);
  if (newSeg == oldSeg) return;

  if (newSeg > oldSeg) {
    for (int s = oldSeg + 1; s <= newSeg; s++) setBarSegment(band, s, true);
  } else {
    for (int s = newSeg + 1; s <= oldSeg; s++) setBarSegment(band, s, false);
  }
}

/* ================= Peak LED (pico) =================
   - Se dibuja por encima de la barra.
   - Si el pico se mueve, se "repara" el LED anterior con el color correcto
     (color de barra si está dentro, o gris si está fuera).
*/
void repairSegmentUnderPeak(int band, int segIndex1Based, int currentBarSeg) {
  if (segIndex1Based <= 0) return;
  if (segIndex1Based <= currentBarSeg) setBarSegment(band, segIndex1Based, true);
  else setBarSegment(band, segIndex1Based, false);
}

void drawPeak(int band, int segIndex1Based) {
  if (segIndex1Based <= 0) return;
  drawSegmentColor(band, segIndex1Based, PEAK_COLOR);
}

void updatePeakForBand(int band, int currentBarSeg, int nSeg) {
  int oldPeak = peakSeg[band];
  int newPeak = oldPeak;

  // Si sube la barra por encima del pico, el pico sigue inmediatamente
  if (currentBarSeg >= oldPeak) {
    newPeak = currentBarSeg;
    peakSeg[band] = newPeak;
    peakHoldCnt[band] = PEAK_HOLD_FRAMES;
    peakFallCnt[band] = 0;
  } else {
    // Barra bajó: mantener pico un rato y luego caer LED por LED
    if (peakHoldCnt[band] > 0) {
      peakHoldCnt[band]--;
    } else {
      // caída temporizada
      if (peakFallCnt[band] < PEAK_FALL_EVERY) {
        peakFallCnt[band]++;
      } else {
        peakFallCnt[band] = 0;
        if (peakSeg[band] > currentBarSeg) peakSeg[band]--; // cae 1 LED
      }
    }
  }

  newPeak = peakSeg[band];

  // Si el pico cambió, reparar el segmento viejo y dibujar el nuevo
  if (newPeak != oldPeak) {
    // reparar el anterior (si existía)
    repairSegmentUnderPeak(band, oldPeak, currentBarSeg);

    // dibujar nuevo
    drawPeak(band, newPeak);
  } else {
    // Si no cambió pero el pico está dentro de barra y repintamos segmentos,
    // aseguramos que el pico quede "encima" (sin parpadeo: solo 1 línea)
    // Esto evita que la barra lo "tape" en el mismo frame.
    if (newPeak > 0) drawPeak(band, newPeak);
  }
}

/* ================= UI ================= */
void drawUIOnce() {
  tft.fillRect(0, UI_BG_Y, WIDTH, UI_H, ST77XX_BLUE);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLUE);
  tft.setCursor(2, HEIGHT - 14);

  tft.print("FS:");
  tft.print(FIX_FS_HZ);
  tft.print(" G:");
  tft.print((float)FIX_GAIN_X10 / 10.0f, 1);
  tft.print(" D:");
  tft.print(FIX_DECAY);

  tft.fillRect(UI_ST_X, UI_ST_Y, UI_ST_W, UI_ST_H, ST77XX_BLUE);

  uiDrawn = true;
  uiLastIdle = !idleMode; // fuerza update
}



/* ================= Pantalla inicial ================= */
void initScreen() {
  tft.fillRect(0, 0, WIDTH, HEIGHT - UI_H, ST77XX_BLACK);

  tft.setTextSize(2);
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setCursor(8, 6);
  tft.print("EQ 10B");

  tft.drawRect(4, 26, WIDTH - 8, (HEIGHT - UI_H) - 30, 0x7BEF);
  tft.fillRect(6, 28, WIDTH - 12, (HEIGHT - UI_H) - 34, ST77XX_BLACK);

  buildBandsFromBins();
  resetBarsAndPeaks();
  drawAllOffLEDs();

  drawUIOnce();
  
}

/* ================= FFT + bandas ================= */
void updateEQ10() {
  // ~25 FPS
  if (millis() - lastFrame < 40) return;
  lastFrame = millis();

  const uint32_t Ts_us = (uint32_t)(1000000UL / (uint32_t)FIX_FS_HZ);

  // Captura y promedio (DC real)
  double mean = 0.0;
  for (int i = 0; i < VU_SAMPLES; i++) {
    uint32_t t0 = micros();
    int raw = analogRead(ADC_PIN);
    vReal[i] = (double)raw;
    mean += vReal[i];
    while ((micros() - t0) < Ts_us) { /* wait */ }
  }
  mean /= (double)VU_SAMPLES;

  // Remueve DC y RMS
  double sumsq = 0.0;
  for (int i = 0; i < VU_SAMPLES; i++) {
    vReal[i] = vReal[i] - mean;
    vImag[i] = 0.0;
    sumsq += vReal[i] * vReal[i];
  }
  float rms = (float)sqrt(sumsq / (double)VU_SAMPLES);

  // Debounce IDLE/RUN
  bool idleChanged = false;

  if (!idleMode) {
    if (rms < RMS_TH_LOW) {
      if (++idleLowCount >= IDLE_CONFIRM_FRAMES) {
        idleMode = true;
        idleLowCount = 0;
        idleHighCount = 0;
        idleChanged = true;
      }
    } else idleLowCount = 0;
  } else {
    if (rms > RMS_TH_HIGH) {
      if (++idleHighCount >= IDLE_CONFIRM_FRAMES) {
        idleMode = false;
        idleLowCount = 0;
        idleHighCount = 0;
        idleChanged = true;
      }
    } else idleHighCount = 0;
  }

  

  // NSEG por geometría
  int tmpX, tmpW, innerY, innerH, yBottom;
  getBarGeom(0, tmpX, tmpW, innerY, innerH, yBottom);
  int nSeg = innerH / LED_STEP;
  if (nSeg < 1) nSeg = 1;

  // IDLE: caer sin FFT (y pico también cae)
  if (idleMode) {
    const float idleFall = 0.15f;
    for (int b = 0; b < 10; b++) {
      bandLevel[b] -= idleFall;
      if (bandLevel[b] < 0.0f) bandLevel[b] = 0.0f;

      int barSeg = (int)lroundf(bandLevel[b] * (float)nSeg);
      barSeg = constrain(barSeg, 0, nSeg);

      int oldSeg = lastSegOn[b];
      if (barSeg != oldSeg) {
        drawDeltaBar(b, barSeg, oldSeg);
        lastSegOn[b] = barSeg;
      }

      // Peak cae LED por LED hacia la barra (0)
      updatePeakForBand(b, barSeg, nSeg);
    }
    return;
  }

  // FFT
  ArduinoFFT<double> FFT(vReal, vImag, VU_SAMPLES, (double)FIX_FS_HZ);
  FFT.windowing(FFTWindow::Hamming, FFTDirection::Forward);
  FFT.compute(FFTDirection::Forward);
  FFT.complexToMagnitude();

  const float gain = (float)FIX_GAIN_X10 / 10.0f;
  const float attack = 0.45f;
  const float decayHold = (float)FIX_DECAY / 100.0f;

  for (int b = 0; b < 10; b++) {
    double sum = 0.0;
    int s = bandBinStart[b];
    int e = bandBinEnd[b];
    for (int i = s; i <= e; i++) sum += vReal[i];
    double avg = sum / (double)(e - s + 1);

    float v = (float)avg * gain;

    float vnorm = 1.0f - expf(-0.015f * v);
    if (vnorm < 0.015f) vnorm = 0.0f;
    vnorm = constrain(vnorm, 0.0f, 1.0f);

    // Attack/Decay de la barra
    if (vnorm > bandLevel[b]) bandLevel[b] += attack * (vnorm - bandLevel[b]);
    else {
      float fall = (1.0f - decayHold) * 0.22f;
      bandLevel[b] -= fall;
      if (bandLevel[b] < vnorm) bandLevel[b] = vnorm;
      if (bandLevel[b] < 0.0f) bandLevel[b] = 0.0f;
    }

    int barSeg = (int)lroundf(bandLevel[b] * (float)nSeg);
    barSeg = constrain(barSeg, 0, nSeg);

    // Actualiza barra por delta
    int oldSeg = lastSegOn[b];
    if (barSeg != oldSeg) {
      drawDeltaBar(b, barSeg, oldSeg);
      lastSegOn[b] = barSeg;
    }

    // Actualiza pico (LED único) con caída LED por LED
    updatePeakForBand(b, barSeg, nSeg);
  }
}

/* ================= SETUP / LOOP ================= */
void setup() {
  SPI.begin();
  tft.initR(INITR_BLACKTAB);
  tft.setRotation(1);
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextWrap(false);

  initScreen();
}

void loop() {
  updateEQ10();
}
