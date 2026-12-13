/*
  DSO152 real-time spectrogram.

  Turns a Fnirsi DSO152 pocket scope into a scrolling audio spectrogram.
  Feed a mic preamp (e.g. a MAX9814 module) into the BNC input. The ADC
  samples at 288 kHz and a decimating filter brings that down to 18 kHz, so
  noise above 9 kHz is filtered out rather than aliased into the picture.

  Display (portrait): frequency runs left to right, either linear (0 ..
  fs/2) or log (equal width per octave, 62.5 Hz .. fs/2). The newest
  row is added at the bottom and the picture scrolls upwards (set
  kNewestAtBottom to false for the opposite). The panel's hardware scroll
  means each frame only writes one 240-pixel row.

  Buttons:
    UP / DOWN    input range (analog gain); status shows full-scale Vpp
    LEFT / RIGHT display top level -/+ 5 dB
    MODE         frequency axis: linear / log
    MODE (hold)  pre-emphasis on / off (+6 dB/octave tilt, "PE" in status)
    OK           display dynamic range 40 / 60 / 80 dB
    AUTO         hop size (scroll speed) 128 / 256 / 512 samples
    AUTO (hold)  window length 512 / 1024 samples (32 / 64 ms)
    RUN          pause / run
    POWER (hold) power off

  Build: STM32duino core, board "Generic STM32F1 series", part number
  "Generic F103R8Tx". Needs the Adafruit GFX library. See README.md.
*/

#include "dso152_board.h"
#include "dso152tft.h"
#include "spectro_dsp.h"
#include "audio_adc.h"

// ---- settings ----
// Hz after decimation; shows 0 .. 9 kHz. The ADC runs 16x faster (see
// audio_adc.h for why).
constexpr uint32_t kSampleRate = 18000;
constexpr int kWidth = 240;
constexpr int kHeaderH = 32;             // fixed (non-scrolling) rows at the top
constexpr int kScreenH = 320;
constexpr bool kNewestAtBottom = true;   // false: newest at top, scrolls down
constexpr bool kAcCoupled = true;        // input coupling (no longer on a button)
constexpr float kLogLoHz = 62.5f;        // log axis: 62.5 Hz .. Nyquist (7.2 octaves at 18 kHz)

static const uint16_t kHops[] = {128, 256, 512};
static const int kDbRanges[] = {40, 60, 80};

static int range = 0;     // most sensitive, "10mV/div": about 0.10 Vpp full scale
static bool logFreq = true;   // frequency axis: false = linear, true = log
static bool preEmph = false;  // +6 dB/octave tilt before the FFT
static int topDb = -50;   // dBFS at the top of the colour scale
static int dbRangeIdx = 1;
static int hopIdx = 0;    // index into kHops: 128 samples
static int log2n = 10;    // window / FFT length: 9 -> 512, 10 -> 1024 samples
static bool paused = false;

// ---- state ----
static DSO152TFT tft;
static board::Buttons buttons;
static audio::Framer framer;
static uint32_t sampleRate;

static int16_t samples[spectro::kMaxN];
static int32_t re[spectro::kMaxBins], im[spectro::kMaxBins];
static uint16_t row[kWidth];
static spectro::PixelMap pixelMap[kWidth];
static int scrollLine = kHeaderH;

static uint32_t busyUs = 0, frames = 0, statsStart = 0, isrStart = 0;
static int loadPct = 0, fps = 0;
static bool statusDirty = true;

static void text(int x, int y, const char* s, uint16_t fg = ST77XX_WHITE) {
  tft.setCursor(x, y);
  tft.setTextColor(fg, ST77XX_BLACK);
  tft.print(s);
}

// Centre a short label over pixel x, kept on screen.
static void axisLabel(int x, const char* s) {
  int left = x - (int)strlen(s) * 3;
  const int maxLeft = kWidth - (int)strlen(s) * 6;
  if (left < 0) left = 0;
  if (left > maxLeft) left = maxLeft;
  text(left, kHeaderH - 12, s, 0xC618);
}

static void drawAxis() {
  tft.fillRect(0, kHeaderH - 12, kWidth, 12, ST77XX_BLACK);
  tft.drawFastHLine(0, kHeaderH - 1, kWidth, 0x4208);
  const uint32_t nyquist = sampleRate / 2;
  char s[6];
  if (!logFreq) {
    for (uint32_t f = 1000; f < nyquist; f += 1000) {
      const int x = (int)(f * kWidth / nyquist);
      tft.drawFastVLine(x, kHeaderH - 4, 3, ST77XX_WHITE);
      snprintf(s, sizeof(s), "%luk", (unsigned long)(f / 1000));
      axisLabel(x, s);
    }
    return;
  }
  // Log axis: a tick at 1..9 x each power of ten; labels at 1, 2 and 5.
  const float hzPerBin = (float)sampleRate / (1 << log2n);
  const float loBin = kLogLoHz / hzPerBin, hiBin = (float)(1 << (log2n - 1));
  for (uint32_t decade = 10; decade < nyquist; decade *= 10) {
    for (uint32_t m = 1; m <= 9; m++) {
      const uint32_t f = m * decade;
      const float bin = f / hzPerBin;
      if (bin < loBin || f >= nyquist) continue;
      const int x = spectro::logAxisX(bin, kWidth, loBin, hiBin);
      const bool major = m == 1 || m == 2 || m == 5;
      tft.drawFastVLine(x, kHeaderH - (major ? 4 : 2), major ? 3 : 1, ST77XX_WHITE);
      if (major) {
        if (f >= 1000) snprintf(s, sizeof(s), "%luk", (unsigned long)(f / 1000));
        else snprintf(s, sizeof(s), "%lu", (unsigned long)f);
        axisLabel(x, s);
      }
    }
  }
}

// Rebuild the pixel-to-bin map for the current axis and FFT size.
static void buildPixelMap() {
  const int bins = 1 << (log2n - 1);
  if (logFreq) {
    const float loBin = kLogLoHz * (1 << log2n) / sampleRate;
    spectro::buildLogMap(pixelMap, kWidth, loBin, (float)bins, bins);
  } else {
    spectro::buildLinearMap(pixelMap, kWidth, bins);
  }
}

static void clearSpectrogram();

// Change axis or window length: new map, axis labels, and a fresh picture
// (old rows used the other mapping).
static void displayChanged() {
  buildPixelMap();
  drawAxis();
  clearSpectrogram();
  framer.reset();
  statusDirty = true;
}

static void drawStatus() {
  char s[48];
  const uint32_t cv = (board::fullScaleMvPP(range) + 5) / 10;  // centivolts, rounded
  snprintf(s, sizeof(s), "In %lu.%02luVpp %s%s top%+ddB rng%ddB   ", (unsigned long)(cv / 100),
           (unsigned long)(cv % 100), logFreq ? "LOG" : "LIN", preEmph ? " PE" : "   ", topDb,
           kDbRanges[dbRangeIdx]);
  text(0, 1, s);
  const uint16_t hop = kHops[hopIdx];
  snprintf(s, sizeof(s), "N%d hop%u %3dfps cpu%2d%% drop%lu %s      ", 1 << log2n, hop, fps, loadPct,
           (unsigned long)framer.dropped(), paused ? "PAUSED" : "");
  text(0, 11, s, paused ? ST77XX_YELLOW : 0xC618);
  statusDirty = false;
}

static void clearSpectrogram() {
  tft.fillRect(0, kHeaderH, kWidth, kScreenH - kHeaderH, kColormap[0]);
  scrollLine = kHeaderH;
  tft.setScrollStart(scrollLine);
}

static void handleButtons() {
  using namespace board;
  buttons.poll();
  if (buttons.pressed(UP) && range > 0) range--, frontEndSet(range, kAcCoupled), statusDirty = true;
  if (buttons.pressed(DOWN) && range < kNumRanges - 1) range++, frontEndSet(range, kAcCoupled), statusDirty = true;
  if (buttons.pressed(LEFT) && topDb > -60) topDb -= 5, statusDirty = true;
  if (buttons.pressed(RIGHT) && topDb < 20) topDb += 5, statusDirty = true;
  if (buttons.shortPress(MODE)) logFreq = !logFreq, displayChanged();
  if (buttons.longPress(MODE)) preEmph = !preEmph, statusDirty = true;
  if (buttons.pressed(OK)) dbRangeIdx = (dbRangeIdx + 1) % 3, statusDirty = true;
  if (buttons.shortPress(AUTO)) hopIdx = (hopIdx + 1) % 3, statusDirty = true;
  if (buttons.longPress(AUTO)) log2n = log2n == 9 ? 10 : 9, displayChanged();
  if (buttons.pressed(RUN)) {
    paused = !paused;
    if (!paused) framer.reset();
    statusDirty = true;
  }
  if (buttons.longPress(POWER)) {
    TIM3->CR1 = 0;
    NVIC_DisableIRQ(DMA1_Channel1_IRQn);
    digitalWrite(LCD_BACKLIGHT, HIGH);  // backlight off
    tft.fillRect(0, 0, kWidth, kScreenH, ST77XX_BLACK);
    GPIOA->BRR = 1u << 0;  // mic supply (PA0) off
    powerOff();  // board turns off once the button is released
    while (true) {}
  }
}

void setup() {
  board::powerHold();  // first: keep power on after the button is released
  buttons.begin();
  board::frontEndBegin();
  board::frontEndSet(range, kAcCoupled);

  tft.begin();
  tft.setTextWrap(false);
  tft.setTextSize(1);
  tft.setScrollArea(kHeaderH, kScreenH - kHeaderH);
  clearSpectrogram();

  audio::begin();
  sampleRate = audio::start(kSampleRate);
  buildPixelMap();
  drawAxis();
  framer.reset();
  statsStart = millis();
}

void loop() {
  handleButtons();

  if (framer.next(samples, kHops[hopIdx], 1 << log2n) && !paused) {
    const uint32_t t0 = micros();
    spectro::spectrum(samples, log2n, re, im, preEmph);
    spectro::renderRow(re, im, row, pixelMap, kWidth, topDb, kDbRanges[dbRangeIdx], log2n);
    // The scrolling area shows memory rows from the scroll start onwards,
    // wrapping. Newest at the top: write the row just above the previous one
    // and start the display there. Newest at the bottom: write just below
    // the previous one and start the display on the row after it (the oldest).
    auto next = [](int l) { return l == kScreenH - 1 ? kHeaderH : l + 1; };
    auto prev = [](int l) { return l == kHeaderH ? kScreenH - 1 : l - 1; };
    scrollLine = kNewestAtBottom ? next(scrollLine) : prev(scrollLine);
    tft.pushRow(0, scrollLine, row, kWidth);
    tft.setScrollStart(kNewestAtBottom ? next(scrollLine) : scrollLine);
    busyUs += micros() - t0;
    frames++;
  }

  const uint32_t now = millis();
  if (now - statsStart >= 1000) {
    const uint32_t elapsed = now - statsStart;
    // Frame work plus the decimating filter in the DMA interrupt (which also
    // lands partly inside busyUs, so this slightly over-reads).
    const uint32_t isr = audio::isrCycles;
    const uint32_t isrUs = (isr - isrStart) / (SystemCoreClock / 1000000);
    isrStart = isr;
    loadPct = (int)((busyUs + isrUs) / (elapsed * 10));
    fps = (int)(frames * 1000 / elapsed);
    busyUs = frames = 0;
    statsStart = now;
    statusDirty = true;
  }
  if (statusDirty) drawStatus();
}
