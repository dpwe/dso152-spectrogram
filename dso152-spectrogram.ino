/*
  DSO152 real-time spectrogram.

  Turns a Fnirsi DSO152 pocket scope into a scrolling audio spectrogram.
  Feed a mic preamp (e.g. a MAX9814 module) into the BNC input.

  Display (portrait): frequency runs left to right (0 .. fs/2). The newest
  row is added at the bottom and the picture scrolls upwards (set
  kNewestAtBottom to false for the opposite). The panel's hardware scroll
  means each frame only writes one 240-pixel row.

  Buttons:
    UP / DOWN    input range (analog gain); status shows full-scale Vpp
    LEFT / RIGHT display top level -/+ 5 dB
    MODE         display dynamic range 40 / 60 / 80 dB
    OK           AC / DC coupling
    AUTO         hop size (scroll speed) 128 / 256 / 512 samples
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
constexpr uint32_t kSampleRate = 16000;  // Hz; shows 0 .. 8 kHz
constexpr int kWidth = 240;
constexpr int kHeaderH = 32;             // fixed (non-scrolling) rows at the top
constexpr int kScreenH = 320;
constexpr bool kNewestAtBottom = true;   // false: newest at top, scrolls down

static const uint16_t kHops[] = {128, 256, 512};
static const int kDbRanges[] = {40, 60, 80};

static int range = 0;     // most sensitive, "10mV/div": about 0.10 Vpp full scale
static bool acCoupled = true;
static int topDb = -50;   // dBFS at the top of the colour scale
static int dbRangeIdx = 1;
static int hopIdx = 1;
static bool paused = false;

// ---- state ----
static DSO152TFT tft;
static board::Buttons buttons;
static audio::Framer framer;
static uint32_t sampleRate;

static uint16_t samples[spectro::kN];
static int32_t re[spectro::kN], im[spectro::kN];
static uint16_t row[kWidth];
static int scrollLine = kHeaderH;

static uint32_t busyUs = 0, frames = 0, statsStart = 0;
static int loadPct = 0, fps = 0;
static bool statusDirty = true;

static void text(int x, int y, const char* s, uint16_t fg = ST77XX_WHITE) {
  tft.setCursor(x, y);
  tft.setTextColor(fg, ST77XX_BLACK);
  tft.print(s);
}

static void drawAxis() {
  const int y = kHeaderH - 12;
  tft.fillRect(0, y, kWidth, 12, ST77XX_BLACK);
  tft.drawFastHLine(0, kHeaderH - 1, kWidth, 0x4208);
  const uint32_t nyquist = sampleRate / 2;
  for (uint32_t f = 1000; f < nyquist; f += 1000) {
    const int x = (int)(f * kWidth / nyquist);
    tft.drawFastVLine(x, kHeaderH - 4, 3, ST77XX_WHITE);
    char s[6];
    snprintf(s, sizeof(s), "%luk", (unsigned long)(f / 1000));
    text(x - (f >= 10000 ? 9 : 6), y, s, 0xC618);
  }
}

static void drawStatus() {
  char s[48];
  const uint32_t cv = (board::fullScaleMvPP(range) + 5) / 10;  // centivolts, rounded
  snprintf(s, sizeof(s), "In %lu.%02luVpp %s  top%+ddB  rng%ddB   ", (unsigned long)(cv / 100),
           (unsigned long)(cv % 100), acCoupled ? "AC" : "DC", topDb, kDbRanges[dbRangeIdx]);
  text(0, 1, s);
  const uint16_t hop = kHops[hopIdx];
  snprintf(s, sizeof(s), "hop%u %2dfps cpu%2d%% drop%lu %s      ", hop, fps, loadPct,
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
  if (buttons.pressed(UP) && range > 0) range--, frontEndSet(range, acCoupled), statusDirty = true;
  if (buttons.pressed(DOWN) && range < kNumRanges - 1) range++, frontEndSet(range, acCoupled), statusDirty = true;
  if (buttons.pressed(LEFT) && topDb > -60) topDb -= 5, statusDirty = true;
  if (buttons.pressed(RIGHT) && topDb < 20) topDb += 5, statusDirty = true;
  if (buttons.pressed(MODE)) dbRangeIdx = (dbRangeIdx + 1) % 3, statusDirty = true;
  if (buttons.pressed(OK)) acCoupled = !acCoupled, frontEndSet(range, acCoupled), statusDirty = true;
  if (buttons.pressed(AUTO)) hopIdx = (hopIdx + 1) % 3, statusDirty = true;
  if (buttons.pressed(RUN)) {
    paused = !paused;
    if (!paused) framer.reset();
    statusDirty = true;
  }
  if (buttons.longPress(POWER)) {
    TIM3->CR1 = 0;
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
  board::frontEndSet(range, acCoupled);

  tft.begin();
  tft.setTextWrap(false);
  tft.setTextSize(1);
  tft.setScrollArea(kHeaderH, kScreenH - kHeaderH);
  clearSpectrogram();

  audio::begin();
  sampleRate = audio::start(kSampleRate);
  drawAxis();
  framer.reset();
  statsStart = millis();
}

void loop() {
  handleButtons();

  if (framer.next(samples, kHops[hopIdx]) && !paused) {
    const uint32_t t0 = micros();
    spectro::loadFrame(samples, re, im);
    spectro::fft(re, im);
    spectro::renderRow(re, im, row, kWidth, spectro::kBins, topDb, kDbRanges[dbRangeIdx]);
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
    loadPct = (int)(busyUs / (elapsed * 10));
    fps = (int)(frames * 1000 / elapsed);
    busyUs = frames = 0;
    statsStart = now;
    statusDirty = true;
  }
  if (statusDirty) drawStatus();
}
