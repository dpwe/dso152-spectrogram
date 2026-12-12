// DSO152 board wiring: power latch, buttons and analog front end.
//
// Pin map and range table come from Atlan4's DSO152-custom-firmware
// (https://github.com/Atlan4/DSO152-custom-firmware, Inc/hw.h and Src/afe.c),
// which took them from the schematic and the stock firmware.
//
// Front end: BNC -> AC/DC (opto across a 47 nF cap, PA3) -> 10x attenuator
// relay (PA2) -> CD4051 gain-select mux (address PA6:PA5:PA4) -> TL084 ->
// ADC on PA1. 0 V sits at about 2065 counts; about 500 counts per real
// division.
#pragma once
#include <Arduino.h>

namespace board {

// ---- power ----
// PC10 high keeps the board powered after the power button is released.
// Do this first thing in setup().
inline void powerHold() {
  RCC->APB2ENR |= RCC_APB2ENR_IOPCEN;
  GPIOC->BSRR = 1u << 10;
  GPIOC->CRH = (GPIOC->CRH & ~(0xFu << 8)) | (0x2u << 8);  // PC10 push-pull out
}
inline void powerOff() { GPIOC->BRR = 1u << 10; }

// ---- buttons (active low, internal pull-ups) ----
enum Button { UP, DOWN, LEFT, RIGHT, OK, MODE, AUTO, RUN, POWER, NUM_BUTTONS };

struct ButtonPin {
  char port;
  uint8_t pin;
};
static const ButtonPin kButtonPins[NUM_BUTTONS] = {
  {'C', 6}, {'A', 9}, {'C', 3}, {'C', 5}, {'C', 4}, {'C', 7}, {'C', 8}, {'A', 10}, {'C', 11},
};

static inline GPIO_TypeDef* port(char p) { return p == 'A' ? GPIOA : GPIOC; }

static inline void configPin(GPIO_TypeDef* g, int pin, uint32_t cfg) {
  volatile uint32_t* r = pin < 8 ? &g->CRL : &g->CRH;
  const int sh = (pin & 7) * 4;
  *r = (*r & ~(0xFu << sh)) | (cfg << sh);
}

// Debounced buttons with press and long-press events. Call poll() often.
class Buttons {
 public:
  static constexpr uint32_t kDebounceMs = 5;
  static constexpr uint32_t kLongMs = 1000;
  static constexpr uint32_t kRepeatDelayMs = 400, kRepeatMs = 120;

  void begin() {
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPCEN;
    for (const auto& b : kButtonPins) {
      configPin(port(b.port), b.pin, 0x8);  // input with pull-up/down
      port(b.port)->BSRR = 1u << b.pin;     // pull-up
    }
  }

  void poll() {
    const uint32_t now = millis();
    for (int i = 0; i < NUM_BUTTONS; i++) {
      const bool raw = !(port(kButtonPins[i].port)->IDR & (1u << kButtonPins[i].pin));
      if (raw != raw_[i]) {
        raw_[i] = raw;
        changed_[i] = now;
      }
      if (raw != down_[i] && now - changed_[i] >= kDebounceMs) {
        down_[i] = raw;
        if (!raw && !longFired_[i]) shortEv_[i] = true;  // released before the long press
        if (raw) {
          pressed_[i] = true;
          since_[i] = now;
          lastRepeat_[i] = now;
          longFired_[i] = false;
        }
      }
      if (down_[i]) {
        if (!longFired_[i] && now - since_[i] >= kLongMs) longFired_[i] = longEv_[i] = true;
        // Auto-repeat on the direction keys.
        if (i <= RIGHT && now - since_[i] >= kRepeatDelayMs && now - lastRepeat_[i] >= kRepeatMs) {
          lastRepeat_[i] = now;
          pressed_[i] = true;
        }
      }
    }
  }

  bool down(Button b) const { return down_[b]; }
  bool pressed(Button b) { return take(pressed_[b]); }   // went down (or auto-repeat)
  bool longPress(Button b) { return take(longEv_[b]); }  // held kLongMs
  bool shortPress(Button b) { return take(shortEv_[b]); }  // released before kLongMs

 private:
  static bool take(bool& f) {
    const bool v = f;
    f = false;
    return v;
  }
  bool raw_[NUM_BUTTONS] = {}, down_[NUM_BUTTONS] = {}, pressed_[NUM_BUTTONS] = {};
  bool longEv_[NUM_BUTTONS] = {}, longFired_[NUM_BUTTONS] = {}, shortEv_[NUM_BUTTONS] = {};
  uint32_t changed_[NUM_BUTTONS] = {}, since_[NUM_BUTTONS] = {}, lastRepeat_[NUM_BUTTONS] = {};
};

// ---- analog front end ----
struct Range {
  uint8_t relay;     // 10x attenuator in
  uint8_t mux;       // CD4051 channel
  uint32_t mvPerDiv; // real mV per division (stock labels are slightly off for some)
  const char* label; // what the stock firmware calls it
};
static const Range kRanges[] = {
  {0, 0, 12, "10mV"},  {0, 1, 25, "20mV"},     {0, 2, 50, "50mV"},    {0, 3, 100, "100mV"},
  {0, 4, 200, "200mV"}, {1, 0, 500, "500mV"},  {1, 1, 1000, "1V"},    {1, 2, 2500, "2V"},
  {1, 3, 5000, "5V"},   {1, 4, 10000, "10V"},  {1, 5, 20000, "20V"},
};
constexpr int kNumRanges = sizeof(kRanges) / sizeof(kRanges[0]);
constexpr int kCountsPerDiv = 500;
constexpr int kGndMux = 6;  // CD4051 channel tied to ground

// Level on PA3 that selects DC coupling. Atlan4's code is unsure of the
// polarity: if AC and DC come out swapped (a DC offset at the input shifts
// the whole trace in "AC"), change this to 0.
constexpr int kDcLevel = 1;

// Full-scale (ADC rail to rail) input in mV peak-to-peak for a range.
inline uint32_t fullScaleMvPP(int range) {
  return (uint32_t)kRanges[range].mvPerDiv * 4096 / kCountsPerDiv;
}

inline void frontEndBegin() {
  RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;
  for (int pin = 2; pin <= 6; pin++) configPin(GPIOA, pin, 0x2);  // PA2..PA6 push-pull out
  // PA0 drives the external calibration terminal. Hold it high so it can
  // power a mic module (3.3 V, a few mA; push-pull output, 2 MHz drive).
  GPIOA->BSRR = 1u << 0;
  configPin(GPIOA, 0, 0x2);
}

inline void frontEndSet(int range, bool acCoupled) {
  const Range& r = kRanges[range];
  const uint32_t mux = r.mux;
  const int pa3 = acCoupled ? !kDcLevel : kDcLevel;
  const uint32_t set = (uint32_t)r.relay << 2 | (uint32_t)pa3 << 3 | (mux & 7u) << 4;
  GPIOA->BSRR = set | ((0x7Cu & ~set) << 16);  // drive PA2..PA6 in one write
  delay(10);  // relay / opto settle
}

}  // namespace board
