// Continuous audio capture on the CH32F103 (STM32F103-compatible registers).
//
// TIM3's update event triggers ADC1 at 288 kHz, 16x the output rate; DMA1
// channel 1 copies each result into a small circular buffer. At each half
// of that buffer the DMA interrupt runs the 16:1 decimating filter
// (decimator.h) and appends 18 kHz samples to `ring`, which the main loop
// reads by position.
//
// Why 16x: the scope's front end passes up to ~200 kHz, and the board has
// switching regulators whose tones wander (one was measured anywhere from
// about 123 to 138 kHz, others sit near 20 and 260 kHz). Anything within
// 9 kHz of a multiple of the ADC rate aliases straight into the picture
// before any digital filter sees it. At 128 or 144 kHz the wandering
// regulator did exactly that (tones at 4.7 and 5.9 kHz); at 288 kHz
// everything from 9 to 279 kHz is filtered out.
//
// The scope's front end drives ADC1 channel 1 on PA1.
#pragma once
#include <Arduino.h>
#include "decimator.h"
#include "spectro_dsp.h"

namespace audio {

constexpr uint8_t kAdcChannel = 1;  // PA1
constexpr uint32_t kOversample = 16;
constexpr uint16_t kRawRing = 512;  // ADC samples (1.8 ms); the IRQ handles half at a time
constexpr uint16_t kRawHalf = kRawRing / 2;
constexpr uint16_t kRing = 2048;    // output-rate samples; power of two, >= 2 * largest FFT
static_assert((kRing & (kRing - 1)) == 0, "kRing must be a power of two");
static_assert(kRing >= 2 * spectro::kMaxN, "ring too small for one FFT frame");

alignas(4) static volatile uint16_t rawRing[kRawRing];  // the filter reads 32 bits at a time
static int16_t ring[kRing];  // 12-bit samples, centred, x 2^kSampleFracBits
static volatile uint16_t ringPos = 0;  // where the next output sample goes
static volatile uint32_t isrCycles = 0;  // time spent filtering, for the CPU meter
static dsp::Decimate16<kRawHalf> decimator;
static_assert(decimator.kFactor == kOversample, "filter must match the oversampling");

// Clocks, calibration, PA1 as analog input. Sample time 13.5 cycles (1.1 us
// at a 12 MHz ADC clock; 26 cycles per conversion allows up to 460 kHz).
inline void begin() {
  RCC->APB2ENR |= RCC_APB2ENR_ADC1EN | RCC_APB2ENR_IOPAEN;
  RCC->AHBENR |= RCC_AHBENR_DMA1EN;
  RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
  RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_ADCPRE) | RCC_CFGR_ADCPRE_DIV6;  // 72/6 = 12 MHz

  GPIOA->CRL &= ~(0xFu << (4 * 1));  // PA1: analog input

  ADC1->CR1 = 0;
  ADC1->CR2 = ADC_CR2_ADON;
  delayMicroseconds(20);
  ADC1->CR2 |= ADC_CR2_RSTCAL;
  while (ADC1->CR2 & ADC_CR2_RSTCAL) {}
  ADC1->CR2 |= ADC_CR2_CAL;
  while (ADC1->CR2 & ADC_CR2_CAL) {}

  ADC1->SMPR2 = (ADC1->SMPR2 & ~(7u << (3 * kAdcChannel))) | (2u << (3 * kAdcChannel));
  ADC1->SQR1 = 0;  // one conversion per trigger
  ADC1->SQR3 = kAdcChannel;

  // Cycle counter, to time the filtering.
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static inline uint32_t timer3Clock() {
  uint32_t clk = HAL_RCC_GetPCLK1Freq();
  if ((RCC->CFGR & RCC_CFGR_PPRE1) >= RCC_CFGR_PPRE1_DIV2) clk *= 2;  // APB1 timers run x2
  return clk;
}

// Start continuous capture at rateHz output (the ADC runs 16x faster).
// Returns the actual output rate in Hz.
inline uint32_t start(uint32_t rateHz) {
  TIM3->CR1 = 0;
  NVIC_DisableIRQ(DMA1_Channel1_IRQn);
  DMA1_Channel1->CCR = 0;
  DMA1->IFCR = DMA_IFCR_CGIF1;
  decimator.reset();

  DMA1_Channel1->CPAR = (uint32_t)&ADC1->DR;
  DMA1_Channel1->CMAR = (uint32_t)rawRing;
  DMA1_Channel1->CNDTR = kRawRing;
  DMA1_Channel1->CCR = DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_PSIZE_0 | DMA_CCR_MSIZE_0 |
                       DMA_CCR_PL_1 | DMA_CCR_HTIE | DMA_CCR_TCIE;
  DMA1_Channel1->CCR |= DMA_CCR_EN;
  NVIC_SetPriority(DMA1_Channel1_IRQn, 2);
  NVIC_EnableIRQ(DMA1_Channel1_IRQn);

  // EXTSEL=100: TIM3 TRGO. ADON is already set and other bits change in the
  // same write, so this does not itself start a conversion.
  ADC1->CR2 = ADC_CR2_ADON | ADC_CR2_DMA | ADC_CR2_EXTTRIG | ADC_CR2_EXTSEL_2;

  const uint32_t clk = timer3Clock();
  const uint32_t adcRate = rateHz * kOversample;
  const uint32_t period = (clk + adcRate / 2) / adcRate;
  TIM3->PSC = 0;
  TIM3->ARR = period - 1;
  TIM3->CR2 = TIM_CR2_MMS_1;  // TRGO on update
  TIM3->EGR = TIM_EGR_UG;
  TIM3->CR1 = TIM_CR1_CEN;
  return (clk / period + kOversample / 2) / kOversample;
}

// Filter one half of rawRing into ring.
static inline void decimateHalf(const volatile uint16_t* raw) {
  int16_t out[decimator.kOut];
  decimator.run(raw, out);
  uint16_t pos = ringPos;
  for (int i = 0; i < decimator.kOut; i++) ring[(pos + i) & (kRing - 1)] = out[i];
  ringPos = (pos + decimator.kOut) & (kRing - 1);
}

// Index the filter will write next.
static inline uint16_t writePos() { return ringPos; }

// Hands out overlapping frames of n samples, one every `hop`.
class Framer {
 public:
  void reset() {
    end_ = writePos();
    dropped_ = 0;
  }
  uint32_t dropped() const { return dropped_; }

  // If a new frame is ready, copy it to `out` and return true. If the caller
  // has fallen so far behind that the samples it needs are about to be
  // overwritten, skip ahead to the newest data (counted in dropped()).
  bool next(int16_t* out, uint16_t hop, uint16_t n) {
    const uint16_t pos = writePos();
    if ((uint16_t)((pos - end_) & (kRing - 1)) < hop) return false;
    uint16_t end = (end_ + hop) & (kRing - 1);
    const uint16_t lag = (pos - end) & (kRing - 1);
    if (lag > kRing - n - 64) {
      end = pos;
      dropped_++;
    }
    const uint16_t startIdx = end - n;
    for (int i = 0; i < n; i++) out[i] = ring[(startIdx + i) & (kRing - 1)];
    end_ = end;
    return true;
  }

 private:
  uint16_t end_ = 0;
  uint32_t dropped_ = 0;
};

}  // namespace audio

// DMA half-transfer / transfer-complete: filter the half the DMA just filled.
extern "C" void DMA1_Channel1_IRQHandler(void) {
  const uint32_t t0 = DWT->CYCCNT;
  const uint32_t isr = DMA1->ISR;
  DMA1->IFCR = DMA_IFCR_CGIF1;
  if (isr & DMA_ISR_HTIF1) audio::decimateHalf(audio::rawRing);
  if (isr & DMA_ISR_TCIF1) audio::decimateHalf(audio::rawRing + audio::kRawHalf);
  audio::isrCycles += DWT->CYCCNT - t0;
}
