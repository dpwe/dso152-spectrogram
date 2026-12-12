// Continuous audio capture on the CH32F103 (STM32F103-compatible registers).
//
// TIM3's update event triggers ADC1 at the sample rate; DMA1 channel 1 copies
// each result into a circular buffer. Nothing uses interrupts: the main loop
// reads the DMA counter to see how far capture has got, so this can't clash
// with IRQ handlers in the Arduino core.
//
// The scope's front end drives ADC1 channel 1 on PA1.
#pragma once
#include <Arduino.h>
#include "spectro_dsp.h"

namespace audio {

constexpr uint8_t kAdcChannel = 1;  // PA1
constexpr uint16_t kRing = 1024;    // power of two, >= 2 * FFT size
static_assert((kRing & (kRing - 1)) == 0, "kRing must be a power of two");
static_assert(kRing >= 2 * spectro::kN, "ring too small for one FFT frame");

static volatile uint16_t ring[kRing];

// Clocks, calibration, PA1 as analog input, and the slowest sample time
// (239.5 cycles: 21 us at a 12 MHz ADC clock, gentle on the front end).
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

  ADC1->SMPR2 = (ADC1->SMPR2 & ~(7u << (3 * kAdcChannel))) | (7u << (3 * kAdcChannel));
  ADC1->SQR1 = 0;  // one conversion per trigger
  ADC1->SQR3 = kAdcChannel;
}

static inline uint32_t timer3Clock() {
  uint32_t clk = HAL_RCC_GetPCLK1Freq();
  if ((RCC->CFGR & RCC_CFGR_PPRE1) >= RCC_CFGR_PPRE1_DIV2) clk *= 2;  // APB1 timers run x2
  return clk;
}

// Start continuous capture. Returns the actual sample rate in Hz.
inline uint32_t start(uint32_t rateHz) {
  TIM3->CR1 = 0;
  DMA1_Channel1->CCR = 0;

  DMA1_Channel1->CPAR = (uint32_t)&ADC1->DR;
  DMA1_Channel1->CMAR = (uint32_t)ring;
  DMA1_Channel1->CNDTR = kRing;
  DMA1_Channel1->CCR = DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_PSIZE_0 | DMA_CCR_MSIZE_0 | DMA_CCR_PL_1;
  DMA1_Channel1->CCR |= DMA_CCR_EN;

  // EXTSEL=100: TIM3 TRGO. ADON is already set and other bits change in the
  // same write, so this does not itself start a conversion.
  ADC1->CR2 = ADC_CR2_ADON | ADC_CR2_DMA | ADC_CR2_EXTTRIG | ADC_CR2_EXTSEL_2;

  const uint32_t clk = timer3Clock();
  const uint32_t period = (clk + rateHz / 2) / rateHz;
  TIM3->PSC = 0;
  TIM3->ARR = period - 1;
  TIM3->CR2 = TIM_CR2_MMS_1;  // TRGO on update
  TIM3->EGR = TIM_EGR_UG;
  TIM3->CR1 = TIM_CR1_CEN;
  return clk / period;
}

// Index the DMA will write next.
static inline uint16_t writePos() {
  return (uint16_t)(kRing - DMA1_Channel1->CNDTR) & (kRing - 1);
}

// Hands out overlapping frames of spectro::kN samples, one every `hop`.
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
  bool next(uint16_t* out, uint16_t hop) {
    const uint16_t pos = writePos();
    if ((uint16_t)((pos - end_) & (kRing - 1)) < hop) return false;
    uint16_t end = (end_ + hop) & (kRing - 1);
    const uint16_t lag = (pos - end) & (kRing - 1);
    if (lag > kRing - spectro::kN - 64) {
      end = pos;
      dropped_++;
    }
    const uint16_t startIdx = end - spectro::kN;
    for (int i = 0; i < spectro::kN; i++) out[i] = ring[(startIdx + i) & (kRing - 1)];
    end_ = end;
    return true;
  }

 private:
  uint16_t end_ = 0;
  uint32_t dropped_ = 0;
};

}  // namespace audio
