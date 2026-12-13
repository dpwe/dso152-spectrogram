// 16:1 decimation, 288 kHz -> 18 kHz on the scope: a 4:1 CIC filter, then
// two 2:1 halfband FIR stages. Everything is defined relative to the sample
// rate: with output rate fs it passes 0 .. 0.4375 fs and rejects everything
// that would alias onto 0 .. 0.5 fs from above 0.5625 fs, up to 8 fs.
//
// Sampling 16x faster and filtering down keeps noise and switching-regulator
// tones above fs/2 from folding into the display, which is what happens when
// the ADC samples directly at fs. The CIC does the work at the two highest
// rates with additions only; on this chip halfband FIR stages there cost
// about twice as much CPU. Its passband droops slightly: -0.2 dB at fs/4,
// -0.64 dB at 0.4375 fs. Pure C++ (no Arduino), so tests/test_dsp.cpp can
// check it on the host.
//
// Output samples are int16: centred 12-bit ADC values scaled by 8
// (kSampleFracBits in spectro_dsp.h), so the extra resolution the filtering
// gains is kept rather than rounded away.
#pragma once
#include <stdint.h>
#include <string.h>
#include "tables.h"

namespace dsp {

static inline int16_t sat16(int32_t x) {
  return x > 32767 ? 32767 : x < -32768 ? -32768 : (int16_t)x;
}

// 2:1 halfband decimator on blocks of kBlock input samples. The filter has
// 4K-1 taps: 1/2 at the centre, side taps h[k] at offsets +-(2k+1), and
// zeros elsewhere, so each output costs K multiplies.
template <int K, int kBlock>
class Halfband {
 public:
  static constexpr int kHist = 4 * K - 2;  // filter length - 1

  // Taps are copied to RAM: reading them from flash inside the loop is slow.
  explicit Halfband(const int16_t* taps) {
    for (int k = 0; k < K; k++) h_[k] = taps[k];
    reset();
  }
  void reset() { memset(buf_, 0, sizeof(buf_)); }

  // Where to put the next block of input (so the first stage can be filled
  // without an extra copy).
  int16_t* input() { return buf_ + kHist; }

  // Filter the block already in input(); write kBlock/2 samples to out.
  void run(int16_t* out) {
    for (int j = 0; j < kBlock / 2; j++) {
      const int16_t* x = buf_ + 2 * j;  // x[2K-1] is the centre tap
      int32_t acc = ((int32_t)x[2 * K - 1] << 14) + (1 << 14);  // 1/2, plus rounding
#pragma GCC unroll 16
      for (int k = 0; k < K; k++) acc += h_[k] * ((int32_t)x[2 * K - 2 - 2 * k] + x[2 * K + 2 * k]);
      out[j] = sat16(acc >> 15);
    }
    memmove(buf_, buf_ + kBlock, kHist * sizeof(int16_t));
  }

 private:
  int16_t h_[K];
  int16_t buf_[kHist + kBlock];
};

// 4:1 CIC decimator, 4th order: gain 4^4 = 256, nulls at every multiple of
// the output rate. Worst-case rejection of what folds onto 0 .. 0.5 fs (fs =
// its output rate) from 0.5625 fs and up: -66 dB, at 0.5625 fs itself.
// Integrators run modulo 2^32, which is exact as long as the output fits.
class Cic4x4 {
 public:
  void reset() { i1_ = i2_ = i3_ = i4_ = z1_ = z2_ = z3_ = z4_ = 0; }

  // n raw 12-bit ADC values (n a multiple of 4, raw 4-byte aligned) -> n/4
  // int16 outputs, centred and scaled by 8. Reads two samples per 32-bit
  // load (little-endian), and the inner steps are written out: loop
  // branches are expensive with code running from flash.
  void run(const volatile uint16_t* raw, int n, int16_t* out) {
    const volatile uint32_t* r = (const volatile uint32_t*)raw;
    uint32_t i1 = i1_, i2 = i2_, i3 = i3_, i4 = i4_;
    auto step = [&](uint32_t x) {
      i1 += x;
      i2 += i1;
      i3 += i2;
      i4 += i3;
    };
    for (int j = 0; j < n / 4; j++) {
      const uint32_t w0 = r[2 * j], w1 = r[2 * j + 1];
      step(w0 & 0xFFFF);
      step(w0 >> 16);
      step(w1 & 0xFFFF);
      step(w1 >> 16);
      const uint32_t d1 = i4 - z1_; z1_ = i4;
      const uint32_t d2 = d1 - z2_; z2_ = d1;
      const uint32_t d3 = d2 - z3_; z3_ = d2;
      const uint32_t d4 = d3 - z4_; z4_ = d3;
      // d4 is 256 x the average, 0 .. 4095*256; /32 gives x8 scaling.
      out[j] = (int16_t)((int32_t)((d4 + 16) >> 5) - (2048 << 3));
    }
    i1_ = i1, i2_ = i2, i3_ = i3, i4_ = i4;
  }

 private:
  uint32_t i1_ = 0, i2_ = 0, i3_ = 0, i4_ = 0, z1_ = 0, z2_ = 0, z3_ = 0, z4_ = 0;
};

// 16:1 on blocks of kBlock raw ADC samples (a multiple of 16).
template <int kBlock>
class Decimate16 {
 public:
  static constexpr int kFactor = 16;
  static_assert(kBlock % kFactor == 0, "block must be a multiple of 16");
  static constexpr int kOut = kBlock / kFactor;

  Decimate16() : h1_(kHalfband1), h2_(kHalfband2) {}
  void reset() { cic_.reset(), h1_.reset(), h2_.reset(); }

  // kBlock raw 12-bit ADC values in, kOut filtered samples out.
  void run(const volatile uint16_t* raw, int16_t* out) {
    cic_.run(raw, kBlock, h1_.input());
    h1_.run(h2_.input());
    h2_.run(out);
  }

 private:
  Cic4x4 cic_;
  Halfband<sizeof(kHalfband1) / 2, kBlock / 4> h1_;
  Halfband<sizeof(kHalfband2) / 2, kBlock / 8> h2_;
};

}  // namespace dsp
