// Fixed-point STFT pipeline for the DSO152 spectrogram.
//
// Pure C++ with no Arduino dependencies, so it can be unit-tested on a host
// (see tests/test_dsp.cpp). The CH32F103 is a Cortex-M3 without an FPU, so
// everything here is integer: a radix-2 int32 FFT with Q15 twiddles, and an
// integer log2 for the dB scale.
#pragma once
#include <stdint.h>
#include "tables.h"

namespace spectro {

constexpr int kN = TABLES_FFT_N;  // FFT length
constexpr int kLog2N = 9;
static_assert((1 << kLog2N) == kN, "kLog2N must match TABLES_FFT_N");
constexpr int kBins = kN / 2;  // bins 0 .. Nyquist-1

// log2 values are in Q8 (256 per octave of power, i.e. per 3.0103 dB).
// 256 / (10*log10(2)) = 85.04 Q8 units per dB; kept x100 for integer maths.
constexpr int32_t kQ8PerDbX100 = 8504;

// Q8 log2 power of a full-scale sine (amplitude 2048 ADC counts) centred on a
// bin: samples are scaled by 16 -> amplitude 2^15; Hann coherent gain 1/2 and
// real-sine FFT gain N/2 give |X| = 2^15 * N/4 = 2^22, power 2^44. This is
// what 0 dBFS means on screen. Checked by tests/test_dsp.cpp.
constexpr int32_t kFullScaleLog2Q8 = 44 * 256;

static inline int32_t mulQ15(int32_t a, int16_t w) {
  return (int32_t)(((int64_t)a * w) >> 15);
}

static inline uint32_t bitReverse(uint32_t x, int bits) {
  uint32_t r = 0;
  for (int i = 0; i < bits; i++) {
    r = (r << 1) | (x & 1);
    x >>= 1;
  }
  return r;
}

// In-place forward complex FFT, no scaling (gain N). With inputs up to 2^16
// the outputs stay below 2^25, comfortably inside int32.
inline void fft(int32_t* re, int32_t* im) {
  for (uint32_t i = 0; i < (uint32_t)kN; i++) {
    uint32_t j = bitReverse(i, kLog2N);
    if (j > i) {
      int32_t t = re[i]; re[i] = re[j]; re[j] = t;
      t = im[i]; im[i] = im[j]; im[j] = t;
    }
  }
  for (int half = 1, step = kN / 2; half < kN; half <<= 1, step >>= 1) {
    for (int k = 0; k < half; k++) {
      const int16_t wr = kTwiddle[2 * k * step];
      const int16_t wi = kTwiddle[2 * k * step + 1];
      for (int a = k; a < kN; a += 2 * half) {
        const int b = a + half;
        const int32_t tr = mulQ15(re[b], wr) - mulQ15(im[b], wi);
        const int32_t ti = mulQ15(re[b], wi) + mulQ15(im[b], wr);
        re[b] = re[a] - tr;
        im[b] = im[a] - ti;
        re[a] += tr;
        im[a] += ti;
      }
    }
  }
}

// Remove DC from N 12-bit ADC samples, scale by 16 and apply the window.
inline void loadFrame(const uint16_t* samples, int32_t* re, int32_t* im) {
  int32_t sum = 0;
  for (int n = 0; n < kN; n++) sum += samples[n];
  const int32_t mean = (sum + kN / 2) >> kLog2N;
  for (int n = 0; n < kN; n++) {
    re[n] = mulQ15(((int32_t)samples[n] - mean) << 4, kWindow[n]);
    im[n] = 0;
  }
}

// 256*log2(p), accurate to about 1/256 octave (0.012 dB). log2Q8(0) == 0.
inline int32_t log2Q8(uint64_t p) {
  if (p == 0) return 0;
  const int msb = 63 - __builtin_clzll(p);
  const uint32_t frac = msb >= 8 ? (uint32_t)(p >> (msb - 8)) & 0xFF
                                 : (uint32_t)(p << (8 - msb)) & 0xFF;
  return msb * 256 + kLog2Frac[frac];
}

static inline uint64_t binPower(const int32_t* re, const int32_t* im, int k) {
  return (uint64_t)((int64_t)re[k] * re[k]) + (uint64_t)((int64_t)im[k] * im[k]);
}

// Colormap index (0..255) for a Q8 log2 power, given the display window.
inline int colorIndex(int32_t log2q8, int topDb, int rangeDb) {
  const int32_t top = kFullScaleLog2Q8 + topDb * kQ8PerDbX100 / 100;
  const int32_t range = rangeDb * kQ8PerDbX100 / 100;
  int32_t idx = (log2q8 - (top - range)) * 255 / range;
  if (idx < 0) idx = 0;
  if (idx > 255) idx = 255;
  return (int)idx;
}

// Turn one FFT frame into a row of RGB565 pixels. Bins 0..bins-1 are spread
// across `width` pixels; where a pixel covers several bins it shows the
// loudest, so narrow tones never vanish.
inline void renderRow(const int32_t* re, const int32_t* im, uint16_t* row,
                      int width, int bins, int topDb, int rangeDb) {
  for (int x = 0; x < width; x++) {
    int b0 = x * bins / width;
    int b1 = (x + 1) * bins / width;
    if (b1 <= b0) b1 = b0 + 1;
    uint64_t pmax = 0;
    for (int b = b0; b < b1; b++) {
      const uint64_t p = binPower(re, im, b);
      if (p > pmax) pmax = p;
    }
    row[x] = kColormap[colorIndex(log2Q8(pmax), topDb, rangeDb)];
  }
}

}  // namespace spectro
