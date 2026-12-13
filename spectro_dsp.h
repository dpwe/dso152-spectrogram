// Fixed-point STFT pipeline for the DSO152 spectrogram.
//
// Pure C++ with no Arduino dependencies, so it can be unit-tested on a host
// (see tests/test_dsp.cpp). The CH32F103 is a Cortex-M3 without an FPU, so
// the per-frame work is all integer: a real-input FFT (an N/2-point complex
// radix-2 FFT plus a split pass) with Q15 twiddles, and an integer log2 for
// the dB scale. Only the pixel maps, built when the display mode changes, use
// floating point.
//
// The FFT size N is chosen at run time (any power of two up to kMaxN), and
// is passed around as log2n.
#pragma once
#include <math.h>
#include <stdint.h>
#include "tables.h"

namespace spectro {

constexpr int kMaxN = TABLES_FFT_N;  // largest FFT; the tables are built for it
constexpr int kMaxLog2N = 10;
static_assert((1 << kMaxLog2N) == kMaxN, "kMaxLog2N must match TABLES_FFT_N");
constexpr int kMaxBins = kMaxN / 2;  // bins 0 .. Nyquist-1

// log2 values are in Q8 (256 per octave of power, i.e. per 3.0103 dB).
// 256 / (10*log10(2)) = 85.04 Q8 units per dB; kept x100 for integer maths.
constexpr int32_t kQ8PerDbX100 = 8504;

// Q8 log2 power of a full-scale sine (amplitude 2048 ADC counts) centred on a
// bin of an N-point FFT: loadFrame scales it to amplitude 2^15; Hann
// coherent gain 1/2 and real-sine FFT gain N/2 give |X| = 2^15 * N/4, so
// power = 2^(26 + 2*log2 N). This is what 0 dBFS means on screen; checked by
// tests/test_dsp.cpp.
constexpr int32_t fullScaleLog2Q8(int log2n) { return (26 + 2 * log2n) * 256; }

static inline int32_t mulQ15(int32_t a, int16_t w) {
  return (int32_t)(((int64_t)a * w) >> 15);
}

// Reverse the low `bits` bits of x.
static inline uint32_t bitReverse(uint32_t x, int bits) {
#if defined(__arm__) && (defined(__ARM_ARCH_7M__) || defined(__ARM_ARCH_7EM__))
  uint32_t r;
  __asm__("rbit %0, %1" : "=r"(r) : "r"(x));  // one cycle on Cortex-M3
  return r >> (32 - bits);
#else
  uint32_t r = 0;
  for (int i = 0; i < bits; i++) {
    r = (r << 1) | (x & 1);
    x >>= 1;
  }
  return r;
#endif
}

// Twiddle exp(-2*pi*j*k/N) for an N-point transform, k < N/2.
static inline int16_t twRe(int k, int log2n) { return kTwiddle[2 * (k << (kMaxLog2N - log2n))]; }
static inline int16_t twIm(int k, int log2n) { return kTwiddle[2 * (k << (kMaxLog2N - log2n)) + 1]; }

// In-place forward complex FFT of 2^log2m points, no scaling (gain m).
inline void complexFft(int32_t* re, int32_t* im, int log2m) {
  const int m = 1 << log2m;
  for (int i = 0; i < m; i++) {
    const int j = (int)bitReverse((uint32_t)i, log2m);
    if (j > i) {
      int32_t t = re[i]; re[i] = re[j]; re[j] = t;
      t = im[i]; im[i] = im[j]; im[j] = t;
    }
  }
  // Stage with butterflies `half` apart uses W_{2*half}^k = table[k * step].
  for (int half = 1, step = kMaxN / 2; half < m; half <<= 1, step >>= 1) {
    for (int k = 0; k < half; k++) {
      const int16_t wr = kTwiddle[2 * k * step];
      const int16_t wi = kTwiddle[2 * k * step + 1];
      for (int a = k; a < m; a += 2 * half) {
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

// N-point FFT of real data, done as an N/2-point complex FFT.
// On entry: re[i] = x[2i], im[i] = x[2i+1] for i < N/2 (see loadFrame).
// On exit:  re[k] + j*im[k] = X[k] for k < N/2 (no scaling, gain N).
//
// With Z = FFT{x[2i] + j*x[2i+1]} (M = N/2 points), the even and odd halves
// are E[k] = (Z[k] + conj Z[M-k]) / 2 and O[k] = (Z[k] - conj Z[M-k]) / 2j,
// and X[k] = E[k] + W_N^k O[k]. Bins k and M-k use the same two inputs, so
// they are computed together in place.
inline void realFft(int32_t* re, int32_t* im, int log2n) {
  const int m = 1 << (log2n - 1);
  complexFft(re, im, log2n - 1);
  re[0] = re[0] + im[0];  // X[0] = sum of even + sum of odd samples
  im[0] = 0;
  for (int k = 1; k <= m / 2; k++) {
    const int j = m - k;
    const int32_t a = re[k], b = im[k], c = re[j], d = im[j];
    // Bin k.
    {
      const int32_t er = (a + c) >> 1, ei = (b - d) >> 1;
      const int32_t orr = (b + d) >> 1, oi = (c - a) >> 1;
      const int16_t wr = twRe(k, log2n), wi = twIm(k, log2n);
      re[k] = er + mulQ15(orr, wr) - mulQ15(oi, wi);
      im[k] = ei + mulQ15(oi, wr) + mulQ15(orr, wi);
    }
    // Bin m-k (the same formula with the two inputs swapped).
    {
      const int32_t er = (c + a) >> 1, ei = (d - b) >> 1;
      const int32_t orr = (d + b) >> 1, oi = (a - c) >> 1;
      const int16_t wr = twRe(j, log2n), wi = twIm(j, log2n);
      re[j] = er + mulQ15(orr, wr) - mulQ15(oi, wi);
      im[j] = ei + mulQ15(oi, wr) + mulQ15(orr, wi);
    }
  }
}

// Samples are centred 12-bit ADC values scaled by 2^kSampleFracBits (the
// decimating filter in decimator.h keeps that much extra resolution), so a
// full-scale sine has amplitude 2^14.
constexpr int kSampleFracBits = 3;

// Pre-emphasis y[n] = x[n] - 0.95 x[n-1]: a first-order high-pass that tilts
// the spectrum up about 6 dB/octave (-26 dB at DC, -7 dB at 1 kHz, +6 dB at
// Nyquist, with an 18 kHz sample rate) so quiet high frequencies use more of the colour scale.
constexpr int16_t kPreEmphQ15 = 31130;  // 0.95

// Remove DC from N samples, optionally pre-emphasise, scale to amplitude
// 2^15 for a full-scale sine, apply the window, and pack even/odd samples
// into re/im ready for realFft.
inline void loadFrame(const int16_t* samples, int log2n, int32_t* re, int32_t* im,
                      bool preEmph = false) {
  const int n = 1 << log2n;
  const int wstep = 1 << (kMaxLog2N - log2n);  // window table decimation
  int32_t sum = 0;
  for (int i = 0; i < n; i++) sum += samples[i];
  const int32_t mean = (sum + n / 2) >> log2n;
  constexpr int kShift = 4 - kSampleFracBits;
  int32_t prev = ((int32_t)samples[0] - mean) << kShift;
  auto sample = [&](int i) {
    int32_t x = ((int32_t)samples[i] - mean) << kShift;
    if (!preEmph) return x;
    const int32_t y = x - mulQ15(prev, kPreEmphQ15);
    prev = x;
    return y;
  };
  for (int i = 0; i < n / 2; i++) {
    re[i] = mulQ15(sample(2 * i), kWindow[2 * i * wstep]);
    im[i] = mulQ15(sample(2 * i + 1), kWindow[(2 * i + 1) * wstep]);
  }
}

// Window, transform: N samples in, N/2 bins out in re/im.
inline void spectrum(const int16_t* samples, int log2n, int32_t* re, int32_t* im,
                     bool preEmph = false) {
  loadFrame(samples, log2n, re, im, preEmph);
  realFft(re, im, log2n);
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

// Colormap index (0..255) for a Q8 log2 power from an N-point FFT, given the
// display window.
inline int colorIndex(int32_t log2q8, int topDb, int rangeDb, int log2n) {
  const int32_t top = fullScaleLog2Q8(log2n) + topDb * kQ8PerDbX100 / 100;
  const int32_t range = rangeDb * kQ8PerDbX100 / 100;
  int32_t idx = (log2q8 - (top - range)) * 255 / range;
  if (idx < 0) idx = 0;
  if (idx > 255) idx = 255;
  return (int)idx;
}

// How one display pixel gets its value from the FFT bins. If nb > 0, the
// pixel covers bins b0 .. b0+nb-1 and shows the loudest, so narrow tones
// never vanish. If nb == 0, the pixel falls between bins b0 and b0+1 (low
// frequencies on a log axis, where bins are wider than pixels) and
// interpolates the dB values with weight frac/256 towards b0+1.
struct PixelMap {
  uint16_t b0;
  uint8_t nb;
  uint8_t frac;
};

// Linear axis: bins 0 .. bins-1 spread evenly across `width` pixels.
inline void buildLinearMap(PixelMap* map, int width, int bins) {
  for (int x = 0; x < width; x++) {
    const int b0 = x * bins / width;
    int b1 = (x + 1) * bins / width;
    if (b1 <= b0) b1 = b0 + 1;
    map[x] = {(uint16_t)b0, (uint8_t)(b1 - b0), 0};
  }
}

// Log axis: equal pixels per octave from bin loBin to bin hiBin (fractional
// bin numbers, e.g. 2 .. 256 for 62.5 Hz .. 8 kHz at 16 kHz/512). Pixel x
// spans loBin * (hiBin/loBin)^(x/width) up to the next pixel's edge. `bins`
// is the number of bins the FFT produces (N/2).
inline void buildLogMap(PixelMap* map, int width, float loBin, float hiBin, int bins) {
  const float ratio = hiBin / loBin;
  for (int x = 0; x < width; x++) {
    const float e0 = loBin * powf(ratio, (float)x / width);
    const float e1 = loBin * powf(ratio, (float)(x + 1) / width);
    int b0 = (int)ceilf(e0);  // first bin centre inside [e0, e1)
    int b1 = (int)ceilf(e1);
    if (b1 > bins) b1 = bins;
    if (b1 > b0) {
      map[x] = {(uint16_t)b0, (uint8_t)(b1 - b0), 0};
    } else {
      const float c = sqrtf(e0 * e1);  // geometric centre of the pixel
      int lo = (int)floorf(c);
      if (lo > bins - 2) lo = bins - 2;
      int frac = (int)((c - lo) * 256.f + 0.5f);
      if (frac > 255) frac = 255;
      map[x] = {(uint16_t)lo, 0, (uint8_t)frac};
    }
  }
}

// The pixel that shows frequency `bin` (fractional) on a log axis built with
// the same loBin/hiBin; for drawing tick marks.
inline int logAxisX(float bin, int width, float loBin, float hiBin) {
  return (int)floorf(width * logf(bin / loBin) / logf(hiBin / loBin));
}

// Turn one N-point FFT frame into a row of RGB565 pixels using a pixel map.
inline void renderRow(const int32_t* re, const int32_t* im, uint16_t* row,
                      const PixelMap* map, int width, int topDb, int rangeDb, int log2n) {
  static int16_t level[kMaxBins];  // Q8 log2 power per bin (max ~13600)
  const int bins = 1 << (log2n - 1);
  for (int k = 0; k < bins; k++) level[k] = (int16_t)log2Q8(binPower(re, im, k));
  for (int x = 0; x < width; x++) {
    const PixelMap& p = map[x];
    int32_t l;
    if (p.nb) {
      l = level[p.b0];
      for (int b = p.b0 + 1; b < p.b0 + p.nb; b++)
        if (level[b] > l) l = level[b];
    } else {
      const int32_t l0 = level[p.b0], l1 = level[p.b0 + 1];
      l = l0 + (((l1 - l0) * p.frac) >> 8);
    }
    row[x] = kColormap[colorIndex(l, topDb, rangeDb, log2n)];
  }
}

}  // namespace spectro
