// Host tests for spectro_dsp.h and decimator.h:
//   c++ -std=c++17 -O2 -I. tests/test_dsp.cpp -o /tmp/test_dsp && /tmp/test_dsp
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>

#include "decimator.h"
#include "spectro_dsp.h"

using namespace spectro;

static int failures = 0;
#define CHECK(cond, ...)                                  \
  do {                                                    \
    if (!(cond)) {                                        \
      std::printf("FAIL %s:%d: ", __FILE__, __LINE__);    \
      std::printf(__VA_ARGS__);                           \
      std::printf("\n");                                  \
      failures++;                                         \
    }                                                     \
  } while (0)

static int32_t re[kMaxBins], im[kMaxBins];
static int16_t samples[kMaxN];  // centred, x 2^kSampleFracBits, as the decimator gives

static double dbfs(int32_t l, int log2n) { return (l - fullScaleLog2Q8(log2n)) * 100.0 / kQ8PerDbX100; }

// realFft on random real data against a direct DFT.
static void testRealFftMatchesDft(int log2n) {
  const int n = 1 << log2n;
  std::mt19937 rng(1 + log2n);
  std::uniform_int_distribution<int> d(-30000, 30000);
  static int32_t x[kMaxN];
  for (int i = 0; i < n; i++) x[i] = d(rng);
  for (int i = 0; i < n / 2; i++) re[i] = x[2 * i], im[i] = x[2 * i + 1];
  realFft(re, im, log2n);
  double errMax = 0, magMax = 0;
  for (int k = 0; k < n / 2; k++) {
    double sr = 0, si = 0;
    for (int i = 0; i < n; i++) {
      const double a = -2 * M_PI * (double)k * i / n;
      sr += x[i] * std::cos(a);
      si += x[i] * std::sin(a);
    }
    errMax = std::fmax(errMax, std::hypot(re[k] - sr, im[k] - si));
    magMax = std::fmax(magMax, std::hypot(sr, si));
  }
  std::printf("N=%4d real fft vs dft: max error %.1f on max magnitude %.0f (%.1f dB down)\n", n,
              errMax, magMax, 20 * std::log10(errMax / magMax));
  CHECK(errMax / magMax < 1e-3, "N=%d FFT error too large", n);
}

static void testLog2() {
  std::mt19937_64 rng(2);
  double errMax = 0;
  for (int i = 0; i < 100000; i++) {
    uint64_t p = rng() >> (rng() % 63);
    if (!p) continue;
    double err = std::fabs(log2Q8(p) - 256 * std::log2((double)p));
    errMax = std::fmax(errMax, err);
  }
  std::printf("log2Q8: max error %.2f Q8 units (%.3f dB)\n", errMax, errMax * 100 / kQ8PerDbX100);
  CHECK(errMax < 2.0, "log2Q8 error too large");
}

static void loadSine(double bin, double amp, int log2n, bool preEmph = false) {
  const int n = 1 << log2n;
  for (int i = 0; i < n; i++)
    samples[i] = (int16_t)std::lround(amp * (1 << kSampleFracBits) * std::sin(2 * M_PI * bin * i / n));
  spectrum(samples, log2n, re, im, preEmph);
}

static void testFullScaleSine(int log2n) {
  const int n = 1 << log2n, bins = n / 2;
  const int bin = n / 8;  // 2.25 kHz at 18 kHz sampling
  loadSine(bin, 2047, log2n);
  int peak = 0;
  for (int k = 1; k < bins; k++)
    if (binPower(re, im, k) > binPower(re, im, peak)) peak = k;
  const int32_t l = log2Q8(binPower(re, im, peak));
  std::printf("N=%4d full-scale sine: peak bin %d, %.2f dBFS\n", n, peak, dbfs(l, log2n));
  CHECK(peak == bin, "peak at wrong bin");
  CHECK(std::fabs(dbfs(l, log2n)) < 0.1, "full-scale sine should read ~0 dBFS");
  CHECK(colorIndex(l, 0, 60, log2n) >= 253, "0 dBFS should be at the top of the colour scale");

  int32_t far = 0;
  for (int k = 1; k < bins; k++)
    if (std::abs(k - bin) > 4 && log2Q8(binPower(re, im, k)) > far) far = log2Q8(binPower(re, im, k));
  std::printf("N=%4d full-scale sine: worst bin >4 away from the tone %.1f dBFS\n", n, dbfs(far, log2n));
  CHECK(dbfs(far, log2n) < -60, "spectral leakage too high");

  uint16_t row[240];
  PixelMap map[240];
  buildLinearMap(map, 240, bins);
  renderRow(re, im, row, map, 240, 0, 60, log2n);
  CHECK(row[bin * 240 / bins] == kColormap[colorIndex(l, 0, 60, log2n)], "tone pixel should be brightest");
  CHECK(row[10] == kColormap[0], "empty region should be darkest");
}

static void testSilenceAndDc(int log2n) {
  const int n = 1 << log2n;
  for (int i = 0; i < n; i++) samples[i] = 1000 << kSampleFracBits;  // DC only
  spectrum(samples, log2n, re, im);
  for (int k = 0; k < n / 2; k++) CHECK(binPower(re, im, k) == 0, "N=%d DC not removed at bin %d", n, k);
}

static int brightestPixel(const uint16_t* row, int width) {
  // Colormap entries rise in brightness with index; find the pixel whose
  // colour has the highest index.
  int best = 0, bestIdx = -1;
  for (int x = 0; x < width; x++)
    for (int i = 255; i > bestIdx; i--)
      if (row[x] == kColormap[i]) { bestIdx = i; best = x; break; }
  return best;
}

static void testLogMap(int log2n) {
  const int W = 240, n = 1 << log2n, bins = n / 2;
  const float lo = n / 256.0f, hi = bins;  // 7 octaves (62.5 Hz .. 8 kHz at 16 kHz)
  PixelMap map[W];
  buildLogMap(map, W, lo, hi, bins);

  // Every pixel reads valid bins, and the bins never go backwards.
  int prev = -1, interp = 0;
  for (int x = 0; x < W; x++) {
    const int last = map[x].nb ? map[x].b0 + map[x].nb - 1 : map[x].b0 + 1;
    CHECK(map[x].b0 < bins && last < bins, "pixel %d reads past the last bin", x);
    CHECK(map[x].b0 >= prev, "pixel %d goes backwards", x);
    prev = map[x].b0;
    if (!map[x].nb) interp++;
  }
  std::printf("N=%4d log map: %d of %d pixels interpolate between bins\n", n, interp, W);
  CHECK(interp > 0 && interp < W, "expected a mix of interpolated and pooled pixels");

  // Octaves are equally spaced: 250 Hz .. 4 kHz should be W/7 apart, on the
  // tick positions.
  uint16_t row[W];
  int lastX = -1;
  for (int bin = n / 64; bin <= n / 4; bin *= 2) {
    loadSine(bin, 1000, log2n);
    renderRow(re, im, row, map, W, 0, 60, log2n);
    const int x = brightestPixel(row, W);
    const int expect = logAxisX(bin, W, lo, hi);
    CHECK(std::abs(x - expect) <= 1, "N=%d tone at bin %d drawn at pixel %d, expected %d", n, bin, x, expect);
    if (lastX >= 0) CHECK(std::abs((x - lastX) - W / 7) <= 2, "octave spacing %d px", x - lastX);
    lastX = x;
  }
}

// Pre-emphasis gain at a bin should be |1 - 0.95 e^-jw|.
static void testPreEmphasis(int log2n) {
  const int n = 1 << log2n;
  for (int bin : {n / 32, n / 16, n / 4, n / 2 - n / 16}) {
    loadSine(bin, 1000, log2n, false);
    const double off = dbfs(log2Q8(binPower(re, im, bin)), log2n);
    loadSine(bin, 1000, log2n, true);
    const double on = dbfs(log2Q8(binPower(re, im, bin)), log2n);
    const double w = 2 * M_PI * bin / n;
    const double want = 20 * std::log10(std::hypot(1 - 0.95 * std::cos(w), 0.95 * std::sin(w)));
    std::printf("N=%4d pre-emphasis at %5.0f Hz: %+6.2f dB (expect %+6.2f)\n", n, 18000.0 * bin / n,
                on - off, want);
    CHECK(std::fabs(on - off - want) < 0.1, "pre-emphasis gain wrong");
  }
}

// Gain of the 16:1 decimator for a tone at f Hz, with the scope's 288 kHz
// input. Out-of-band tones are measured as whatever lands in the 18 kHz output.
static double decimatorGainDb(double f, double amp = 1500) {
  constexpr int kBlock = 256;
  static dsp::Decimate16<kBlock> d;
  d.reset();
  double sumIn = 0, sumOut = 0;
  int64_t t = 0;
  const int blocks = 400, settle = 20;
  for (int b = 0; b < blocks; b++) {
    alignas(4) uint16_t in[kBlock];
    for (int i = 0; i < kBlock; i++, t++) {
      const long x = std::lround(amp * std::sin(2 * M_PI * f * t / 288000.0));  // 12-bit ADC
      in[i] = (uint16_t)(2048 + x);
      if (b >= settle) sumIn += (double)(x << kSampleFracBits) * (x << kSampleFracBits);
    }
    int16_t out[d.kOut];
    d.run(in, out);
    if (b >= settle)
      for (int16_t y : out) sumOut += (double)y * y;
  }
  return 10 * std::log10((sumOut * d.kFactor + 1e-9) / sumIn);
}

static void testDecimator() {
  // The CIC's passband droop, (sin 4x / 4 sin x)^4 with x = pi f / 288 kHz.
  auto cicDb = [](double f) {
    const double x = M_PI * f / 288000.0;
    return 80 * std::log10(std::sin(4 * x) / (4 * std::sin(x)));
  };
  for (double f : {100.0, 1000.0, 4500.0, 7300.0, 7875.0}) {
    const double g = decimatorGainDb(f);
    std::printf("decimator passband %6.0f Hz: %+6.2f dB (CIC droop %+5.2f)\n", f, g, cicDb(f));
    CHECK(std::fabs(g - cicDb(f)) < 0.1, "passband gain off at %.0f Hz", f);
  }
  // Tones that would alias straight into the display without the filter,
  // including those measured on the board: a regulator wandering around
  // 123 .. 138 kHz, and steadier ones at 20.3 and 260.5 kHz. Quantisation
  // noise sets a floor around -70 dB for this test signal.
  for (double f : {10700.0, 13500.0, 20300.0, 47000.0, 64500.0, 79500.0, 95000.0, 123400.0, 138200.0, 141000.0,
                   200000.0, 260500.0, 276000.0}) {
    const double g = decimatorGainDb(f);
    std::printf("decimator stopband %6.0f Hz: %+6.1f dB\n", f, g);
    CHECK(g < -55, "alias rejection too low at %.0f Hz", f);
  }
  // Full scale must not overflow.
  const double g = decimatorGainDb(1000, 2047);
  CHECK(std::fabs(g) < 0.1, "full-scale tone clipped (%.2f dB)", g);
}

// Host timing of the per-frame work, just to compare N=512 and N=1024.
static void timeFrames(int log2n) {
  const int reps = 2000;
  PixelMap map[240];
  uint16_t row[240];
  buildLinearMap(map, 240, 1 << (log2n - 1));
  loadSine(37, 1000, log2n);
  const auto t0 = std::chrono::steady_clock::now();
  for (int r = 0; r < reps; r++) {
    spectrum(samples, log2n, re, im);
    renderRow(re, im, row, map, 240, 0, 60, log2n);
  }
  const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / reps;
  std::printf("N=%4d host time per frame: %.1f us\n", 1 << log2n, us);
}

int main() {
  testLog2();
  testDecimator();
  for (int log2n : {9, 10}) {
    testRealFftMatchesDft(log2n);
    testFullScaleSine(log2n);
    testSilenceAndDc(log2n);
    testLogMap(log2n);
    testPreEmphasis(log2n);
    timeFrames(log2n);
  }
  std::printf(failures ? "%d FAILURES\n" : "all tests passed\n", failures);
  return failures ? 1 : 0;
}
