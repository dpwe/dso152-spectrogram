// Host tests for spectro_dsp.h:
//   c++ -std=c++17 -O2 -I. tests/test_dsp.cpp -o /tmp/test_dsp && /tmp/test_dsp
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>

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
static uint16_t samples[kMaxN];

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

static void loadSine(double bin, double amp, int log2n) {
  const int n = 1 << log2n;
  for (int i = 0; i < n; i++)
    samples[i] = (uint16_t)std::lround(2048 + amp * std::sin(2 * M_PI * bin * i / n));
  spectrum(samples, log2n, re, im);
}

static void testFullScaleSine(int log2n) {
  const int n = 1 << log2n, bins = n / 2;
  const int bin = n / 8;  // 2 kHz at 16 kHz sampling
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
  for (int i = 0; i < n; i++) samples[i] = 3000;  // DC only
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
  const float lo = n / 256.0f, hi = bins;  // 62.5 Hz .. 8 kHz at 16 kHz: 7 octaves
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
  for (int log2n : {9, 10}) {
    testRealFftMatchesDft(log2n);
    testFullScaleSine(log2n);
    testSilenceAndDc(log2n);
    testLogMap(log2n);
    timeFrames(log2n);
  }
  std::printf(failures ? "%d FAILURES\n" : "all tests passed\n", failures);
  return failures ? 1 : 0;
}
