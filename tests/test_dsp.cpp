// Host tests for spectro_dsp.h:
//   c++ -std=c++17 -O2 -I. tests/test_dsp.cpp -o /tmp/test_dsp && /tmp/test_dsp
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

static int32_t re[kN], im[kN];
static uint16_t samples[kN];

static void testFftMatchesDft() {
  std::mt19937 rng(1);
  std::uniform_int_distribution<int> d(-30000, 30000);
  int32_t x[kN];
  for (int n = 0; n < kN; n++) re[n] = x[n] = d(rng), im[n] = 0;
  fft(re, im);
  double errMax = 0, magMax = 0;
  for (int k = 0; k < kN; k++) {
    double sr = 0, si = 0;
    for (int n = 0; n < kN; n++) {
      double a = -2 * M_PI * k * n / kN;
      sr += x[n] * std::cos(a);
      si += x[n] * std::sin(a);
    }
    errMax = std::fmax(errMax, std::hypot(re[k] - sr, im[k] - si));
    magMax = std::fmax(magMax, std::hypot(sr, si));
  }
  std::printf("fft vs dft: max error %.1f on max magnitude %.0f (%.1f dB down)\n", errMax,
              magMax, 20 * std::log10(errMax / magMax));
  CHECK(errMax / magMax < 1e-3, "FFT error too large");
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

static void testFullScaleSine() {
  const int bin = 64;  // 2 kHz at 16 kHz sampling
  for (int n = 0; n < kN; n++)
    samples[n] = (uint16_t)std::lround(2048 + 2047 * std::sin(2 * M_PI * bin * n / kN));
  loadFrame(samples, re, im);
  fft(re, im);
  int peak = 0;
  for (int k = 1; k < kBins; k++)
    if (binPower(re, im, k) > binPower(re, im, peak)) peak = k;
  const int32_t l = log2Q8(binPower(re, im, peak));
  const double dbfs = (l - kFullScaleLog2Q8) * 100.0 / kQ8PerDbX100;
  std::printf("full-scale sine: peak bin %d, %.2f dBFS\n", peak, dbfs);
  CHECK(peak == bin, "peak at wrong bin");
  CHECK(std::fabs(dbfs) < 0.1, "full-scale sine should read ~0 dBFS");
  CHECK(colorIndex(l, 0, 60) >= 253, "0 dBFS should be at the top of the colour scale");
  CHECK(colorIndex(l, 20, 60) < 255 && colorIndex(l, 20, 60) > 0, "colour mid-range");

  // Sidelobes well away from the tone should be far down (Hann + quantisation).
  int32_t far = 0;
  for (int k = 1; k < kBins; k++)
    if (std::abs(k - bin) > 4 && log2Q8(binPower(re, im, k)) > far) far = log2Q8(binPower(re, im, k));
  const double farDb = (far - kFullScaleLog2Q8) * 100.0 / kQ8PerDbX100;
  std::printf("full-scale sine: worst bin >4 away from the tone %.1f dBFS\n", farDb);
  CHECK(farDb < -60, "spectral leakage too high");

  uint16_t row[240];
  renderRow(re, im, row, 240, kBins, 0, 60);
  const int px = bin * 240 / kBins;
  CHECK(row[px] == kColormap[colorIndex(l, 0, 60)], "tone pixel should be brightest");
  CHECK(row[10] == kColormap[0], "empty region should be darkest");
}

static void testSilenceAndDc() {
  for (int n = 0; n < kN; n++) samples[n] = 3000;  // DC only
  loadFrame(samples, re, im);
  fft(re, im);
  for (int k = 0; k < kBins; k++) CHECK(binPower(re, im, k) == 0, "DC not removed at bin %d", k);
}

int main() {
  testFftMatchesDft();
  testLog2();
  testFullScaleSine();
  testSilenceAndDc();
  std::printf(failures ? "%d FAILURES\n" : "all tests passed\n", failures);
  return failures ? 1 : 0;
}
