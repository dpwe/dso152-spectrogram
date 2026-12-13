# DSO152 spectrogram

Real-time scrolling audio spectrogram firmware for the Fnirsi DSO152 pocket
oscilloscope (CH32F103R8, an STM32F103-compatible Cortex-M3).

![The DSO152 showing a spectrogram of speech](images/dso152-spectrogram.jpg)

*Speech on the log frequency axis. With the scope held on its side,
frequency runs bottom to top (about 100 Hz to 5 kHz labelled) and the
picture scrolls right to left, newest at the right.*

- Samples the scope's own analog input (PA1) at 288 kHz via timer-triggered
  ADC + circular DMA, then filters down to 18 kHz (a 4:1 CIC filter and two
  halfband stages, at least 66 dB alias rejection, 0.6 dB droop at the top
  of the display). Sampling at the output rate would fold noise and the
  board's switching-regulator tones (measured near 20 kHz, 123–138 kHz,
  wandering, and 260 kHz) into the 0–9 kHz picture. At 288 kHz only
  something within 9 kHz of 288 kHz can still alias.
- Optional pre-emphasis (+6 dB/octave) so quiet high frequencies show up.
- Hann-windowed STFT in fixed point (no FPU on this chip), with a 512- or
  1024-sample window (28 or 57 ms; 35 or 18 Hz bins). The hop is selectable
  at 128, 256 or 512 samples (7, 14 or 28 ms per row). The FFT treats the
  real input as an N/2-point complex FFT plus a split pass, and the chip
  runs at 72 MHz from its crystal.
- Linear (0–9 kHz) or log (62.5 Hz–9 kHz, about 33 pixels per octave)
  frequency axis across the 240-pixel width, using matplotlib's "inferno"
  colormap with a dBFS scale. New rows appear at the bottom and the picture scrolls
  upwards (`kNewestAtBottom` in the sketch reverses this), using the ST7789's
  hardware vertical scroll so each frame writes just one row.
- Drives the scope's front end, so the input range is on the buttons.
  Coupling is fixed at AC (`kAcCoupled` in the sketch).

## Controls

| Button | What it does |
|---|---|
| **UP** | More input gain: switches to a more sensitive range, down to 10mV/div (0.10 Vpp full scale; the power-up default) |
| **DOWN** | Less input gain: switches to a less sensitive range, up to 20V/div |
| **LEFT** | Brighter picture: lowers the top of the colour scale by 5 dB, down to −60 dBFS (power-up default −50) |
| **RIGHT** | Darker picture: raises the top of the colour scale by 5 dB, up to +20 dBFS |
| **MODE** | Short press: switches the frequency axis between linear (0–9 kHz) and log (62.5 Hz–9 kHz, equal width per octave; the power-up default), and clears the picture. Hold for 1 second: pre-emphasis on or off (default off; `PE` on the top line). Pre-emphasis tilts the spectrum by about +6 dB per octave (−7 dB at 1 kHz, +6 dB at 9 kHz), so it spreads speech and room sounds more evenly over the colour scale. It doesn't change the signal-to-noise ratio |
| **OK** | Cycles the displayed dynamic range: 40 → 60 → 80 dB (default 60). Wider shows fainter detail; narrower gives more contrast |
| **AUTO** | Short press: cycles the scroll speed via the hop size, 128 / 256 / 512 samples, which is 7 / 14 / 28 ms per row (default 128). Hold for 1 second: switches the window length between 512 samples (28 ms) and 1024 samples (57 ms, the default), and clears the picture. The longer window gives twice the frequency resolution but blurs fast events |
| **RUN** | Pauses the picture or resumes it |
| **POWER** | Hold for about 1 second to switch off; to switch on, hold until the screen appears |

UP, DOWN, LEFT and RIGHT repeat if you hold them down.

The status lines show the current settings:

- **Top line:** full-scale input (for example `In 0.10Vpp`), frequency
  axis (`LIN` or `LOG`), `PE` when pre-emphasis is on,
  colour-scale top level and dynamic range.
- **Second line:** window length (`N512` or `N1024`), hop size, frames per
  second, CPU load (including the decimating filter) and dropped frames,
  plus `PAUSED` when paused.

Settings return to their defaults every time it powers on.

## Microphone

Use an electret mic module with a preamp and feed its output into the BNC:

- **MAX9814** (automatic gain control): recommended. Output is up to 2 Vpp
  on a 1.25 V bias.
- **MAX4466** (adjustable gain): also works.

The input is AC-coupled, which blocks the module's DC bias. It powers up on the most sensitive range ("10mV/div", 0.10 Vpp full
scale) with the colour scale topping out at −50 dBFS. If loud sounds
saturate, press DOWN for less gain or RIGHT to darken the picture.

**Powering the module:** the firmware holds the scope's external
calibration terminal (PA0) at 3.3 V while the scope is on, so you can run the
module from it with no soldering:

- calibration terminal → module VCC, through a small RC filter (for example
  47 Ω in series, then 10–47 µF to ground at the module), because PA0 comes
  from the noisy digital supply
- BNC shell → module GND
- module output → BNC centre

PA0 is a GPIO pin. It can supply a few mA: a MAX9814 draws about 3 mA (about
0.1 V drop), a MAX4466 about 25 µA. Don't tap the 3.3 V in the analog front
end (VDDA, around R10/C27): the ADC's offset comes from it, so the module's
noise would end up in the signal.

Full-scale input per range (ADC rail to rail, about 500 counts per division):

| Range label | 10mV | 20mV | 50mV | 100mV | 200mV | 500mV | 1V | 2V | 5V | 10V | 20V |
|---|---|---|---|---|---|---|---|---|---|---|---|
| Full scale (Vpp) | 0.10 | 0.20 | 0.41 | 0.82 | 1.64 | 4.10 | 8.19 | 20.48 | 40.96 | 81.92 | 163.84 |

## Building

```bash
arduino-cli core install STMicroelectronics:stm32 --additional-urls https://github.com/stm32duino/BoardManagerFiles/raw/main/package_stmicroelectronics_index.json
```

```bash
arduino-cli lib install "Adafruit GFX Library"
```

```bash
arduino-cli compile -b STMicroelectronics:stm32:GenF1:pnum=GENERIC_F103R8TX,opt=o2std --output-dir build .
```

The firmware image is `build/dso152-spectrogram.ino.bin`. In the Arduino IDE
the equivalent is board "Generic STM32F1 series", part number "Generic
F103R8Tx".

The DSP runs on the host too. To run its tests:

```bash
c++ -std=c++17 -O2 -I. tests/test_dsp.cpp -o /tmp/test_dsp && /tmp/test_dsp
```

`tables.h` (window, twiddles, log table, colormap, decimation filters) is
generated by `python3 tools/gen_tables.py > tables.h`, which needs numpy,
scipy and matplotlib.

## Flashing

**Warning: removing read protection erases the whole chip, including the
stock firmware and its calibration.** The stock firmware is read-protected,
so you can't make your own backup first. Atlan4's guide (in
[DSO152-custom-firmware](https://github.com/Atlan4/DSO152-custom-firmware))
mentions a full backup image, `DSO152_clean_backup_64KB_with_calibration.bin`,
that restores the original scope at 0x08000000. It isn't in that GitHub repo;
look for it in the
[EEVblog DSO152 thread](https://www.eevblog.com/forum/testgear/yet-another-(toy)-dso-fnirsi-dso152-200khz2-5msps-(june-2023)/)
**before** you unlock. Its calibration data belongs to one particular unit,
so readings on yours may be slightly off. The same repo also has an
experimental replacement scope firmware.

### Wiring (ST-Link V2)

| ST-Link V2 | DSO152 pad | CH32F103R8 pin (LQFP64) |
|---|---|---|
| SWDIO | SWDIO | 46 (PA13) |
| SWCLK | SWCLK | 49 (PA14) |
| GND | GND | 47 / 63 (VSS) |
| 3.3V | 3V3 | 48 / 64 (VDD) |
| RST (optional) | NRST | 7 |

The SWD header is the unpopulated row of pads in the bottom-left corner of
the PCB. Which pad is which isn't documented, so check with a meter
(continuity or diode mode, scope off) from each pad to the chip pins above.
Pin 1 is at the dot on the chip, numbered anticlockwise with 16 per side, so
pin 49 is the first pin of the top edge and pin 46 is third from its right
end. `annotated-pcb-scan.xcf` in dso152-breakout marks SWDIO, SWCLK and NRST
at the chip.

**Power:** connect the ST-Link's 3.3V wire and leave the scope switched off.
The scope only stays on while firmware drives PC10 (the power latch), and
once the chip has been erased nothing does. If the chip still doesn't
respond, disconnect 3.3V and hold the scope's power button during each
command instead. Don't do both at once.

**NRST** is worth wiring: a locked chip sometimes only answers while it's held
in reset. With RST connected, add
`-c "reset_config srst_only srst_nogate connect_assert_srst"` before `init`
in the commands below.

The commands below include `-c "set CPUTAPID 0x2ba01477"` because the
CH32F103's debug port reports ID `0x2ba01477`, not the STM32F103's
`0x1ba01477`, and OpenOCD otherwise refuses it ("UNEXPECTED idcode").

### Steps

0. Install OpenOCD (the Homebrew package is `open-ocd`):

   ```bash
   brew install open-ocd
   ```

1. Check the connection (read-only):

   ```bash
   openocd -f interface/stlink.cfg -c "set CPUTAPID 0x2ba01477" -f target/stm32f1x.cfg -c "init; reset halt; stm32f1x options_read 0; exit"
   ```

   If this reports read protection, the chip still has stock firmware.

2. Remove read protection. **This erases the chip.** Power-cycle the scope
   afterwards (unplug and replug 3.3V).

   ```bash
   openocd -f interface/stlink.cfg -c "set CPUTAPID 0x2ba01477" -f target/stm32f1x.cfg -c "init; reset halt; stm32f1x unlock 0; reset halt; exit"
   ```

3. Program:

   ```bash
   openocd -f interface/stlink.cfg -c "set CPUTAPID 0x2ba01477" -f target/stm32f1x.cfg -c "program build/dso152-spectrogram.ino.bin 0x08000000 verify reset exit"
   ```

   Or, with `brew install stlink`:

   ```bash
   st-flash --reset write build/dso152-spectrogram.ino.bin 0x08000000
   ```

4. Disconnect the ST-Link. Hold the power button until the screen comes up;
   the firmware then latches power on. Hold POWER for a second to switch off.

## Files

| File | What |
|---|---|
| `dso152-spectrogram.ino` | Main loop, UI, buttons |
| `spectro_dsp.h` | Window, real-input int32 FFT, integer log2, pixel maps and dB-to-colour (host-testable) |
| `audio_adc.h` | TIM3 → ADC1 (288 kHz) → DMA capture, decimation in the DMA interrupt, frame extraction |
| `decimator.h` | 16:1 decimating filter (CIC + two halfbands), 288 → 18 kHz (host-testable) |
| `dso152_board.h` | Power latch, buttons, front-end (relay, CD4051 mux, AC/DC) |
| `dso152tft.h` | ST7789 parallel driver from dso152-breakout, plus hardware scroll and a fast row write |
| `clock.cpp` | 72 MHz system clock from the 8 MHz crystal (falls back to 64 MHz internal) |
| `tables.h` | Generated lookup tables |

## Tested so far

Working on a real DSO152:

- unlocking and flashing with an ST-Link V2
- the display: status lines, frequency scale and scrolling waterfall
- live audio from a mic module powered from the calibration terminal (PA0)
- battery power: on with the POWER button, off with a long press
- 72 MHz from the crystal (checked in the clock registers over SWD), so the
  sample rate and frequency axis are crystal-accurate
- 16x oversampling with the decimating filter: a much lower noise floor
  above 1 kHz, and no regulator tones in the picture (filter 15.5% CPU, no
  dropped frames at N1024 hop 128)
- pre-emphasis (hold MODE)

Not yet confirmed:

- **AC/DC polarity:** coupling is no longer on a button, and it's not
  confirmed that `kAcCoupled = true` really gives AC. To check, unplug the
  mic and connect the BNC centre to the calibration terminal (3.3 V DC) on
  the most sensitive range. With AC coupling the picture settles back to the
  normal noise floor; if the input is really DC-coupled it clips at the ADC
  rail and the picture goes completely black. In that case flip `kDcLevel` in
  `dso152_board.h`.
- **Log frequency axis:** checked by the host tests (octaves land at equal
  spacing, on the tick marks), not yet on the scope.

## Credits

- LCD driver and the SWD and pinout groundwork: David Given,
  [dso152-breakout](https://github.com/davidgiven/dso152-breakout) (CC0).
- Front-end pin map and range table: Atlan4,
  [DSO152-custom-firmware](https://github.com/Atlan4/DSO152-custom-firmware),
  which also has a redrawn
  [DSO152 schematic](https://github.com/Atlan4/DSO152-custom-firmware/blob/main/DSO152_schematics_en.pdf)
  and datasheets for the board's ICs.
- Everything else is CC0, like the original.
