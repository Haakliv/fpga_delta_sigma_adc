# An FPGA-Based Delta-Sigma ADC Using LVDS Comparators Achieving 9.7 ENOB, with an Exploratory TDC-Augmented Architecture Extension

Master's thesis project at NTNU: a delta-sigma ADC built almost entirely inside an Intel Agilex 5
FPGA. An LVDS input pair acts as the comparator, an output pin is the 1-bit DAC, and the only
external parts are a few resistors and capacitors.

![FPGA Overview](FPGAOverview.png)

The ADC is a first-order delta-sigma modulator: the comparator compares the input with the
RC-filtered DAC output, and the DAC follows the comparator at 50 MHz. A CIC and two FIR
filters decimate the bit stream to 16-bit samples at 97.7 kS/s.

## Thesis results

The thesis design is the plain 1-bit loop (`rc_adc_top`, the default on `main`). Measured on the
AXE5000 board with a 1 kOhm / 1 nF integrator and a Siglent SDG6022X generator:

| Measurement                     | Result                               |
| ------------------------------- | ------------------------------------ |
| ENOB, 15 kHz, 1.1 Vpp at 0.75 V | 9.77 (SINAD 60.6 dB)                 |
| -3 dB bandwidth                 | 20.4 kHz                             |
| Gain error / offset             | 0.58 % / -6.6 mV                     |
| INL, 0.2-1.3 V                  | 1030 ppm FS typical, 3740 ppm FS max |
| Settling time / group delay     | 154 us / 1.42 ms                     |

## TDC extension (this branch)

This branch adds a second variant, `tdc_adc_top`, which is the default here. It uses a
time-to-digital converter (TDC) built from the FPGA's carry chains to measure when the comparator
switches within each clock cycle. From that timing it cancels most of the 1-bit quantisation
error. It also corrects a small non-linearity of the 1-bit DAC.

These results come from a different setup from the thesis: a 470 pF integrator capacitor, an
extra 1 nF input filter capacitor, and different test tones. Both columns use the same bitstream;
the TDC can be switched off at run time.

| Input                     | TDC ADC   | Plain 1-bit loop |
| ------------------------- | --------- | ---------------- |
| 1 kHz, 0.6 Vpp at 0.65 V  | 7.82 ENOB | 6.51 ENOB        |
| 15 kHz, 1.0 Vpp at 0.65 V | 9.05 ENOB | 9.01 ENOB        |

The TDC helps most at low frequencies, where the plain loop suffers from idle tones and
distortion. At 15 kHz both variants hit the same noise floor. In simulation the TDC ADC reaches
15.5 ENOB against 12.0 for the plain loop. On hardware the noise floor most likely comes from the
FPGA's I/O supply, which is also the 1-bit DAC's reference. See [docs/results.md](docs/results.md)
for the full measurements, what limits them, and what was tried.

## Getting started

Requirements: AXE5000 board, Quartus Prime Pro 26.3, Python 3 with VUnit and nvc (or Questa)
for simulation.

```bash
# Build and program
quartus_sh --flow compile axe5000_top -c axe5000_top
quartus_pgm -c 1 -m JTAG -o "p;axe5000_top.sof"

# Simulate
pip install vunit_hdl numpy
VUNIT_SIMULATOR=nvc python run.py -p 8
```

The board talks over the USB UART at 115200 baud. It starts in burst mode: `C` captures 128k
samples to block RAM and `D` dumps them. `S` switches to streaming, which
`scripts/adc_monitor.py` plots live. Sine-wave tests (SFDR, THD, ENOB) are run with
[adc_evaluation_suite](https://github.com/Haakliv/adc_evaluation_suite) and a Siglent SDG6022X:

```bash
python cli.py sfdr --adc-type fpga --uart-port COM10 --runs 3 --freq 1000 --amplitude 0.6 --offset 0.65
```

Other UART commands:

| Key       | Action                                                   |
| --------- | -------------------------------------------------------- |
| `X`       | TDC correction on/off (off = plain 1-bit loop)           |
| `P`       | DAC linearity correction on/off                          |
| `[` / `]` | Linearity coefficient a2 down/up                         |
| `{` / `}` | Linearity coefficient a3 down/up                         |
| `+` / `-` | TDC integrator leak constant up/down                     |
| `0` / `1` | Full dump / last 4k samples only                         |
| `T`       | Level-trigger mode on/off                                |

## Configuration

The settings are in `sources/axe5000_top.vhd`:

- **Integrator capacitor**: `GC_TDC_LEAK_Q16` must match the feedback RC:
  `round(65536 * 20 ns / (R * C))`, i.e. 2789 for 1 kOhm / 470 pF and 1311 for 1 kOhm / 1 nF.
- **DAC linearity**: `C_POLY_A2_Q16` and `C_POLY_A3_Q16` were fitted on this board. See
  [docs/tdc_adc.md](docs/tdc_adc.md) for how to refit them.
- **RC ADC**: swap the `tdc_adc_top` instance for the commented-out `rc_adc_top` instance.
- **Capture buffer**: `C_CAPTURE_ENABLED`.

## Repository layout

```
sources/      VHDL (top level, ADCs, TDC, CIC and FIR filters, UART); archive/ has the old TDC
testbench/    VUnit testbenches, run with run.py
adc_system/   Platform Designer system (PLL, LVDS input, UART)
scripts/      monitor, behavioural model (dsm_model.py), ENOB analysis, FIR coefficient generator
docs/         TDC ADC design notes and detailed results
```
