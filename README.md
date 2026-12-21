# An FPGA-Based Delta-Sigma ADC Using LVDS Comparators Achieving 9.7 ENOB, with an Exploratory TDC-Augmented Architecture Extension

Master's Thesis project at NTNU implementing a Delta-Sigma ADC on the Intel Agilex 5 FPGA.

![FPGA Overview](FPGAOverview.png)

## Project Overview

This project implements a Delta-Sigma ADC on the AXE5000 development board as part of a Master's Thesis at NTNU.

There are two available architecture variants:

- **RC-Based ADC** (`rc_adc_top`): A robust, simplified architecture using a 1-bit feedback DAC and an external RC network. Measured 9.7 ENOB on hardware.
- **TDC-Based ADC** (`tdc_adc_top`): The same RC-LVDS loop plus a Time-to-Digital Converter that timestamps each comparator crossing and cancels the 1-bit quantisation error. This branch contains a rewrite that reaches 15.5 ENOB in simulation (RC: 12.0 under the same model) and is the **active design on this branch**. On hardware it beats the plain 1-bit loop by ~1.3 ENOB at 1 kHz (7.82 vs 6.51, with the DAC linearity correction) and matches it at 15 kHz (9.05 vs 9.01); see [Hardware results](#hardware-results).

## Key Specifications

- **Resolution**: 16-bit signed output (Q15 format)
- **Effective Number of Bits (ENOB)**: 9.7 bits (RC ADC, measured)
- **Sample Rate**: ~97.7 kSPS (50 MHz / 512 Decimation)
- **Input Voltage Range**: 0.2V - 1.3V
- **Tools Used**: Altera Quartus Prime Pro 26.3, Platform Designer

## Project Structure

- `sources/`: VHDL source files.
- `scripts/`: Python tools for monitoring and analysis.
- `adc_system/`: Platform Designer system integration (Agilex 5 GPIO/PLL).
- `testbench/`: VUnit testbenches.
- `run.py`: Simulation runner script.

## Operation Modes

The design supports two modes of operation, configurable in the top-level VHDL:

1.  **Stream Mode** (UART `S`):
    -   Continuously outputs conversion results over UART.
    -   Simple ASCII Hex format (e.g., `ABCD\n`).
    -   Visualized in real-time using `scripts/adc_monitor.py`.

2.  **Burst Mode (default after reset)**:
    -   Captures a high-speed buffer of samples (up to 128k) in internal block RAM.
    -   Allows for precise analysis of contiguous samples without UART bandwidth limitations.
    -   Built when `C_CAPTURE_ENABLED` is `true` in `axe5000_top.vhd` (the default).

UART commands (115200 baud):

| Key | Action |
| --- | ------ |
| `B` / `S` | Burst mode / stream mode |
| `C` / `D` | Start capture / dump the buffer (burst mode) |
| `0` / `1` | Full dump (128k) / short dump (last 4k) |
| `X` | Toggle the TDC correction (plain 1-bit output for A/B comparison) |
| `+` / `-` | TDC RC leak constant +/-32 (~1 %; reset restores `GC_TDC_LEAK_Q16`) |
| `P` | Toggle the polynomial DAC linearity correction |
| `[` / `]` | Correction coefficient a2 -/+16 (Q16) |
| `{` / `}` | Correction coefficient a3 -/+64 (Q16) |
| `T` | Toggle level-trigger mode |

The external [adc_evaluation_suite](https://github.com/Haakliv/adc_evaluation_suite) drives a
Siglent SDG6022X and captures bursts for SFDR/SINAD/ENOB, e.g.
`python cli.py sfdr --adc-type fpga --uart-port COM10 --freq 15000 --amplitude 1.0 --offset 0.65`.

## Configuration & Instantiation

The design uses `axe5000_top.vhd` as the top-level entry point. The default configuration on this branch uses the **TDC ADC** with burst capture enabled (burst mode after reset).

To enable advanced features, edit `sources/axe5000_top.vhd`:

### Switching to the RC ADC
Comment out the `tdc_adc_top` instance and uncomment the `rc_adc_top` instance block.

```vhdl
-- i_adc : entity work.tdc_adc_top ...
i_adc : entity work.rc_adc_top ...
```

### Disabling Burst Mode
Set `C_CAPTURE_ENABLED := false` in `axe5000_top.vhd` to drop the capture buffer; the ADC then only streams.

### DAC linearity correction
`poly_corrector` applies `y = x + a2 x^2 + a3 x^3` inside `tdc_adc_top`, between the EQ and the final
low-pass FIR. It must sit before the low-pass: after it, the DAC's harmonics above the pass band
are already filtered out and the correction would add them back (-48 dBc H2 at 15 kHz). The 1-bit DAC's pull-up
and pull-down resistances differ slightly, which in series with the feedback resistor bends the
transfer curve (mostly a 2nd harmonic). The defaults `C_POLY_A2_Q16 = -754` (-0.0115) and
`C_POLY_A3_Q16 = -1442` (-0.022) in `axe5000_top.vhd` were fitted on this board. Refit them by
fitting a2, a3 so that a low-frequency sine capture becomes a pure sine.

### Matching the integrator capacitor
`GC_TDC_LEAK_Q16` in `axe5000_top.vhd` must match the feedback RC (`lam = 20 ns / (R*C)`, times 2^16):
1311 for 1 kOhm / 1 nF, 2789 for 1 kOhm / 470 pF (current board), 5958 for 1 kOhm / 220 pF.

## Scripts

-   `adc_monitor.py`: Real-time UART monitor and plotter.
    -   Run: `python scripts/adc_monitor.py`
-   `tdc_monitor.py`: Diagnostic tool for the archived TDC design's monitor packets (not used by the rewrite).
-   `dsm_model.py`: Behavioural model of the RC and TDC modulators (ENOB, noise and overload studies).
-   `enob_analysis.py`: Sine-fit SINAD/ENOB of a recorded sample file.
-   `generate_coefficients.py`: Generates FIR filter coefficients.
-   `uart_cmd.py`: Command-line utility for FPGA control.

## Simulation

Simulations are managed via VUnit. `run.py` runs the unit tests and the unified `adc_top_tb`, where
both ADCs are driven by the same physical analog model (exact RC solution, comparator crossing
instants predicted to sub-ps, optional comparator noise and delay). Recorded samples are analysed
with a sine fit and the results are written to `vunit_out/enob_summary.txt`.

```bash
pip install vunit_hdl numpy
VUNIT_SIMULATOR=nvc python3 run.py -p 8        # or Questa: python run.py
```

Arguments:
- `-c`: Enable coverage.
- `-f`: Fast mode (no waveform visualization).

Simulated ENOB (15 kHz, 0.5 V amplitude, 1024 output samples at 97.656 kS/s):

| Configuration                              | RC ADC | TDC ADC |
| ------------------------------------------ | ------ | ------- |
| Ideal comparator                           | 12.0   | 15.5    |
| Coarse-only TDC (no delay line)            | -      | 13.0    |
| TDC correction disabled at run time        | -      | 12.0    |
| 0.5 mV comparator noise, 1 ns delay        | 11.5   | 13.1    |
| 1 kHz, 0.3 V amplitude                     | 8.2    | 14.4    |
| 1.28 V peak (near the DAC rail)            | 11.8   | 15.5    |
| Delay line 25 ps real, 40 ps assumed, auto-cal | -      | 15.5    |
| Delay line 25 ps real, 40 ps assumed, no auto-cal | -      | 14.9    |
| Non-uniform taps (every 8th tap 4x slower) | -      | 15.5    |
| DC error, 0.06 V to 1.24 V                 | < 11 mV | < 0.1 mV |

In hardware the comparator (LVDS receiver) input noise is expected to dominate. That noise is
sampled at each crossing and is not shaped. Behavioural model (`scripts/dsm_model.py`, thesis RC
values): 0.5 mV rms -> ~13.8 ENOB, 2 mV -> ~11.9, 6 mV -> ~10.3. The thesis RC measurement
(9.77 ENOB) implies <= ~6 mV rms of equivalent input noise from all sources.
The limit comes from the passive RC integrator: its leak lets low-frequency comparator noise
through almost unattenuated. In the model an active (op-amp) integrator raises the TDC result at
6 mV from ~10.4 to ~14 ENOB; lowering the output rate gains ~0.5 bit per doubling of `GC_DECIMATION`.

## TDC-Based ADC (`tdc_adc_top`)

Same first-order RC-LVDS loop as `rc_adc_top`, plus a TDC that timestamps every comparator
transition. Because the integrator state is exactly zero at a crossing, the crossing time gives the
integrator state at the end of each modulator period. The 1-bit quantisation error (and the RC-leak
non-linearity) is then cancelled before the CIC:

```
state:      s[n+1] = (1 - lam) s[n] + b[n] - y              b = +/-1 DAC level, lam = 20 ns / RC
estimate:   crossing in period n, remaining fraction rho:  s^[n+1] = (b[n] - y^) * rho
            no crossing:                                   s^[n+1] = (1 - lam) s^[n] + b[n] - y^
output:     v[n] = b[n] - s^[n+1] + (1 - lam) s^[n]          (~= y, y^ = IIR(v), alpha 2^-GC_YHAT_SHIFT)
```

TDC errors only enter as a first difference (first-order noise shaped) and constant timing offsets
cancel, so no start-up calibration or boot sequence is needed.

### Architecture
```
Comparator ─┬─> 2-FF sync ─> DAC reg (every 8th 400 MHz cycle) ─> DAC pin ─> RC ─> Comparator
            └─> tdc_quantizer (coarse edge + delay-line ones count) ─> state estimate ─> v[n]
                v[n] ─> CIC (50 MHz) ─> toggle CDC ─> FIR EQ ─> FIR LP ─> Output
```

**Clocking**: 400 MHz `clk_fast` (loop, TDC, crossing capture; modulator period = 8 cycles),
50 MHz `clk_dsm` from the same PLL (state estimate / correction and CIC, one modulator period per
cycle), 100 MHz `clk_sys` (FIR filters). CIC, EQ and LP run 4 bits wider than the output with a single final
rounding (three separate 16-bit roundings cost ~3 bits).

**Fine code**: the level and event come from the first registered tap. With `GC_TDL_ONES_COUNT`
(default) the fine code is the number of taps that already show the new level (a ones counter /
popcount). On Agilex 5 the carry lookahead makes taps arrive out of order within a LAB, so a leading
run (the alternative, majority-of-3 bubble filter) stops at the first out-of-order tap.

**Carry-chain mapping rules** (learned on hardware): each carry `sumout` must go straight into a
register in the same ALM. Any logic in between (an inverter, a `keep` attribute, a register with
power-up '1') stops the register from packing into the adder's ALM, and the routing skew then scrambles the taps.
Synthesis folds carry bits that are not sampled, so `GC_TDL_STRIDE` > 1 has no effect: every tap is one
ALM (~8 ps), i.e. ~280-300 taps per 2.5 ns cycle. `GC_TDL_LENGTH = 384` covers one cycle with margin.

**Automatic taps-per-cycle**: with `GC_TDL_AUTO_CAL` a quantile tracker estimates the number of taps
in one 2.5 ns cycle: +1 when a fine code lands above the estimate, -2^-5 otherwise, so it settles
near the top ~3% of the code distribution (ignoring the rare chatter tail). It starts at
`GC_TDL_TAPS_PER_CYCLE` (a lower bound). A sequential divider then updates the fine gain. No boot
calibration is needed.

**Generics**:
- `GC_DECIMATION`: CIC decimation ratio (512 -> 97.656 kS/s)
- `GC_TDL_LENGTH`: sampled delay-line taps (0 = coarse-only TDC, 2.5 ns, calibration free)
- `GC_TDL_STRIDE`: sample every Nth carry bit in hardware (no effect on Agilex 5, see above)
- `GC_TDL_ONES_COUNT`: fine code from a ones counter (default true) or the leading run
- `GC_TDL_TAPS_PER_CYCLE`: sampled taps per 2.5 ns; a lower bound when `GC_TDL_AUTO_CAL` is set
- `GC_TDL_AUTO_CAL`: track taps/cycle at run time (default true)
- `GC_YHAT_SHIFT`: input-estimate IIR shift (4; more robust close to the DAC rails than 3)
- `GC_LEAK_Q16`: RC leak factor `lam * 2^16` (1311 for 1 kOhm / 1 nF, 2789 for 470 pF)
- `GC_SIM_TAP_DELAY_PS`, `GC_SIM_WIDE_TAP_EVERY`: simulation-only delay line (keep 0 for synthesis)

**Status outputs** (for SignalTap): `tdc_taps_per_cycle` (measured sampled taps per 2.5 ns) and
`tdc_tdl_saturated` (the line is shorter than one cycle, so increase `GC_TDL_LENGTH`).

Runtime: `disable_tdc_contrib = '1'` (UART `X`) outputs the plain 1-bit stream for A/B comparison.

### Hardware characterisation

- **Signal Tap bring-up**: Program the `.sof` from the same build as [adc.stp](adc.stp). Apply a
  signal that produces comparator transitions (a floating input parks the loop at a rail with no
  crossings, so calibration cannot run), let calibration settle, then run the default immediate
  capture in Signal Tap. It samples on the 50 MHz `clk_dsm`, i.e. once per modulator period: the two
  status signals plus the last crossing of each period (`i_adc|d_flag`, `d_ph`, `d_fine`), enough
  for a fine-code histogram. Read `tdc_taps_per_cycle` as unsigned decimal: it starts at
  `GC_TDC_TAPS_PER_CYCLE` (64), and settles at ~280-300 on the AXE5000. Repeat the capture to check stability.
  `tdc_tdl_saturated` should stay at `0`; a `1` means a transition reached the end of the delay line
  and stays set until reset.
- **Taps per cycle / DNL**: read `tdc_taps_per_cycle` in SignalTap while a signal is applied. For a
  code-density test, apply an input asynchronous to the 400 MHz clock and histogram the fine code.
  Bin width is proportional to the count, and the wide bins show the LAB boundaries. Published
  numbers: Arria 10 carry chains are ~8-9 ps per bit with ~20 bits per LAB (Kuang & Wang,
  arXiv:1805.12390). Measured on the AXE5000: ~280-300 taps per 2.5 ns (~8 ps per ALM). Static
  timing gives the same per-tap delays (`get_path -from ANALOG_IN -to *i_tdc*sum_q[i]` in `quartus_sta`).
- **Carry-chain mapping**: in the Quartus Technology Map Viewer / Chip Planner, `i_tdc` should show
  arithmetic-mode ALMs in one contiguous LAB column. The fitter resource section should list them as
  arithmetic ALMs. A plausible taps/cycle reading is a sanity check, not proof of carry-chain
  mapping. If the line saturates or the count is implausible, inspect the fitted chain and its length.
- **Comparator noise**: on a spare LVDS pair, apply two RC-filtered DC levels and step one of them
  through the threshold in small steps (use a resistive divider). Count the fraction of '1's. An
  error-function fit of that S-curve gives the rms noise. In situ, apply a clean DC input (battery
  plus RC filter), measure the output rms with the TDC correction on and off (`X`), and compare with
  the model noise sweep.

### Hardware results

AXE5000 driven by a Siglent SDG6022X, 0.65 V offset, 131072-sample bursts at 97.656 kS/s.
Front end: input through R1 = 1 kOhm with 1 nF to GND at the comparator `+` pin (160 kHz input
low-pass), feedback 1 kOhm with C1 = 470 pF (`GC_TDC_LEAK_Q16 = 2789`). All settings are from the
same build, switched over UART: TDC correction `X`, DAC linearity correction `P`.

ENOB = (SINAD - 1.76) / 6.02 with SINAD including harmonics (adc_evaluation_suite with the
harmonics fix, mean of 3 runs, pass band to 39 kHz):

| Input | TDC + lin. corr. | TDC only | Lin. corr. only | Plain 1-bit loop |
| ----- | ---------------- | -------- | --------------- | ---------------- |
| 15 kHz, 1.0 Vpp | **9.05** | 9.03 | 8.85 | 9.01 |
| 1 kHz, 0.6 Vpp  | **7.82** | 7.48 | 6.64 | 6.51 |

| Input | THD: TDC + lin. corr. | TDC only | Lin. corr. only | Plain |
| ----- | --------------------- | -------- | --------------- | ----- |
| 15 kHz, 1.0 Vpp | -100 dBc | -100 dBc | -91 dBc | -90 dBc |
| 1 kHz, 0.6 Vpp  | -55.6 dBc | -50.0 dBc | -50.8 dBc | -47.2 dBc |

- The TDC gains ~1 ENOB at 1 kHz (it removes the plain loop's 10-30 kHz idle-tone noise and the
  RC-leak distortion). At 15 kHz the 15 kHz runs scatter by +-0.1-0.2 ENOB, so the modes are
  within the spread there.
- The 2nd harmonic (-52 dBc at 1 kHz) is the DAC driver's pull-up/pull-down mismatch. Raising the
  feedback resistor to 4.7 kOhm (100 pF) removed it (-85 dBc) but added noise and odd harmonics
  (net -0.3 to -0.6 ENOB), so the board stays at 1 kOhm / 470 pF and `poly_corrector` removes it
  digitally: +0.34 ENOB at 1 kHz with the TDC. The remaining 1 kHz THD is mostly H5 (-56 dBc),
  which is not a static non-linearity.
- With C1 = 1 nF the plain loop is about as good as with the TDC; with the smaller capacitor the
  1-bit loop's quantisation error grows and the TDC removes it.
- Earlier figures (and the old evaluation suite) excluded H2-H5 from SINAD, which reads 0.3-0.6
  ENOB higher at 1 kHz.

**What limits it**: a noise floor common to both modes, equivalent to ~12 mV rms at the
comparator in the model. It is not generator wideband noise (adding the 1 nF input capacitor changed
little) and not the DAC driver impedance (34 Ohm vs 40 Ohm series termination: no change). The DC
noise grows with input level, which points to noise on the bank 2A VCCIO that serves as the 1-bit
DAC reference. No I/O setting fixes that. A cleaner bank supply, or an external switch/buffer with
its own reference driving the feedback resistor, is the next step.

The previous TDC implementation is kept in `sources/archive/`.

## Getting Started

1.  **Build**: Open `axe5000_top.qpf` in Quartus Prime Pro 26.3 and compile.
2.  **Program**: Load the `.sof` file to the AXE5000 board.
3.  **Run**: Connect USB-UART and launch the monitor:
    ```bash
    python scripts/adc_monitor.py
    ```
