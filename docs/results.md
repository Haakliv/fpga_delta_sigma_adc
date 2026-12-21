# Results

## Hardware

Setup: AXE5000 board, Siglent SDG6022X generator, 0.65 V offset, 131072-sample captures, mean of
three runs. ENOB = (SINAD - 1.76) / 6.02, with SINAD counting noise and harmonics up to 39 kHz.

Front end:

```
input --R1 1k--+-- LVDS +                DAC pin --R3 1k--+-- LVDS -
               +-- 1 nF -- GND                            +-- C1 470 pF -- GND
```

All four columns use the same bitstream, switched over UART (`X` for the TDC, `P` for the
linearity correction):

| Input           |        | TDC + lin. corr. | TDC only  | Lin. corr. only | Plain loop |
| --------------- | ------ | ---------------- | --------- | --------------- | ---------- |
| 1 kHz, 0.6 Vpp  | ENOB   | 7.82             | 7.48      | 6.64            | 6.51       |
|                 | THD    | -55.6 dBc        | -50.0 dBc | -50.8 dBc       | -47.2 dBc  |
| 15 kHz, 1.0 Vpp | ENOB   | 9.05             | 9.03      | 8.85            | 9.01       |
|                 | THD    | -100 dBc         | -100 dBc  | -91 dBc         | -90 dBc    |

At 1 kHz the TDC adds about 1 ENOB, by removing the plain loop's idle tones (10-30 kHz) and the
distortion from the RC leak. The linearity correction adds another 0.34 ENOB by removing the
2nd harmonic. Most of the remaining 1 kHz distortion is a 5th harmonic at -56 dBc, which a fixed
polynomial cannot remove. At 15 kHz the harmonics fall outside the output filter, and the
variants are within the run-to-run spread of 0.1-0.2 ENOB.

The integrator capacitor matters. With C1 = 1 nF the plain loop is about as good as the TDC
version. With 470 pF the plain loop's quantisation error is larger and the TDC removes it.

### Comparison with the thesis

The thesis measured 9.77 ENOB with the plain loop on `main` (15 kHz, 1.1 Vpp at 0.75 V,
C1 = 1 nF, no input capacitor). The measurements above use a different setup: C1 = 470 pF, the 1 nF
input capacitor, a smaller tone at a lower offset, and the TDC branch's plain mode rather than
`rc_adc_top`. Recomputing the thesis capture with the metric above still gives 9.77, because at
15 kHz the harmonics are filtered out either way.

### What limits it

Both variants hit the same noise floor: about 57 dB SNR at 15 kHz. In the behavioural model
(`scripts/dsm_model.py`) that corresponds to about 12 mV rms of noise at the comparator. With a DC
input, the noise grows with the input level. That points to the I/O bank supply, which is also the
1-bit DAC's reference voltage. A cleaner supply for that bank, or an external switch with its own
reference driving R3, would be the next thing to try.

Things that were tried and did not help (or not enough):

| Change | Effect |
| ------ | ------ |
| 1 nF from the LVDS + input to ground (input low-pass) | small gain at 15 kHz; kept |
| DAC pin 34 Ohm instead of 40 Ohm series termination | no change; kept |
| Running the laptop on battery (ground loop check) | no change |
| R3 / C1 = 4.7 kOhm / 100 pF to reduce the DAC mismatch | 2nd harmonic gone, but more noise and odd harmonics; worse overall |
| Leak constant from -14 % to +2 % | < 0.1 ENOB |
| Correcting a per-transition DAC error, v[n] -= k (b[n] xor b[n-1]) | +0.03 ENOB at best, within noise; removed |

Older figures, and versions of adc_evaluation_suite before the `fix/sinad-include-harmonics`
change, left the 2nd to 5th harmonics out of SINAD. That reads up to 0.6 ENOB too high at 1 kHz.

## Simulation

`adc_top_tb` drives both ADCs with the same analog model: an exact RC solution, comparator crossing
times to sub-picosecond accuracy, and optional comparator noise and delay. ENOB comes from a sine
fit of 1024 output samples, at 15 kHz and 0.5 V amplitude unless stated otherwise.

| Configuration                                     | Plain loop | TDC ADC  |
| ------------------------------------------------- | ---------- | -------- |
| Ideal comparator                                  | 12.0       | 15.5     |
| Coarse-only TDC (no delay line)                   | -          | 13.0     |
| TDC correction disabled at run time               | -          | 12.0     |
| 0.5 mV comparator noise, 1 ns delay               | 11.5       | 13.1     |
| 1 kHz, 0.3 V amplitude                            | 8.2        | 14.4     |
| 1.28 V peak (near the DAC rail)                   | 11.8       | 15.5     |
| Delay line 25 ps real, 40 ps assumed, tracking on | -          | 15.5     |
| Same, tracking off                                | -          | 14.9     |
| Non-uniform taps (every 8th tap 4x slower)        | -          | 15.5     |
| DC error, 0.06 V to 1.24 V                        | < 11 mV    | < 0.1 mV |

The gap to the hardware is the noise floor. Comparator noise is sampled at every crossing and not
noise shaped. Also, the passive integrator's leak lets low-frequency noise through. In the model,
an op-amp integrator would raise the TDC result at 6 mV of noise from about 10.4 to 14 ENOB.
Doubling `GC_DECIMATION` gains up to about 0.5 bit, at half the bandwidth.
