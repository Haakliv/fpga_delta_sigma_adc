# TDC ADC design (`tdc_adc_top`)

## Principle

The modulator is a first-order loop. The comparator compares the input with the RC-filtered DAC
output, and the DAC follows the comparator once per modulator period (20 ns). The integrator state
is exactly zero at the moment the comparator switches. So if we know when the switch happened, we
know the integrator state at the end of the period, and we can cancel the 1-bit quantisation error
(and the leak of the passive RC) before decimation:

```
state:     s[n+1] = (1 - lam) s[n] + b[n] - y             b = +/-1 DAC level, lam = 20 ns / RC
estimate:  crossing in period n, remaining fraction rho:  s^[n+1] = (b[n] - y^) * rho
           no crossing:                                   s^[n+1] = (1 - lam) s^[n] + b[n] - y^
output:    v[n] = b[n] - s^[n+1] + (1 - lam) s^[n]         (~= y; y^ = IIR(v), alpha = 2^-GC_YHAT_SHIFT)
```

Timing errors only enter as a first difference, so they are noise shaped. Constant timing offsets
cancel, so no start-up calibration is needed.

## Signal chain

```
comparator -> 2-FF sync -> DAC register (every 8th 400 MHz cycle) -> DAC pin -> RC -> comparator
comparator -> tdc_quantizer (coarse cycle + delay-line fine time) -> state estimate -> v[n]
v[n] -> CIC sinc^3 /512 (50 MHz) -> clock crossing -> FIR EQ -> poly_corrector -> FIR LP -> Q15 output
```

The loop and the TDC run at 400 MHz, so a modulator period is 8 cycles. The state estimate and the
CIC run at 50 MHz from the same PLL (one period per cycle), and the FIRs at 100 MHz. The filters
carry 4 extra fraction bits and round once at the output; rounding to 16 bits after each stage
costs about 3 bits.

## Delay line

`tdc_quantizer` samples a carry chain at 400 MHz to find where in the 2.5 ns cycle the comparator
switched. What it took to make that work on Agilex 5:

- Each carry output has to go straight into a register in the same ALM. Anything in between (an
  inverter, a `keep` attribute, a register with power-up value '1') stops the register from being
  packed into the adder's ALM, and the extra routing scrambles the tap order.
- Even then the taps are not in order within a LAB, because of the carry lookahead. The fine code
  is therefore the number of taps that have switched (a ones count), not the position of the edge.
  A leading-run decoder is still available (`GC_TDL_ONES_COUNT => false`) but stops at the first
  out-of-order tap.
- Every tap is one ALM, about 8 ps, so a 2.5 ns cycle is 280-300 taps. Synthesis removes carry
  bits that are not sampled, so `GC_TDL_STRIDE` has no effect. The default length of 384 taps
  covers a cycle with margin. Chains longer than about 46 LABs are split through general routing.
- The number of taps per cycle drifts with voltage and temperature, so it is tracked at run time.
  A quantile tracker settles near the top 3 % of the fine codes, which ignores the rare extra-long
  codes caused by comparator chatter. A divider turns it into the fine-code gain.

## DAC linearity correction

The DAC pin's pull-up and pull-down resistances are not quite equal. In series with the 1 kOhm
feedback resistor this bends the transfer curve, mainly as a 2nd harmonic (-52 dBc at 1 kHz).
`poly_corrector` computes `y = x + a2 x^2 + a3 x^3` between the EQ and the low-pass FIR.

It has to sit before the low-pass. After the low-pass, the DAC's harmonics above the pass band
have already been filtered out, and the correction would create new ones (a -48 dBc 2nd harmonic
for a 15 kHz tone).

To refit the coefficients for another board, capture a 1 kHz tone with the correction off (`P`).
Then fit a2 and a3 so that `x + a2 x^2 + a3 x^3` (x scaled to +/-1) is as close as possible to a
pure sine. Put them in `C_POLY_A2_Q16` / `C_POLY_A3_Q16` as `round(a * 65536)`. On this board,
fits from different captures agreed to about +/-0.001 (a2 = -0.0115, a3 = -0.022).

## Generics

| Generic                  | Default | Meaning |
| ------------------------ | ------- | ------- |
| `GC_DECIMATION`          | 512     | CIC decimation (97.656 kS/s output) |
| `GC_TDL_LENGTH`          | 384     | Delay-line taps (0 = coarse-only TDC, 2.5 ns resolution) |
| `GC_TDL_TAPS_PER_CYCLE`  | 64      | Initial taps per cycle; lower bound for the tracker |
| `GC_TDL_AUTO_CAL`        | true    | Track taps per cycle at run time |
| `GC_TDL_ONES_COUNT`      | true    | Ones-count fine code (else leading run) |
| `GC_TDL_STRIDE`          | 2       | Carry bits per tap (no effect on Agilex 5) |
| `GC_YHAT_SHIFT`          | 4       | Input-estimate IIR shift |
| `GC_LEAK_Q16`            | 2789    | `round(65536 * 20 ns / RC)`; reset value of the run-time leak |
| `GC_SIM_TAP_DELAY_PS`, `GC_SIM_WIDE_TAP_EVERY` | 0 | Simulation-only delay line model |

The defaults listed are the values set in `axe5000_top.vhd`.

## Debugging on hardware

- SignalTap ([adc.stp](../adc.stp)) samples once per modulator period: `tdc_taps_per_cycle`,
  `tdc_tdl_saturated` and the last crossing of each period (`i_adc|d_flag`, `d_ph`, `d_fine`).
  Apply a signal first; a floating input parks the loop at a rail with no crossings.
  `tdc_taps_per_cycle` should settle at 280-300, and `tdc_tdl_saturated` should stay 0.
- A histogram of `d_fine` with an input that is asynchronous to the clock shows the tap widths
  (code density test). `quartus_sta` gives the same per-tap delays:
  `get_path -from ANALOG_IN -to *i_tdc*sum_q[i]`.
- In the Chip Planner, `i_tdc` should be one contiguous column of arithmetic-mode ALMs.
