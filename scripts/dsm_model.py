#!/usr/bin/env python3
"""
Behavioural model of the RC-LVDS first-order continuous-time delta-sigma ADC with and
without TDC-based quantisation-noise cancellation.

The analog part is simulated exactly (RC node solved analytically between 400 MHz edges,
comparator crossing instants found by interpolation). The digital part mirrors the RTL:
  * 400 MHz fast clock, 8 fast cycles per 50 MHz modulator period
  * 2-FF comparator synchroniser, DAC register updated every 8th fast cycle from sync stage 2
  * TDC: coarse = fast-clock edge where the synchronised comparator changed,
         fine   = tapped-delay-line popcount (or mid-cycle if no TDL)
  * Correction (bipolar units, b = +/-1, y = input mapped to [-1, 1]):
        state:   sigma[n+1] = (1-lam)*sigma[n] + b[n] - y          (lam = T/tau)
        estimate sigma_hat from the last crossing (sigma = 0 at a crossing)
        output   v[n] = b[n] - sigma_hat[n+1] + (1-lam)*sigma_hat[n]
  * CIC sinc^3 (R=512) + 31-tap equaliser + 63-tap low-pass (Q1.15 coefficients from the VHDL)

Run:  python3 scripts/dsm_model.py
"""

import numpy as np
from numba import njit

from enob_analysis import sinad_enob

EQ_HALF = [27, 12, -49, -73, 84, 254, -43, -615, -270, 1122, 1180, -1574, -3385, 1238, 10654, 15644]
LP_HALF = [-13, 0, 21, 0, -38, 0, 61, 0, -94, 0, 138, 0, -197, 0, 274, 0, -375, 0, 508, 0, -686, 0, 934, 0,
           -1309, 0, 1953, 0, -3396, 0, 10403, 16400]


def sym(half):
    h = np.array(half[:-1] + [half[-1]] + half[-2::-1], dtype=float)
    return h / 32768.0


@njit(cache=True)
def simulate(n_periods, vin_dc, vin_amp, vin_freq, noise_rms, comp_delay, tap_delay,
             tau, vdd, lam_est, yhat_shift, seed, time_offset, cross_mode=0, exact=0, P=8):
    T = 2.5e-9
    np.random.seed(seed)
    decay = np.exp(-T / tau)

    b_out = np.zeros(n_periods)
    v_out = np.zeros(n_periods)

    vint = vin_dc
    dac = 0
    # comparator output: pending transition buffer (time, value)
    pend_t = np.zeros(64)
    pend_v = np.zeros(64, dtype=np.int64)
    p_head = 0
    p_tail = 0
    comp_out = 0
    comp_state_analog = 1 if vin_dc > vint else 0

    s0 = 0
    s1 = 0
    sig_hat = 0.0
    yhat = 0.0
    cross_flag = 0
    cross_rho = 0.0
    cross_sum = 0.0
    cross_cnt = 0
    e_prev = vin_dc - vint

    t = 0.0
    for n in range(n_periods):
        for j in range(1, P + 1):
            # --- analog interval (t, t+T] with dac constant -------------------------------
            t_new = t + T
            vd = vdd * dac
            vint_new = vd + (vint - vd) * decay
            vin_new = vin_dc + vin_amp * np.sin(2 * np.pi * vin_freq * t_new)
            if noise_rms > 0:
                vin_new += noise_rms * np.random.randn()
            e_new = vin_new - vint_new
            new_state = 1 if e_new > 0 else 0
            if new_state != comp_state_analog:
                frac = e_prev / (e_prev - e_new)
                tc = t + frac * T
                pend_t[p_tail % 64] = tc + comp_delay
                pend_v[p_tail % 64] = new_state
                p_tail += 1
                comp_state_analog = new_state
            e_prev = e_new
            vint = vint_new
            t = t_new

            # --- comparator output at edge t (apply pending transitions) ------------------
            last_tr_time = -1.0
            while p_head < p_tail and pend_t[p_head % 64] <= t:
                comp_out = pend_v[p_head % 64]
                last_tr_time = pend_t[p_head % 64]
                p_head += 1

            # --- digital edge ------------------------------------------------------------
            # TDC: a change seen by stage 0 at this edge -> crossing in (t-T, t]
            if comp_out != s0:
                if tap_delay > 0 and last_tr_time >= 0:
                    age = t - last_tr_time
                    taps = np.floor(age / tap_delay)
                    f = (taps + 0.5) * tap_delay / T
                    if f > 1.0:
                        f = 1.0
                else:
                    f = 0.5
                r = (P - j + f) / P + time_offset
                if cross_mode == 1 and cross_flag == 1:
                    pass  # keep first crossing
                elif cross_mode == 2:
                    cross_sum += r
                    cross_cnt += 1
                    cross_rho = cross_sum / cross_cnt
                else:
                    cross_rho = r
                cross_flag = 1

            dac_next = dac
            if j == P:
                dac_next = s1
            s1 = s0
            s0 = comp_out
            if j == P:
                # period n complete: dac was applied during the whole period
                b = 2.0 * dac - 1.0
                if exact == 1:
                    a = np.exp(-lam_est)
                    g = (1.0 - a) / lam_est
                    if cross_flag == 1:
                        sig_next = (b - yhat) * (1.0 - np.exp(-lam_est * cross_rho)) / lam_est
                    else:
                        sig_next = a * sig_hat + (b - yhat) * g
                    v = b - (sig_next - a * sig_hat) / g
                else:
                    if cross_flag == 1:
                        sig_next = (b - yhat) * cross_rho
                    else:
                        sig_next = (1.0 - lam_est) * sig_hat + b - yhat
                    v = b - sig_next + (1.0 - lam_est) * sig_hat
                sig_hat = sig_next
                if yhat_shift > 0:
                    yhat += (v - yhat) / (2.0 ** yhat_shift)
                b_out[n] = b
                v_out[n] = v
                cross_flag = 0
                cross_sum = 0.0
                cross_cnt = 0
                dac = dac_next
    return b_out, v_out


def decimate(x, R=512):
    """sinc^3 CIC (exact, unity DC gain) followed by EQ and LP FIRs."""
    c = np.cumsum(np.cumsum(np.cumsum(x)))
    d = c[R - 1::R]
    for _ in range(3):
        d = np.diff(d, prepend=0.0)
    d = d / R ** 3
    y = np.convolve(d, sym(EQ_HALF))[:len(d)]
    y = np.convolve(y, sym(LP_HALF))[:len(d)]
    return y


def run(label, n_out=4096, skip=150, R=512, **kw):
    params = dict(vin_dc=0.65, vin_amp=0.5, vin_freq=0.0, noise_rms=0.0, comp_delay=0.0, tap_delay=0.0,
                  tau=1e-6, vdd=1.3, lam_est=0.02, yhat_shift=3, seed=1, time_offset=0.0, cross_mode=0, exact=0, P=8)
    params.update(kw)
    fs = 400e6 / params["P"] / R
    n_tot = n_out + skip
    if params["vin_freq"] == 0.0:
        k = 629  # ~15 kHz (as in the thesis)
        params["vin_freq"] = k * fs / n_out * (1 + 0.0007)
    b, v = simulate(n_tot * R, params["vin_dc"], params["vin_amp"], params["vin_freq"], params["noise_rms"],
                    params["comp_delay"], params["tap_delay"], params["tau"], params["vdd"], params["lam_est"],
                    params["yhat_shift"], params["seed"], params["time_offset"],
                    params["cross_mode"], params["exact"], params["P"])
    yr = decimate(b, R)[skip:]
    yt = decimate(v, R)[skip:]
    rr = sinad_enob(yr, fs)
    rt = sinad_enob(yt, fs)
    print(f"{label:42s} RC: ENOB={rr['enob']:5.2f}  TDC: ENOB={rt['enob']:5.2f}  (f={rr['freq_hz']:.0f} Hz)")
    return rr, rt


if __name__ == "__main__":
    run("ideal, coarse-only TDC")
    run("ideal, TDL 40 ps taps", tap_delay=40e-12)
    run("ideal, TDL 40ps, no leak correction", tap_delay=40e-12, lam_est=0.0)
    run("TDL 40ps, comp delay 1.5 ns", tap_delay=40e-12, comp_delay=1.5e-9)
    run("TDL 40ps, 0.5 mV comp noise", tap_delay=40e-12, noise_rms=0.5e-3)
    run("TDL 40ps, 2 mV comp noise", tap_delay=40e-12, noise_rms=2e-3)
    run("coarse-only, 2 mV comp noise", noise_rms=2e-3)
    run("TDL 40ps, tau=1.2us (RC tol)", tap_delay=40e-12, tau=1.2e-6)
    run("TDL 40ps, DC-ish 0.3V amp 1kHz", tap_delay=40e-12, vin_amp=0.3, vin_freq=1001.0)
