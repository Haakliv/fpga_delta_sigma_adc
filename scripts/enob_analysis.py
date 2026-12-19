#!/usr/bin/env python3
"""
ENOB / SINAD estimation for a captured sine-wave record (IEEE 1241 style 4-parameter sine fit).

Usage as a script:
    python3 scripts/enob_analysis.py <samples.txt> [--fs 97656.25] [--skip 200]

The file contains one signed integer (Q1.15 ADC output code) per line.
"""

import argparse
import sys

import numpy as np


def sine_fit(x, fs, f0_guess=None, iterations=20):
    """Four-parameter least-squares sine fit. Returns (fit, amplitude, frequency)."""
    n = np.arange(len(x)) / fs
    if f0_guess is None:
        win = np.hanning(len(x))
        spec = np.abs(np.fft.rfft((x - np.mean(x)) * win))
        k = int(np.argmax(spec[1:]) + 1)
        # Parabolic interpolation of the peak bin
        if 1 <= k < len(spec) - 1:
            a, b, c = np.log(spec[k - 1:k + 2] + 1e-30)
            k = k + 0.5 * (a - c) / (a - 2 * b + c)
        f0_guess = k * fs / len(x)
    f0 = f0_guess
    for _ in range(iterations):
        w = 2 * np.pi * f0
        a_mat = np.column_stack([np.cos(w * n), np.sin(w * n), np.ones_like(n)])
        p, *_ = np.linalg.lstsq(a_mat, x, rcond=None)
        # Linearised frequency update
        d_mat = np.column_stack([a_mat, -p[0] * n * np.sin(w * n) + p[1] * n * np.cos(w * n)])
        q, *_ = np.linalg.lstsq(d_mat, x, rcond=None)
        f0 = f0 + q[3] / (2 * np.pi)
    w = 2 * np.pi * f0
    a_mat = np.column_stack([np.cos(w * n), np.sin(w * n), np.ones_like(n)])
    p, *_ = np.linalg.lstsq(a_mat, x, rcond=None)
    return a_mat @ p, float(np.hypot(p[0], p[1])), f0


def sinad_enob(x, fs, f0_guess=None):
    """Return dict with SINAD (dB), ENOB (bits), amplitude and fitted frequency."""
    x = np.asarray(x, dtype=float)
    fit, amp, f0 = sine_fit(x, fs, f0_guess)
    resid = x - fit
    sinad = 20 * np.log10((amp / np.sqrt(2)) / np.std(resid))
    return {
        "sinad_db": sinad,
        "enob": (sinad - 1.76) / 6.02,
        "amplitude": amp,
        "freq_hz": f0,
        "noise_rms": float(np.std(resid)),
        "mean": float(np.mean(x)),
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("file")
    ap.add_argument("--fs", type=float, default=50e6 / 512)
    ap.add_argument("--skip", type=int, default=200, help="settling samples to discard")
    args = ap.parse_args()

    data = np.loadtxt(args.file, dtype=float)
    data = data[args.skip:]
    if len(data) < 64:
        print(f"Not enough samples ({len(data)})")
        sys.exit(1)
    r = sinad_enob(data, args.fs)
    print(f"N={len(data)}  f0={r['freq_hz']:.1f} Hz  amp={r['amplitude']:.1f} LSB  "
          f"noise={r['noise_rms']:.2f} LSB rms  SINAD={r['sinad_db']:.2f} dB  ENOB={r['enob']:.2f} bits")


if __name__ == "__main__":
    main()
