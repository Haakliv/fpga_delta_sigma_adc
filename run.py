#!/usr/bin/env python3
"""
VUnit run script for the FPGA delta-sigma ADC testbenches.

Works with Questa/ModelSim and nvc (and other VUnit-supported VHDL-2008 simulators).

Flags (removed before VUnit parses argv):
  -c       enable code coverage (Questa only)
  -f       fast mode, no +acc waveform visibility (Questa only)

ADC testbench configurations write the recorded output samples to
<vunit_out>/.../samples.txt; the post_check hook computes ENOB with a sine fit
(scripts/enob_analysis.py) and fails the test if it is below the configured minimum.
Results are collected in vunit_out/enob_summary.txt.
"""

import sys
from pathlib import Path
from subprocess import run

import numpy as np
from vunit import VUnit

ROOT = Path(__file__).parent
sys.path.insert(0, str(ROOT / "scripts"))
from enob_analysis import sinad_enob  # noqa: E402

enable_cov = "-c" in sys.argv
if enable_cov:
    sys.argv.remove("-c")
fast_mode = "-f" in sys.argv or "--fast" in sys.argv
for flag in ("-f", "--fast"):
    if flag in sys.argv:
        sys.argv.remove(flag)

vu = VUnit.from_argv(compile_builtins=False)
vu.add_vhdl_builtins()

lib = vu.add_library("fpga_lib")
source_files = []
for fname in [
    "clk_rst_pkg.vhd",
    "dsp_utils_pkg.vhd",
    "cic_sinc3_decimator.vhd",
    "fir_equalizer.vhd",
    "fir_lowpass.vhd",
    "uart_sample_streamer.vhd",
    "adc_capture.vhd",
    "tdc_quantizer.vhd",
    "tdc_adc_top.vhd",
    "rc_adc_top.vhd",
    "poly_corrector.vhd",
]:
    source_files.append(lib.add_source_file(ROOT / "sources" / fname))

for tb in [
    "clk_rst_tb_pkg.vhd",
    "dsp_utils_pkg_tb.vhd",
    "cic_sinc3_decimator_tb.vhd",
    "fir_equalizer_tb.vhd",
    "fir_lowpass_tb.vhd",
    "tdc_quantizer_tb.vhd",
    "poly_corrector_tb.vhd",
    "adc_top_tb.vhd",
]:
    lib.add_source_file(ROOT / "testbench" / tb)

# Questa / ModelSim options
vu.set_compile_option("modelsim.vcom_flags", ["-2008", "-explicit"])
vsim_flags = ["-t", "ps"] if enable_cov else ["-t", "fs"]
if not fast_mode and not enable_cov:
    vsim_flags.append("-voptargs=+acc")
vu.set_sim_option("modelsim.vsim_flags", vsim_flags)
if enable_cov:
    for sf in source_files:
        sf.set_compile_option("modelsim.vcom_flags", ["-2008", "-explicit", "+cover=bs"])
    lib.set_sim_option("enable_coverage", True)

FS_OUT = 50e6 / 512
SUMMARY = ROOT / "vunit_out" / "enob_summary.txt"


def make_post_check(name, min_enob):
    def post_check(output_path):
        f = Path(output_path) / "samples.txt"
        if not f.exists():
            print(f"[{name}] no samples.txt")
            return False
        data = np.loadtxt(f)
        r = sinad_enob(data, FS_OUT)
        line = (f"{name:34s} N={len(data):5d} amp={r['amplitude']:8.1f} noise={r['noise_rms']:7.3f} LSB "
                f"SINAD={r['sinad_db']:6.2f} dB ENOB={r['enob']:5.2f}")
        print(line)
        SUMMARY.parent.mkdir(parents=True, exist_ok=True)
        with open(SUMMARY, "a") as fh:
            fh.write(line + "\n")
        return bool(r["enob"] >= min_enob)
    return post_check


# Both TDC fine-code decoders (ones counter is the default in hardware)
q_tb = lib.test_bench("tdc_quantizer_tb")
for ones in (True, False):
    q_tb.add_config(name="ones_count" if ones else "leading_run", generics=dict(GC_ONES_COUNT=ones))

adc_tb = lib.test_bench("adc_top_tb")
test = adc_tb.test("adc_test")

# --- Sine (15 kHz as in the thesis hardware test, 0.5 V amplitude around 0.65 V): RC vs TDC under identical analog model ---
SINE = dict(GC_SIGNAL_TYPE=0, GC_VIN_DC=0.65, GC_VIN_AMP=0.5, GC_VIN_FREQ_HZ=15000.3)
sine_cfgs = [
    # name, generics, minimum ENOB
    ("rc_sine", dict(GC_ADC_TYPE="rc"), 11.0),
    ("tdc_sine_correction_off", dict(GC_ADC_TYPE="tdc", GC_DISABLE_TDC=True), 11.0),
    ("tdc_sine_coarse_only", dict(GC_ADC_TYPE="tdc", GC_TDL_LENGTH=0), 12.5),
    ("tdc_sine", dict(GC_ADC_TYPE="tdc"), 15.0),
    ("rc_sine_noise", dict(GC_ADC_TYPE="rc", GC_COMP_NOISE_UV=500.0, GC_COMP_DELAY_PS=1000), 10.5),
    ("tdc_sine_noise", dict(GC_ADC_TYPE="tdc", GC_COMP_NOISE_UV=500.0, GC_COMP_DELAY_PS=1000), 13.0),
    # Delay line assumed 40 ps/tap (62 taps/cycle), actual 25 ps (100 taps/cycle)
    ("tdc_sine_tdl_autocal", dict(GC_ADC_TYPE="tdc", GC_TDL_TAP_PS=25, GC_TDL_TAP_PS_DUT=40), 15.0),
    ("tdc_sine_tdl_miscal_no_autocal", dict(GC_ADC_TYPE="tdc", GC_TDL_TAP_PS=25, GC_TDL_TAP_PS_DUT=40,
                                            GC_TDL_AUTO_CAL=False), 13.0),
    # Ultra-wide bin every 8th tap (typical of carry chains crossing LAB boundaries)
    ("tdc_sine_tdl_nonuniform", dict(GC_ADC_TYPE="tdc", GC_TDL_TAP_PS=20, GC_TDL_TAP_PS_DUT=30,
                                     GC_TDL_WIDE_EVERY=8), 14.0),
    ("rc_sine_1khz", dict(GC_ADC_TYPE="rc", GC_VIN_FREQ_HZ=1000.0, GC_VIN_AMP=0.3), 7.0),
    ("tdc_sine_1khz", dict(GC_ADC_TYPE="tdc", GC_VIN_FREQ_HZ=1000.0, GC_VIN_AMP=0.3), 14.0),
    # Peak at 1.28 V, 20 mV below the DAC rail (1.3 V)
    ("rc_sine_near_rail", dict(GC_ADC_TYPE="rc", GC_VIN_DC=0.75, GC_VIN_AMP=0.53), 10.5),
    ("tdc_sine_near_rail", dict(GC_ADC_TYPE="tdc", GC_VIN_DC=0.75, GC_VIN_AMP=0.53), 13.0),
    # Integrator 1 kOhm / 220 pF (tau 0.22 us): coarser 1-bit steps, so the RC loop loses and the TDC gains
    ("rc_sine_tau220", dict(GC_ADC_TYPE="rc", GC_TAU_NS=220), 10.5),
    ("tdc_sine_tau220", dict(GC_ADC_TYPE="tdc", GC_TAU_NS=220), 14.5),
    ("rc_sine_noise_tau220", dict(GC_ADC_TYPE="rc", GC_TAU_NS=220, GC_COMP_NOISE_UV=500.0, GC_COMP_DELAY_PS=1000), 9.5),
    ("tdc_sine_noise_tau220", dict(GC_ADC_TYPE="tdc", GC_TAU_NS=220, GC_COMP_NOISE_UV=500.0, GC_COMP_DELAY_PS=1000), 11.5),
]
for name, gens, min_enob in sine_cfgs:
    g = dict(SINE)
    g.update(gens)
    test.add_config(name=name, generics=g, post_check=make_post_check(name, min_enob))

# --- DC accuracy (mV tolerance) ---
for adc in ("rc", "tdc"):
    for mv in (60, 300, 416, 650, 834, 1041, 1200, 1240):
        test.add_config(
            name=f"{adc}_dc_{mv}mv",
            generics=dict(GC_ADC_TYPE=adc, GC_SIGNAL_TYPE=1, GC_VIN_DC=mv / 1000.0, GC_N_SAMPLES=64,
                          GC_DC_TOL_MV=12.0 if adc == "rc" else 1.0),
        )


def post_run(results):
    if not enable_cov:
        return
    results.merge_coverage(file_name="coverage_data.ucdb")
    ucdb = str(Path("coverage_data.ucdb").resolve())
    inst_args = [
        "-instance=/cic_sinc3_decimator_tb/i_dut",
        "-instance=/fir_equalizer_tb/i_dut",
        "-instance=/fir_lowpass_tb/i_dut",
        "-instance=/tdc_quantizer_tb/i_dut",
        "-instance=/adc_top_tb/g_tdc/i_dut_tdc",
        "-instance=/adc_top_tb/g_rc/i_dut_rc",
    ]
    run(["vcover", "report", "-html", "-output", "cov_html", *inst_args, ucdb], check=False, capture_output=True)
    print(f"\nCoverage report: {Path('cov_html/index.html').resolve()}")


SUMMARY.unlink(missing_ok=True)
vu.main(post_run=post_run)
