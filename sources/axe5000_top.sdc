# SPDX-FileCopyrightText: Copyright (C) 2025 Arrow
# SPDX-License-Identifier: MIT-0

set_time_format -unit ns -decimal_places 3

# ---------- Clocks ----------
# 25 MHz input clock
create_clock -name CLK_25M -period 40.000 [get_ports {CLK_25M_C}]

# PLL output clocks auto-created by Agilex 5 IP (100/400/2 MHz)
# Use: i_niosv|iopll|iopll_outclk0/1/2

# Virtual clocks for unconstrained I/O
create_clock -name VCLK_UART        -period 100.000
create_clock -name VCLK_TEST_PIN    -period 100.000
create_clock -name VCLK_ANALOG_400M -period 2.500

# ---------- False Paths ----------
set_false_path -from [get_ports {USER_BTN}]
set_false_path -from [get_ports {UART_RX}]
set_false_path -to [get_ports {UART_TX}]
set_false_path -to [get_ports {TEST_PIN}]
set_false_path -from [get_ports {ANALOG_IN}]
set_false_path -to [get_ports {FEEDBACK_OUT}]

# ---------- I/O Constraints ----------
# UART (async serial interface)
set_input_delay -clock [get_clocks VCLK_UART] -max 0.0 -source_latency_included [get_ports {UART_RX}]
set_input_delay -clock [get_clocks VCLK_UART] -min 0.0 -source_latency_included [get_ports {UART_RX}]
set_output_delay -clock [get_clocks VCLK_UART] -max 0.0 -source_latency_included [get_ports {UART_TX}]
set_output_delay -clock [get_clocks VCLK_UART] -min 0.0 -source_latency_included [get_ports {UART_TX}]

# Debug outputs
set_output_delay -clock [get_clocks VCLK_TEST_PIN] -max 0.0 -source_latency_included [get_ports {TEST_PIN}]
set_output_delay -clock [get_clocks VCLK_TEST_PIN] -min 0.0 -source_latency_included [get_ports {TEST_PIN}]
set_output_delay -clock [get_clocks VCLK_TEST_PIN] -max 0.0 -source_latency_included [get_ports {LED1}]
set_output_delay -clock [get_clocks VCLK_TEST_PIN] -min 0.0 -source_latency_included [get_ports {LED1}]

# Power control (static)
set_output_delay -clock [get_clocks CLK_25M] -max 0.0 -source_latency_included [get_ports {VSEL_1V3}]
set_output_delay -clock [get_clocks CLK_25M] -min 0.0 -source_latency_included [get_ports {VSEL_1V3}]

# Analog feedback loop (delta-sigma ADC)
set_input_delay -clock [get_clocks VCLK_ANALOG_400M] -max 0.0 -source_latency_included [get_ports {ANALOG_IN}]
set_input_delay -clock [get_clocks VCLK_ANALOG_400M] -min 0.0 -source_latency_included [get_ports {ANALOG_IN}]
set_output_delay -clock [get_clocks VCLK_ANALOG_400M] -max 0.0 -source_latency_included [get_ports {FEEDBACK_OUT}]
set_output_delay -clock [get_clocks VCLK_ANALOG_400M] -min 0.0 -source_latency_included [get_ports {FEEDBACK_OUT}]

# ---------- TDC ADC (tdc_adc_top, 400 MHz domain) ----------
# The all-ones operand of the carry-chain delay line is static after reset;
# only the comparator edge travelling through the chain is meaningful.
set_false_path -from [get_registers {*i_adc|i_tdc|*ones_reg*}]

# CIC integrators only update on the clock enable, which is asserted at most
# once every 8 clk_fast cycles (one modulator period).
set_multicycle_path -setup 2 -from [get_registers {*i_adc|i_cic_fast|int*}] -to [get_registers {*i_adc|i_cic_fast|int*}]
set_multicycle_path -hold 1  -from [get_registers {*i_adc|i_cic_fast|int*}] -to [get_registers {*i_adc|i_cic_fast|int*}]
set_multicycle_path -setup 2 -from [get_registers {*i_adc|i_cic_fast|int3*}] -to [get_registers {*i_adc|i_cic_fast|decimated*}]
set_multicycle_path -hold 1  -from [get_registers {*i_adc|i_cic_fast|int3*}] -to [get_registers {*i_adc|i_cic_fast|decimated*}]
