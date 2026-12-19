# SPDX-FileCopyrightText: Copyright (C) 2025 Arrow
# SPDX-License-Identifier: MIT-0

# 2 MHz ref -> 400 MHz synchronizer (false path)
set_false_path -from [get_clocks {i_niosv|iopll|iopll_outclk2}] -to [get_registers {*|ref_sync*}]
