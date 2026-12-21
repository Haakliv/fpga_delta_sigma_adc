-- ************************************************************************
-- Unified ADC testbench (RC and TDC-augmented delta-sigma ADC)
--
-- Both DUTs see the same physical analog model:
--   * Vin            : DC or sine (volts)
--   * RC integrator  : 1 kOhm / 1 nF driven by the DAC pin (0 V / 1.3 V),
--                      solved exactly (exponential) between events
--   * LVDS comparator: output = Vin > Vint. Crossing instants are predicted
--                      with sub-ps accuracy by interpolation inside each 1 ns
--                      step; optional input-referred noise and delay.
-- Output samples after settling are written to <output_path>/samples.txt and
-- analysed (sine-fit ENOB) by the post_check hook in run.py.
-- ************************************************************************

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;
use std.textio.all;

library vunit_lib;
context vunit_lib.vunit_context;

use work.dsp_utils_pkg.all;

entity adc_top_tb is
  generic(
    runner_cfg        : string;
    GC_ADC_TYPE       : string  := "tdc"; -- "tdc" or "rc"
    GC_SIGNAL_TYPE    : integer := 0;   -- 0 = sine, 1 = DC
    GC_VIN_DC         : real    := 0.65; -- V
    GC_VIN_AMP        : real    := 0.5; -- V (sine amplitude)
    GC_VIN_FREQ_HZ    : real    := 15000.3;
    GC_N_SAMPLES      : natural := 1024; -- Samples recorded after settling
    GC_SETTLE_SAMPLES : natural := 150;
    GC_DC_TOL_MV      : real    := 5.0;
    GC_COMP_NOISE_UV  : real    := 0.0; -- Comparator input noise (uV rms, 1 ns correlation)
    GC_COMP_DELAY_PS  : natural := 0;   -- Comparator propagation delay
    GC_TDL_LENGTH     : natural := 128;
    GC_TDL_TAP_PS     : natural := 25;  -- Simulated delay-line tap delay
    GC_TDL_TAP_PS_DUT : natural := 0;   -- Tap delay assumed by the DUT (0 = exact, else miscalibrated)
    GC_TDL_AUTO_CAL   : boolean := true; -- DUT tracks taps per cycle itself
    GC_TDL_WIDE_EVERY : natural := 0;   -- Every Nth simulated tap is 4x slower (non-uniform bins)
    GC_DISABLE_TDC    : boolean := false; -- TDC DUT with correction disabled
    GC_TAU_NS         : natural := 1000 -- RC integrator time constant (1 kOhm * 1 nF = 1000 ns)
  );
end entity;

architecture behavioral of adc_top_tb is

  constant C_FAST_HALF  : time     := 1.25 ns; -- 400 MHz
  constant C_SYS_PERIOD : time     := 10 ns; -- 100 MHz
  constant C_DATA_WIDTH : positive := 16;
  constant C_DECIMATION : positive := 512;

  constant C_VDD   : real := 1.3;       -- DAC high level (1.3 V I/O bank)
  constant C_TAU_S : real := real(GC_TAU_NS) * 1.0e-9;
  -- DUT leak factor lam * 2^16, lam = 20 ns modulator period / tau
  constant C_LEAK_Q16 : natural := (65536 * 20 + GC_TAU_NS / 2) / GC_TAU_NS;
  constant C_DT    : time := 1 ns;      -- Analog model step

  function pick(a, b : natural) return natural is
  begin
    if a = 0 then
      return b;
    end if;
    return a;
  end function;

  constant C_TAP_PS_DUT : natural := pick(GC_TDL_TAP_PS_DUT, GC_TDL_TAP_PS);

  signal clk_fast : std_logic := '0';
  signal clk_dsm  : std_logic := '0';
  signal clk_sys  : std_logic := '0';
  signal reset    : std_logic := '1';

  signal comp_raw     : std_logic := '0'; -- Ideal comparator decision
  signal comp_out     : std_logic := '0'; -- After the receiver's finite bandwidth
  signal dac_out      : std_logic;
  signal sample_data  : std_logic_vector(C_DATA_WIDTH - 1 downto 0);
  signal sample_valid : std_logic;

  signal disable_tdc : std_logic;

  signal taps_per_cycle : unsigned(15 downto 0) := (others => '0');
  signal tdl_saturated  : std_logic             := '0';

  signal sim_done    : boolean := false;
  signal record_done : boolean := false;
  signal mean_code   : real    := 0.0;
  signal vin_probe   : real    := 0.0;  -- For waveform viewing
  signal vint_probe  : real    := 0.0;

  function vin_at(t_s : real) return real is
  begin
    if GC_SIGNAL_TYPE = 1 then
      return GC_VIN_DC;
    else
      return GC_VIN_DC + GC_VIN_AMP * sin(MATH_2_PI * GC_VIN_FREQ_HZ * t_s);
    end if;
  end function;

  function code_to_volt(code : real) return real is
  begin
    return (code / 32767.0 + 1.0) * 0.5 * C_VDD;
  end function;

begin

  disable_tdc <= '1' when GC_DISABLE_TDC else '0';

  -- ========================================================================
  -- DUT
  -- ========================================================================
  g_tdc : if GC_ADC_TYPE = "tdc" generate
    i_dut_tdc : entity work.tdc_adc_top
      generic map(
        GC_DECIMATION         => C_DECIMATION,
        GC_DATA_WIDTH         => C_DATA_WIDTH,
        GC_TDL_LENGTH         => GC_TDL_LENGTH,
        GC_TDL_TAPS_PER_CYCLE => 2500 / C_TAP_PS_DUT,
        GC_TDL_AUTO_CAL       => GC_TDL_AUTO_CAL,
        GC_SIM_TAP_DELAY_PS   => GC_TDL_TAP_PS,
        GC_SIM_WIDE_TAP_EVERY => GC_TDL_WIDE_EVERY,
        GC_LEAK_Q16           => C_LEAK_Q16
      )
      port map(
        clk_fast            => clk_fast,
        clk_dsm             => clk_dsm,
        clk_sys             => clk_sys,
        reset               => reset,
        analog_in           => comp_out,
        dac_out             => dac_out,
        trigger_enable      => '1',
        disable_tdc_contrib => disable_tdc,
        sample_data         => sample_data,
        sample_valid        => sample_valid,
        tdc_taps_per_cycle  => taps_per_cycle(clog2(GC_TDL_LENGTH + 1) downto 0),
        tdc_tdl_saturated   => tdl_saturated
      );
  end generate;

  g_rc : if GC_ADC_TYPE = "rc" generate
    i_dut_rc : entity work.rc_adc_top
      generic map(
        GC_DECIMATION => C_DECIMATION,
        GC_DATA_WIDTH => C_DATA_WIDTH
      )
      port map(
        clk            => clk_dsm,
        clk_fast       => clk_fast,
        clk_sys        => clk_sys,
        reset          => reset,
        analog_in      => comp_out,
        dac_out        => dac_out,
        trigger_enable => '1',
        sample_data    => sample_data,
        sample_valid   => sample_valid
      );
  end generate;

  -- ========================================================================
  -- Clocks (PLL-like: 50 MHz is clk_fast / 8 with a small skew)
  -- ========================================================================
  p_clk_fast : process
    variable v_cnt : natural := 0;
  begin
    while not sim_done loop
      clk_fast <= '1';
      if v_cnt mod 4 = 0 then
        clk_dsm <= transport not clk_dsm after 200 ps;
      end if;
      v_cnt    := v_cnt + 1;
      wait for C_FAST_HALF;
      clk_fast <= '0';
      wait for C_FAST_HALF;
    end loop;
    wait;
  end process;

  p_clk_sys : process
  begin
    wait for 370 ps;
    while not sim_done loop
      clk_sys <= '1';
      wait for C_SYS_PERIOD / 2;
      clk_sys <= '0';
      wait for C_SYS_PERIOD / 2;
    end loop;
    wait;
  end process;

  reset <= '0' after 200 ns;

  -- ========================================================================
  -- Analog model: RC integrator + comparator with predicted crossing times
  -- ========================================================================
  p_analog : process
    constant C_DELAY    : time      := GC_COMP_DELAY_PS * 1 ps;
    variable v_t        : real      := 0.0; -- Model time in seconds (accumulated exactly)
    variable v_vint     : real      := C_VDD / 2.0;
    variable v_vdac     : real      := 0.0;
    variable v_state    : std_logic := '0'; -- Comparator decision at current time
    variable v_t0       : time;
    variable v_dt_s     : real;
    variable v_vint1    : real;
    variable v_noise    : real      := 0.0;
    variable v_e0       : real;
    variable v_e1       : real;
    variable v_pend     : boolean   := false;
    variable v_pend_at  : time;
    variable v_seed1    : positive  := 7;
    variable v_seed2    : positive  := 11;
    variable v_u1       : real;
    variable v_u2       : real;
    variable v_dt_cross : time;
  begin
    comp_raw <= '0';
    loop
      v_t0 := now;

      -- Comparator noise, constant over one step
      if GC_COMP_NOISE_UV > 0.0 then
        uniform(v_seed1, v_seed2, v_u1);
        uniform(v_seed1, v_seed2, v_u2);
        v_noise := GC_COMP_NOISE_UV * 1.0e-6 * sqrt(-2.0 * log(v_u1 + 1.0e-300)) * cos(MATH_2_PI * v_u2);
      end if;

      v_dt_s  := real(C_DT / 1 fs) * 1.0e-15;
      v_vint1 := v_vdac + (v_vint - v_vdac) * exp(-v_dt_s / C_TAU_S);
      v_e0    := vin_at(v_t) + v_noise - v_vint;
      v_e1    := vin_at(v_t + v_dt_s) + v_noise - v_vint1;

      -- Cancel any stale prediction, keep the current level
      comp_raw <= transport v_state after C_DELAY;
      v_pend   := false;

      if (v_e0 > 0.0) /= (v_state = '1') then
        -- Noise step flipped the comparator at this instant
        v_state  := not v_state;
        comp_raw <= transport v_state after C_DELAY;
      elsif (v_e1 > 0.0) /= (v_state = '1') then
        v_dt_cross := (v_e0 / (v_e0 - v_e1)) * C_DT;
        comp_raw   <= transport not v_state after v_dt_cross + C_DELAY;
        v_pend     := true;
        v_pend_at  := v_t0 + v_dt_cross;
      end if;

      vin_probe  <= vin_at(v_t);
      vint_probe <= v_vint;

      wait on dac_out for C_DT;

      -- Advance the analog state to now (DAC level was constant)
      v_dt_s := real((now - v_t0) / 1 fs) * 1.0e-15;
      v_vint := v_vdac + (v_vint - v_vdac) * exp(-v_dt_s / C_TAU_S);
      v_t    := v_t + v_dt_s;
      if v_pend and v_pend_at <= now then
        v_state := not v_state;
      end if;
      if dac_out = '1' then
        v_vdac := C_VDD;
      else
        v_vdac := 0.0;
      end if;

      exit when sim_done;
    end loop;
    wait;
  end process;

  -- LVDS receiver bandwidth: pulses shorter than 40 ps do not reach the fabric
  comp_out <= reject 40 ps inertial comp_raw after 40 ps;

  -- ========================================================================
  -- Output recorder
  -- ========================================================================
  p_record : process(clk_sys)
    file     f_out    : text;
    variable v_line   : line;
    variable v_count  : natural := 0;
    variable v_sum    : real    := 0.0;
    variable v_opened : boolean := false;
  begin
    if rising_edge(clk_sys) then
      if sample_valid = '1' and not record_done then
        v_count := v_count + 1;
        if v_count > GC_SETTLE_SAMPLES then
          if not v_opened then
            file_open(f_out, output_path(runner_cfg) & "samples.txt", write_mode);
            v_opened := true;
          end if;
          write(v_line, to_integer(signed(sample_data)));
          writeline(f_out, v_line);
          v_sum := v_sum + real(to_integer(signed(sample_data)));
          if v_count = GC_SETTLE_SAMPLES + GC_N_SAMPLES then
            file_close(f_out);
            mean_code   <= v_sum / real(GC_N_SAMPLES);
            record_done <= true;
          end if;
        end if;
      end if;
    end if;
  end process;

  -- ========================================================================
  -- Main
  -- ========================================================================
  p_main : process
    variable v_mean_v : real;
    variable v_err_mv : real;
  begin
    test_runner_setup(runner, runner_cfg);
    set_timeout(runner, 2 sec);

    while test_suite loop
      if run("adc_test") then
        info("ADC=" & GC_ADC_TYPE & " signal=" & integer'image(GC_SIGNAL_TYPE) & " Vdc=" & real'image(GC_VIN_DC) & " Vamp=" & real'image(GC_VIN_AMP) & " f=" & real'image(GC_VIN_FREQ_HZ));
        wait until record_done;
        wait for 1 ns;

        v_mean_v := code_to_volt(mean_code);
        v_err_mv := (v_mean_v - GC_VIN_DC) * 1000.0;
        info("Mean output: " & real'image(v_mean_v) & " V (input DC " & real'image(GC_VIN_DC) & " V), error " & real'image(v_err_mv) & " mV");
        if GC_ADC_TYPE = "tdc" and GC_TDL_LENGTH > 0 then
          info("TDC taps per cycle in use: " & integer'image(to_integer(taps_per_cycle)) & ", delay line saturated: " & std_logic'image(tdl_saturated));
        end if;
        if GC_SIGNAL_TYPE = 1 then
          check(abs (v_err_mv) <= GC_DC_TOL_MV, "DC error " & real'image(v_err_mv) & " mV exceeds tolerance");
        end if;
      end if;
    end loop;

    sim_done <= true;
    test_runner_cleanup(runner);
    wait;
  end process;

end architecture behavioral;
