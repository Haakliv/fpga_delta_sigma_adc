-- ************************************************************************
-- TDC-augmented RC-LVDS delta-sigma ADC
--
-- Same first-order continuous-time loop as rc_adc_top (LVDS comparator,
-- 1-bit DAC, external RC integrator). In addition, the instant of every
-- comparator transition is measured by tdc_quantizer and used to estimate the
-- integrator state at the end of each modulator period. The 1-bit quantisation
-- error (and the RC leak non-linearity) is then cancelled before decimation.
--
-- Bipolar units (b = +/-1 DAC level, y = input mapped to [-1, 1]):
--   integrator state : s[n+1] = (1 - lam) * s[n] + b[n] - y,  lam = T_mod / (R*C)
--   at a crossing s = 0, so with a crossing in period n at remaining fraction rho
--     s_hat[n+1] = (b[n] - y_hat) * rho
--   without a crossing
--     s_hat[n+1] = (1 - lam) * s_hat[n] + b[n] - y_hat
--   corrected sample  v[n] = b[n] - s_hat[n+1] + (1 - lam) * s_hat[n]   (~= y)
--   y_hat is an IIR of v (alpha = 2^-GC_YHAT_SHIFT).
-- Any TDC error only enters as a first difference (first-order shaped), and
-- constant timing offsets cancel, so no start-up calibration is needed.
--
-- ARCHITECTURE:
--   Loop, TDC, correction and CIC run in clk_fast (400 MHz); one modulator
--   period = 8 clk_fast cycles (50 MHz). FIR filters run in clk_sys (100 MHz),
--   decimated samples cross via a toggle synchroniser.
-- ************************************************************************

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.dsp_utils_pkg.all;

entity tdc_adc_top is
  generic(
    GC_DECIMATION         : positive := 512; -- CIC decimation (modulator periods per output sample)
    GC_DATA_WIDTH         : positive := 16; -- Output data width
    GC_TDL_LENGTH         : natural  := 64; -- Delay-line taps (0 = coarse-only TDC, 2.5 ns resolution)
    GC_TDL_TAPS_PER_CYCLE : positive := 62; -- Taps per clk_fast period (2.5 ns / tap delay); with
                                            -- GC_TDL_AUTO_CAL this is the lower bound of the estimate
    GC_TDL_AUTO_CAL       : boolean  := true; -- Track taps per cycle as the largest fine code seen
    GC_TDL_STRIDE         : positive := 1; -- Hardware: carry-chain bits per sampled tap
    GC_SIM_TAP_DELAY_PS   : natural  := 0; -- Simulation-only tap delay (0 for synthesis)
    GC_SIM_WIDE_TAP_EVERY : natural  := 0; -- Simulation-only: every Nth tap is 4x slower (0 = uniform)
    GC_LEAK_Q16           : natural  := 1311; -- lam * 2^16, lam = 20 ns / (1 kOhm * 1 nF)
    GC_YHAT_SHIFT         : natural  := 4 -- Input estimate IIR: alpha = 2^-GC_YHAT_SHIFT
  );
  port(
    clk_fast            : in  std_logic; -- 400 MHz loop / TDC clock
    clk_sys             : in  std_logic; -- 100 MHz system clock
    reset               : in  std_logic;
    analog_in           : in  std_logic; -- LVDS comparator output
    dac_out             : out std_logic; -- 1-bit DAC to RC integrator
    trigger_enable      : in  std_logic := '1'; -- '0' pauses sample generation
    disable_tdc_contrib : in  std_logic := '0'; -- '1' = plain 1-bit output (as rc_adc_top)
    sample_data         : out std_logic_vector(GC_DATA_WIDTH - 1 downto 0);
    sample_valid        : out std_logic;
    -- Status (clk_fast): delay-line taps per clk_fast cycle in use, and '1' if a
    -- transition propagated through the whole delay line (line too short)
    tdc_taps_per_cycle  : out unsigned(clog2(GC_TDL_LENGTH + 1) downto 0);
    tdc_tdl_saturated   : out std_logic
  );
end entity;

architecture rtl of tdc_adc_top is

  constant C_W        : positive := 24;    -- Correction datapath width (headroom for long no-crossing runs near the rails)
  constant C_XB       : positive := 4;     -- Extra fractional bits carried through CIC/EQ/LP
  constant C_CW       : positive := 20 + C_XB; -- CIC input width
  constant C_IW       : positive := GC_DATA_WIDTH + C_XB; -- CIC/FIR data width
  constant C_A        : integer  := 21845; -- DAC amplitude, CIC maps +/-C_A to full Q15 scale
  constant C_F        : positive := 8;     -- Fractional bits per clk_fast cycle for timing
  constant C_RHO_W    : positive := 3 + C_F + 2;
  constant C_FINE_SH  : positive := 10;
  constant C_FINE_K   : natural  := (2 ** (C_F + C_FINE_SH) + GC_TDL_TAPS_PER_CYCLE / 2) / GC_TDL_TAPS_PER_CYCLE;
  constant C_FQ_MAX   : natural  := 2 ** C_F; -- A detected transition is at most one clk_fast cycle old
  constant C_FW       : positive := clog2(GC_TDL_LENGTH + 1) + 1;
  constant C_FN_W     : positive := C_F + C_FINE_SH + 1; -- Width of the tap -> fraction gain
  constant C_TAPS0    : natural  := minimum(GC_TDL_TAPS_PER_CYCLE, 2 ** C_FW - 1);

  signal rst_fast : std_logic;

  -- Loop
  signal phase     : unsigned(2 downto 0) := (others => '0');
  signal comp_sync : std_logic;
  signal dac_reg   : std_logic            := '0';
  signal tdc_tag_in : std_logic_vector(3 downto 0);

  -- TDC outputs
  signal tdc_event : std_logic;
  signal tdc_tag   : std_logic_vector(3 downto 0); -- DAC bit & modulator phase of the tagged edge
  signal tdc_fine  : unsigned(C_FW - 1 downto 0);

  -- Taps-per-cycle tracking and gain K = 2^(C_F + C_FINE_SH) / taps
  signal fine_peak : unsigned(C_FW - 1 downto 0) := to_unsigned(C_TAPS0, C_FW);
  signal taps_use  : unsigned(C_FW - 1 downto 0) := to_unsigned(C_TAPS0, C_FW);
  signal taps_div  : unsigned(C_FW - 1 downto 0) := to_unsigned(C_TAPS0, C_FW);
  signal fine_gain : unsigned(C_FN_W - 1 downto 0) := to_unsigned(C_FINE_K, C_FN_W);
  signal div_busy  : std_logic := '0';
  signal div_cnt   : natural range 0 to C_FN_W := 0;
  signal div_rem   : unsigned(C_FW downto 0) := (others => '0');
  signal div_quo   : unsigned(C_FN_W - 1 downto 0) := (others => '0');
  signal div_num   : unsigned(C_FN_W - 1 downto 0) := (others => '0');
  signal tdl_sat   : std_logic := '0';

  signal ev_r : std_logic                    := '0';
  signal ph_r : unsigned(2 downto 0)         := (others => '0');
  signal b_r  : std_logic                    := '0';
  signal fq_r : unsigned(C_F + 1 downto 0)   := (others => '0');

  -- Per-period crossing summary
  signal acc_flag : std_logic                    := '0';
  signal acc_rho  : unsigned(C_RHO_W - 1 downto 0) := (others => '0');
  signal close_p  : std_logic                    := '0';
  signal c_flag   : std_logic                    := '0';
  signal c_rho    : unsigned(C_RHO_W - 1 downto 0) := (others => '0');
  signal c_b      : std_logic                    := '0';

  -- Correction pipeline
  signal st1, st2, st3, st4, st5 : std_logic := '0';
  signal flag1, flag2           : std_logic := '0';
  signal rho1                   : unsigned(C_RHO_W - 1 downto 0) := (others => '0');
  signal b_a1, b_a2, b_a3       : signed(C_W - 1 downto 0) := (others => '0');
  signal slope1                 : signed(C_W - 1 downto 0) := (others => '0');
  signal slope2                 : signed(C_W - 1 downto 0) := (others => '0');
  signal prod2                  : signed(C_W + C_RHO_W downto 0) := (others => '0');
  signal sig_next3              : signed(C_W - 1 downto 0) := (others => '0');
  signal sig                    : signed(C_W - 1 downto 0) := (others => '0');
  signal leak_sig               : signed(C_W - 1 downto 0) := (others => '0');
  signal leak_prod              : signed(C_W + 17 downto 0) := (others => '0');
  signal v4                     : signed(C_W - 1 downto 0) := (others => '0');
  signal yhat                   : signed(C_W - 1 downto 0) := (others => '0');

  signal disable_s0, disable_s1 : std_logic := '0';

  -- CIC
  signal cic_input     : signed(C_CW - 1 downto 0) := (others => '0');
  signal cic_ce        : std_logic                := '0';
  signal cic_data_out  : std_logic_vector(C_IW - 1 downto 0);
  signal cic_valid_out : std_logic;

  -- CDC (clk_fast -> clk_sys)
  signal cic_toggle       : std_logic := '0';
  signal cic_data_hold    : std_logic_vector(C_IW - 1 downto 0) := (others => '0');
  signal cic_toggle_sync0 : std_logic := '0';
  signal cic_toggle_sync1 : std_logic := '0';
  signal cic_toggle_sync2 : std_logic := '0';
  signal cic_valid_sys    : std_logic := '0';
  signal cic_out_sys      : signed(C_IW - 1 downto 0) := (others => '0');

  signal eq_data_out  : std_logic_vector(C_IW - 1 downto 0);
  signal eq_valid_out : std_logic;
  signal lp_data_out  : std_logic_vector(C_IW - 1 downto 0);
  signal lp_valid_out : std_logic;
  signal out_reg      : signed(GC_DATA_WIDTH - 1 downto 0) := (others => '0');
  signal out_valid    : std_logic := '0';

  function sat(x : signed; w : positive) return signed is
  begin
    return saturate(x, w);
  end function;

begin

  i_reset_sync : entity work.reset_synchronizer
    port map(
      clk       => clk_fast,
      async_rst => reset,
      sync_rst  => rst_fast
    );

  -- ========================================================================
  -- First-order loop: DAC register updated once every 8 clk_fast cycles
  -- ========================================================================
  p_loop : process(clk_fast)
  begin
    if rising_edge(clk_fast) then
      if rst_fast = '1' then
        phase    <= (others => '0');
        dac_reg  <= '0';
      else
        phase <= phase + 1;
        if phase = 7 then
          dac_reg  <= comp_sync;
        end if;
      end if;
    end if;
  end process;

  dac_out <= dac_reg;

  -- Before the last edge of a period (phase = 7) dac_reg still holds the DAC
  -- level applied during that period
  tdc_tag_in <= dac_reg & std_logic_vector(phase);

  i_tdc : entity work.tdc_quantizer
    generic map(
      GC_TDL_LENGTH       => GC_TDL_LENGTH,
      GC_TDL_STRIDE       => GC_TDL_STRIDE,
      GC_SIM_TAP_DELAY_PS => GC_SIM_TAP_DELAY_PS,
      GC_SIM_WIDE_EVERY   => GC_SIM_WIDE_TAP_EVERY
    )
    port map(
      clk       => clk_fast,
      reset     => rst_fast,
      comp_in   => analog_in,
      tag_in    => tdc_tag_in,
      comp_sync => comp_sync,
      event     => tdc_event,
      tag_out   => tdc_tag,
      fine      => tdc_fine
    );

  -- ========================================================================
  -- Taps per clk_fast cycle. Every detected transition entered the delay line
  -- after the previous clock edge, so its fine code is at most one cycle worth
  -- of taps; the largest code seen is therefore the taps per cycle. Starting
  -- from GC_TDL_TAPS_PER_CYCLE (lower bound) the estimate climbs towards it
  -- (and follows process/voltage/temperature upwards). The tap -> fraction
  -- gain is recomputed with a sequential divider whenever the estimate changes.
  -- ========================================================================
  p_tap_cal : process(clk_fast)
  begin
    if rising_edge(clk_fast) then
      if rst_fast = '1' then
        fine_peak <= to_unsigned(C_TAPS0, C_FW);
        taps_use  <= to_unsigned(C_TAPS0, C_FW);
        taps_div  <= to_unsigned(C_TAPS0, C_FW);
        fine_gain <= to_unsigned(C_FINE_K, C_FN_W);
        div_busy  <= '0';
        tdl_sat   <= '0';
      else
        -- Climb one tap per event landing just above the estimate; isolated
        -- outliers (e.g. sub-tap comparator glitches) cannot make it jump
        if tdc_event = '1' and tdc_fine > fine_peak and tdc_fine <= fine_peak + 8 and tdc_fine < GC_TDL_LENGTH then
          fine_peak <= fine_peak + 1;
        end if;
        if tdc_event = '1' and tdc_fine >= GC_TDL_LENGTH then
          tdl_sat <= '1';
        end if;
        if GC_TDL_AUTO_CAL then
          taps_use <= fine_peak;
        end if;

        -- Restoring division: fine_gain = (2^(C_F+C_FINE_SH) + taps/2) / taps
        if div_busy = '0' then
          if taps_use /= taps_div then
            taps_div <= taps_use;
            div_num  <= to_unsigned(2 ** (C_F + C_FINE_SH), C_FN_W) + resize(taps_use(C_FW - 1 downto 1), C_FN_W);
            div_rem  <= (others => '0');
            div_quo  <= (others => '0');
            div_cnt  <= C_FN_W;
            div_busy <= '1';
          end if;
        elsif div_cnt = 0 then
          fine_gain <= div_quo;
          div_busy  <= '0';
        else
          if (div_rem(C_FW - 1 downto 0) & div_num(C_FN_W - 1)) >= ('0' & taps_div) then
            div_rem <= (div_rem(C_FW - 1 downto 0) & div_num(C_FN_W - 1)) - ('0' & taps_div);
            div_quo <= div_quo(C_FN_W - 2 downto 0) & '1';
          else
            div_rem <= div_rem(C_FW - 1 downto 0) & div_num(C_FN_W - 1);
            div_quo <= div_quo(C_FN_W - 2 downto 0) & '0';
          end if;
          div_num <= div_num(C_FN_W - 2 downto 0) & '0';
          div_cnt <= div_cnt - 1;
        end if;
      end if;
    end if;
  end process;

  tdc_taps_per_cycle <= taps_use;
  tdc_tdl_saturated  <= tdl_sat;

  -- ========================================================================
  -- Crossing time -> remaining fraction of the period (rho, Q3.C_F of a
  -- period in units of 1/8). A transition seen at the edge ending interval
  -- j = phase+1 happened 'fine' taps before that edge:
  --   rho * 8 = (8 - j) + f = (7 - phase) + f
  -- The last crossing of the period is kept.
  -- ========================================================================
  p_crossing : process(clk_fast)
    variable v_flag : std_logic;
    variable v_rho  : unsigned(C_RHO_W - 1 downto 0);
    variable v_fq   : unsigned(C_FW + C_F + C_FINE_SH downto 0);
  begin
    if rising_edge(clk_fast) then
      if rst_fast = '1' then
        ev_r     <= '0';
        acc_flag <= '0';
        close_p  <= '0';
      else
        -- Fine time in fractions of a clk_fast cycle
        ev_r <= tdc_event;
        ph_r <= unsigned(tdc_tag(2 downto 0));
        b_r  <= tdc_tag(3);
        if GC_TDL_LENGTH = 0 then
          fq_r <= to_unsigned(2 ** (C_F - 1), fq_r'length); -- coarse only: middle of the interval
        else
          v_fq := resize(tdc_fine * fine_gain, v_fq'length);
          v_fq := shift_right(v_fq, C_FINE_SH);
          if v_fq > C_FQ_MAX then
            fq_r <= to_unsigned(C_FQ_MAX, fq_r'length);
          else
            fq_r <= resize(v_fq, fq_r'length);
          end if;
        end if;

        -- Accumulate the last crossing of the period
        v_flag := acc_flag;
        v_rho  := acc_rho;
        if ev_r = '1' then
          v_flag := '1';
          v_rho  := shift_left(resize(7 - ph_r, C_RHO_W), C_F) + resize(fq_r, C_RHO_W);
        end if;

        close_p <= '0';
        if ph_r = 7 then
          close_p  <= '1';
          c_flag   <= v_flag;
          c_rho    <= v_rho;
          c_b      <= b_r;
          acc_flag <= '0';
        else
          acc_flag <= v_flag;
          acc_rho  <= v_rho;
        end if;
      end if;
    end if;
  end process;

  -- ========================================================================
  -- Quantisation-noise cancellation (one result per modulator period)
  -- ========================================================================
  p_correct : process(clk_fast)
    variable v_raw : signed(C_W + 1 downto 0);
  begin
    if rising_edge(clk_fast) then
      if rst_fast = '1' then
        st1        <= '0';
        st2        <= '0';
        st3        <= '0';
        st4        <= '0';
        st5        <= '0';
        sig        <= (others => '0');
        leak_sig   <= (others => '0');
        yhat       <= (others => '0');
        cic_ce     <= '0';
        disable_s0 <= '0';
        disable_s1 <= '0';
      else
        disable_s0 <= disable_tdc_contrib;
        disable_s1 <= disable_s0;

        -- Stage 1: slope of the state during the period
        st1   <= close_p;
        flag1 <= c_flag;
        rho1  <= c_rho;
        if c_b = '1' then
          b_a1 <= to_signed(C_A, C_W);
        else
          b_a1 <= to_signed(-C_A, C_W);
        end if;
        if c_b = '1' then
          slope1 <= sat(to_signed(C_A, C_W + 1) - yhat, C_W);
        else
          slope1 <= sat(to_signed(-C_A, C_W + 1) - yhat, C_W);
        end if;

        -- Stage 2: state ramp from the crossing to the end of the period
        st2    <= st1;
        flag2  <= flag1;
        b_a2   <= b_a1;
        slope2 <= slope1;
        prod2  <= slope1 * signed('0' & rho1);

        -- Stage 3: state estimate at the end of the period
        st3  <= st2;
        b_a3 <= b_a2;
        if flag2 = '1' then
          sig_next3 <= sat(shift_right(prod2, 3 + C_F), C_W);
        else
          sig_next3 <= sat(resize(leak_sig, C_W + 1) + slope2, C_W);
        end if;

        -- Stage 4: corrected sample
        st4 <= st3;
        if st3 = '1' then
          sig   <= sig_next3;
          v_raw := resize(b_a3, C_W + 2) - sig_next3 + leak_sig;
          if disable_s1 = '1' then
            v4 <= b_a3;
          else
            v4 <= sat(v_raw, C_W);
          end if;
        end if;

        -- Stage 5: input estimate, CIC input, start leak product
        st5    <= st4;
        cic_ce <= '0';
        if st4 = '1' then
          yhat      <= sat(resize(yhat, C_W + 2) + shift_right(resize(v4, C_W + 2) - yhat, GC_YHAT_SHIFT), C_W);
          cic_input <= shift_left(resize(sat(v4, C_CW - C_XB), C_CW), C_XB);
          cic_ce    <= trigger_enable;
        end if;
        leak_prod <= sig * to_signed(GC_LEAK_Q16, 18);

        -- Stage 6: (1 - lam) * s_hat for the next period
        if st5 = '1' then
          leak_sig <= sig - resize(shift_right(leak_prod, 16), C_W);
        end if;
      end if;
    end if;
  end process;

  -- ========================================================================
  -- CIC sinc^3 decimator (clk_fast, one input per modulator period)
  -- ========================================================================
  i_cic_fast : entity work.cic_sinc3_decimator
    generic map(
      GC_DECIMATION   => GC_DECIMATION,
      GC_INPUT_WIDTH  => C_CW,
      GC_OUTPUT_WIDTH => C_IW
    )
    port map(
      clk          => clk_fast,
      reset        => rst_fast,
      data_in      => '0',
      data_in_wide => cic_input,
      ce           => cic_ce,
      data_out     => cic_data_out,
      valid        => cic_valid_out
    );

  -- ========================================================================
  -- CDC: toggle synchroniser (output rate ~98 kHz)
  -- ========================================================================
  p_cic_toggle : process(clk_fast)
  begin
    if rising_edge(clk_fast) then
      if rst_fast = '1' then
        cic_toggle    <= '0';
        cic_data_hold <= (others => '0');
      elsif cic_valid_out = '1' then
        cic_toggle    <= not cic_toggle;
        cic_data_hold <= cic_data_out;
      end if;
    end if;
  end process;

  p_toggle_sync : process(clk_sys)
  begin
    if rising_edge(clk_sys) then
      if reset = '1' then
        cic_toggle_sync0 <= '0';
        cic_toggle_sync1 <= '0';
        cic_toggle_sync2 <= '0';
        cic_valid_sys    <= '0';
        cic_out_sys      <= (others => '0');
      else
        cic_toggle_sync0 <= cic_toggle;
        cic_toggle_sync1 <= cic_toggle_sync0;
        cic_toggle_sync2 <= cic_toggle_sync1;
        cic_valid_sys    <= cic_toggle_sync1 xor cic_toggle_sync2;
        if (cic_toggle_sync1 xor cic_toggle_sync2) = '1' then
          cic_out_sys <= signed(cic_data_hold);
        end if;
      end if;
    end if;
  end process;

  -- ========================================================================
  -- FIR filters (clk_sys)
  -- ========================================================================
  i_eq : entity work.fir_equalizer
    generic map(
      GC_INPUT_WIDTH  => C_IW,
      GC_OUTPUT_WIDTH => C_IW
    )
    port map(
      clk       => clk_sys,
      reset     => reset,
      data_in   => std_logic_vector(cic_out_sys),
      valid_in  => cic_valid_sys,
      data_out  => eq_data_out,
      valid_out => eq_valid_out
    );

  i_lp : entity work.fir_lowpass
    generic map(
      GC_INPUT_WIDTH  => C_IW,
      GC_OUTPUT_WIDTH => C_IW
    )
    port map(
      clk       => clk_sys,
      reset     => reset,
      data_in   => eq_data_out,
      valid_in  => eq_valid_out,
      data_out  => lp_data_out,
      valid_out => lp_valid_out
    );

  -- Single rounding to the output width (Q15 for GC_DATA_WIDTH = 16)
  p_out : process(clk_sys)
  begin
    if rising_edge(clk_sys) then
      if reset = '1' then
        out_valid <= '0';
      else
        out_valid <= lp_valid_out;
        if lp_valid_out = '1' then
          out_reg <= sat(shift_right(resize(signed(lp_data_out), C_IW + 1) + 2 ** (C_XB - 1), C_XB), GC_DATA_WIDTH);
        end if;
      end if;
    end if;
  end process;

  sample_data  <= std_logic_vector(out_reg);
  sample_valid <= out_valid;

end architecture rtl;
