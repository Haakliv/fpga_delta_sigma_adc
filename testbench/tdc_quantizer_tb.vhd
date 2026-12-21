-- ************************************************************************
-- tdc_quantizer unit test: comparator edges are placed a known time before a
-- known clock edge; the quantizer must tag that edge's phase and report a
-- fine code of ceil(age / tap_delay) taps.
-- ************************************************************************

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library vunit_lib;
context vunit_lib.vunit_context;

library fpga_lib;
use fpga_lib.dsp_utils_pkg.all;

entity tdc_quantizer_tb is
  generic(
    runner_cfg      : string;
    GC_ONES_COUNT   : boolean := true -- DUT fine-code decoder: ones counter or leading run
  );
end entity;

architecture behavioral of tdc_quantizer_tb is
  constant C_PERIOD : time    := 2.5 ns;
  constant C_TAPS   : natural := 128;
  constant C_TAP_PS : natural := 25;

  signal clk       : std_logic            := '0';
  signal reset     : std_logic            := '1';
  signal comp_in   : std_logic            := '0';
  signal phase     : unsigned(2 downto 0) := (others => '0');
  signal edge_cnt  : natural              := 0;
  signal event     : std_logic;
  signal tag_out   : std_logic_vector(3 downto 0);
  signal phase_out : unsigned(2 downto 0);
  signal fine      : unsigned(clog2(C_TAPS + 1) downto 0);
  signal done      : boolean              := false;
begin

  phase_out <= unsigned(tag_out(2 downto 0));

  i_dut : entity work.tdc_quantizer
    generic map(
      GC_TDL_LENGTH       => C_TAPS,
      GC_SIM_TAP_DELAY_PS => C_TAP_PS,
      GC_TDL_ONES_COUNT   => GC_ONES_COUNT
    )
    port map(
      clk       => clk,
      reset     => reset,
      comp_in   => comp_in,
      tag_in    => '0' & std_logic_vector(phase),
      comp_sync => open,
      event     => event,
      tag_out   => tag_out,
      fine      => fine
    );

  clk <= not clk after C_PERIOD / 2 when not done;

  -- Phase before edge n is n mod 8
  p_phase : process(clk)
  begin
    if rising_edge(clk) then
      phase    <= phase + 1;
      edge_cnt <= edge_cnt + 1;
    end if;
  end process;

  p_main : process
    type T_INT_ARRAY is array (natural range <>) of natural;
    constant C_AGES_PS : T_INT_ARRAY := (10, 140, 300, 777, 1249, 1260, 2000, 2490);
    variable v_target  : natural;
    variable v_exp     : natural;
  begin
    test_runner_setup(runner, runner_cfg);
    wait for 20 ns;
    reset <= '0';
    wait until rising_edge(clk);

    for i in C_AGES_PS'range loop
      -- Edge 'edge_cnt' has just occurred; target the 4th edge from now
      v_target := edge_cnt + 4;
      comp_in  <= transport not comp_in after 4 * C_PERIOD - C_AGES_PS(i) * 1 ps;
      v_exp    := (C_AGES_PS(i) + C_TAP_PS - 1) / C_TAP_PS;

      wait until rising_edge(clk) and event = '1' for 20 * C_PERIOD;
      check_equal(event, '1', "event missing for age " & integer'image(C_AGES_PS(i)) & " ps");
      check_equal(to_integer(phase_out), v_target mod 8, "phase tag, age " & integer'image(C_AGES_PS(i)) & " ps");
      info("age " & integer'image(C_AGES_PS(i)) & " ps: phase " & integer'image(to_integer(phase_out)) & " fine " & integer'image(to_integer(fine)));
      check(abs (to_integer(fine) - v_exp) <= 1,
            "fine code " & integer'image(to_integer(fine)) & " expected " & integer'image(v_exp) & " (age " & integer'image(C_AGES_PS(i)) & " ps)");
      wait for 10 * C_PERIOD;
      wait until rising_edge(clk);
    end loop;

    -- Chatter: three transitions within one clock cycle (2200, 1500, 500 ps before
    -- the edge). The leading-run decoder reports only the most recent one (20 taps);
    -- the ones counter counts every tap showing the new level: 0-500 ps and
    -- 1500-2200 ps, i.e. 20 + 28 = 48 taps.
    v_target := edge_cnt + 4;
    comp_in  <= transport not comp_in after 4 * C_PERIOD - 2200 ps;
    comp_in  <= transport comp_in after 4 * C_PERIOD - 1500 ps;
    comp_in  <= transport not comp_in after 4 * C_PERIOD - 500 ps;
    wait until rising_edge(clk) and event = '1' for 20 * C_PERIOD;
    check_equal(event, '1', "event missing for chatter");
    check_equal(to_integer(phase_out), v_target mod 8, "phase tag, chatter");
    if GC_ONES_COUNT then
      v_exp := 48;
    else
      v_exp := 20;
    end if;
    check(abs (to_integer(fine) - v_exp) <= 1, "chatter fine code " & integer'image(to_integer(fine)) & " expected " & integer'image(v_exp));
    wait until rising_edge(clk) and event = '1' for 10 * C_PERIOD;
    check_equal(event, '0', "spurious event after chatter");

    done <= true;
    test_runner_cleanup(runner);
  end process;

end architecture;
