library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;

library vunit_lib;
context vunit_lib.vunit_context;

library fpga_lib;

entity poly_corrector_tb is
  generic(runner_cfg : string);
end entity;

architecture behavioral of poly_corrector_tb is

  constant C_CLK_PERIOD : time     := 10 ns;
  constant C_W          : positive := 16;

  signal clk       : std_logic                          := '0';
  signal rst       : std_logic                          := '1';
  signal enable    : std_logic                          := '1';
  signal a2        : signed(17 downto 0)                := to_signed(-754, 18);
  signal a3        : signed(17 downto 0)                := to_signed(-1442, 18);
  signal in_data   : std_logic_vector(C_W - 1 downto 0) := (others => '0');
  signal in_valid  : std_logic                          := '0';
  signal out_data  : std_logic_vector(C_W - 1 downto 0);
  signal out_valid : std_logic;

  -- Real-number model
  function model(x : integer; c2, c3 : integer; en : boolean) return integer is
    variable xr, y : real;
  begin
    if not en then
      return x;
    end if;
    xr := real(x) / 32768.0;
    y  := xr + real(c2) / 65536.0 * xr ** 2 + real(c3) / 65536.0 * xr ** 3;
    y  := round(y * 32768.0);
    if y > 32767.0 then
      return 32767;
    elsif y < -32768.0 then
      return -32768;
    end if;
    return integer(y);
  end function;

begin

  clk <= not clk after C_CLK_PERIOD / 2;

  i_dut : entity fpga_lib.poly_corrector
    generic map(GC_DATA_WIDTH => C_W)
    port map(
      clk       => clk,
      rst       => rst,
      enable    => enable,
      a2_q16    => a2,
      a3_q16    => a3,
      in_data   => in_data,
      in_valid  => in_valid,
      out_data  => out_data,
      out_valid => out_valid
    );

  main : process
    variable seed1, seed2 : positive := 7;
    variable r            : real;
    variable x, exp, got  : integer;
    variable lat          : natural;
    variable max_err      : integer  := 0;

    -- Drive one sample, wait for out_valid, compare
    procedure check(xv : integer; c2, c3 : integer; en : std_logic) is
    begin
      a2       <= to_signed(c2, 18);
      a3       <= to_signed(c3, 18);
      enable   <= en;
      in_data  <= std_logic_vector(to_signed(xv, C_W));
      in_valid <= '1';
      wait until rising_edge(clk);
      in_valid <= '0';
      lat      := 0;
      loop
        wait until rising_edge(clk);
        lat := lat + 1;
        exit when out_valid = '1';
        check(lat < 10, "out_valid never came");
      end loop;
      check_equal(lat, 5, "latency");
      exp := model(xv, c2, c3, en = '1');
      got := to_integer(signed(out_data));
      check(abs (got - exp) <= 2, "x=" & integer'image(xv) & " expected " & integer'image(exp) & " got " & integer'image(got));
      if abs (got - exp) > max_err then
        max_err := abs (got - exp);
      end if;
    end procedure;

  begin
    test_runner_setup(runner, runner_cfg);
    rst <= '1';
    wait for 5 * C_CLK_PERIOD;
    wait until rising_edge(clk);
    rst <= '0';
    wait until rising_edge(clk);

    while test_suite loop
      if run("random_against_model") then
        for i in 1 to 2000 loop
          uniform(seed1, seed2, r);
          x := integer(floor(r * 65536.0)) - 32768;
          check(x, -754, -1442, '1');
        end loop;
        -- Edges and larger coefficients
        for k in 0 to 3 loop
          check(32767, -4000 + k * 2000, 3000 - k * 2000, '1');
          check(-32768, -4000 + k * 2000, 3000 - k * 2000, '1');
          check(0, -4000 + k * 2000, 3000 - k * 2000, '1');
        end loop;
        info("max |error| = " & integer'image(max_err) & " LSB");

      elsif run("saturation") then
        check(32767, 32767, 32767, '1');  -- +1 + 0.5 + 0.5 -> clamps to 32767
        check(-32768, -32768, 32767, '1'); -- -1 - 0.5 - 0.5 -> clamps to -32768

      elsif run("bypass") then
        for i in 1 to 200 loop
          uniform(seed1, seed2, r);
          x := integer(floor(r * 65536.0)) - 32768;
          check(x, -754, -1442, '0');
          check_equal(to_integer(signed(out_data)), x, "bypass must be exact");
        end loop;
      end if;
    end loop;

    test_runner_cleanup(runner);
  end process;

end architecture;
