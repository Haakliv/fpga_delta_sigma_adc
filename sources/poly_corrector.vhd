-- ************************************************************************
-- Static polynomial linearity correction
--   y = x + a2 * x^2 + a3 * x^3       (x, y in Q1.15; a2, a3 in Q16, i.e. a * 2^16)
--
-- Removes the static transfer-curve bend of the 1-bit DAC: a mismatch between the
-- output driver's pull-up and pull-down resistance in series with the feedback resistor
-- gives a duty^2 term (2nd harmonic). The coefficients are board-specific; measured on the
-- AXE5000 (1 kOhm / 470 pF): a2 ~ -0.0115 (-754), a3 ~ -0.022 (-1442).
--
-- 5-cycle pipeline, one sample per valid. enable = '0' passes x through with the same latency.
-- ************************************************************************
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.dsp_utils_pkg.all;

entity poly_corrector is
  generic(
    GC_DATA_WIDTH : positive := 16
  );
  port(
    clk       : in  std_logic;
    rst       : in  std_logic;
    enable    : in  std_logic;
    a2_q16    : in  signed(17 downto 0);
    a3_q16    : in  signed(17 downto 0);
    in_data   : in  std_logic_vector(GC_DATA_WIDTH - 1 downto 0);
    in_valid  : in  std_logic;
    out_data  : out std_logic_vector(GC_DATA_WIDTH - 1 downto 0);
    out_valid : out std_logic
  );
end entity;

architecture rtl of poly_corrector is
  constant C_W  : positive := GC_DATA_WIDTH;
  constant C_FS : natural  := C_W - 1;  -- fraction bits of x

  -- Round-half-up arithmetic shift right
  function rshift_rnd(v : signed; n : natural) return signed is
    variable r : signed(v'length downto 0);
  begin
    r := resize(v, v'length + 1) + shift_left(to_signed(1, v'length + 1), n - 1);
    return shift_right(r, n);
  end function;

  signal x1, x2, x3 : signed(C_W - 1 downto 0)     := (others => '0');
  signal sq2        : signed(C_W downto 0)         := (others => '0'); -- x^2, Q1.15 (+sign)
  signal cu3        : signed(C_W downto 0)         := (others => '0'); -- x^3, Q1.15
  signal sq3        : signed(C_W downto 0)         := (others => '0');
  signal t2_4, t3_4 : signed(C_W + 1 downto 0)     := (others => '0');
  signal x4         : signed(C_W - 1 downto 0)     := (others => '0');
  signal en4        : std_logic                    := '0';
  signal vld        : std_logic_vector(5 downto 1) := (others => '0');
  signal y          : signed(C_W - 1 downto 0)     := (others => '0');
begin

  process(clk)
    variable v_sq : signed(2 * C_W - 1 downto 0);
    variable v_cu : signed(2 * C_W downto 0);
    variable v_t2 : signed(C_W + 18 downto 0);
    variable v_t3 : signed(C_W + 18 downto 0);
    variable v_y  : signed(C_W + 3 downto 0);
  begin
    if rising_edge(clk) then
      if rst = '1' then
        vld <= (others => '0');
      else
        vld <= vld(4 downto 1) & in_valid;
      end if;

      -- 1: register input
      x1 <= signed(in_data);

      -- 2: x^2
      v_sq := x1 * x1;
      sq2  <= resize(rshift_rnd(v_sq, C_FS), C_W + 1);
      x2   <= x1;

      -- 3: x^3
      v_cu := sq2 * x2;
      cu3  <= resize(rshift_rnd(v_cu, C_FS), C_W + 1);
      sq3  <= sq2;
      x3   <= x2;

      -- 4: coefficient products (Q1.15 * Q16 -> Q1.15)
      v_t2 := sq3 * a2_q16;
      v_t3 := cu3 * a3_q16;
      t2_4 <= resize(rshift_rnd(v_t2, 16), C_W + 2);
      t3_4 <= resize(rshift_rnd(v_t3, 16), C_W + 2);
      x4   <= x3;
      en4  <= enable;

      -- 5: sum and saturate
      if en4 = '1' then
        v_y := resize(x4, C_W + 4) + resize(t2_4, C_W + 4) + resize(t3_4, C_W + 4);
      else
        v_y := resize(x4, C_W + 4);
      end if;
      y <= saturate(v_y, C_W);
    end if;
  end process;

  out_data  <= std_logic_vector(y);
  out_valid <= vld(5);

end architecture;
