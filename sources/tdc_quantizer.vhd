-- ************************************************************************
-- TDC quantizer for the TDC-augmented delta-sigma ADC
--
-- Timestamps comparator transitions with respect to the fast clock:
--   * coarse: the fast-clock edge at which the comparator level changed,
--             tagged with a caller-supplied tag (modulator phase, DAC bit)
--   * fine:   number of tapped-delay-line taps the most recent transition had
--             already propagated through at that edge
--
-- For a transition detected at edge k the crossing happened at
--   t_cross = t_k - fine * t_tap
-- Outputs 'event', 'fine' and 'tag_out' refer to the same edge, delayed by a
-- fixed pipeline latency.
--
-- With a delay line, the comparator level and the event are taken from the
-- registered first tap, so event and fine code always refer to the same
-- sample (no skew between a separate synchroniser and the line).
-- Fine-code decoders:
--   * ones counter (GC_TDL_ONES_COUNT = true, default): the number of taps that
--     show the new level. Monotonic in the age of the transition whatever the
--     physical order of the taps, so it is immune to bubbles and to the
--     out-of-order taps of a real carry chain. On Agilex 5 both 10-bit halves
--     of a 20-bit LAB receive their carry at the same instant (lookahead) and
--     then ripple, while the next LAB starts before the previous one has
--     finished, so the sampled taps are neither unique nor in order. A second
--     transition within the line's span (comparator chatter) does corrupt it.
--   * leading run: the length of the leading run of taps that show the new
--     level (after a majority-of-3 bubble filter), i.e. the age of the MOST
--     RECENT transition. Immune to chatter, but needs a monotonic line.
-- Either way fine <= taps per clock cycle (for a line longer than a cycle).
--
-- Delay line: in hardware an inferred carry chain (wide adder) is used, and
-- every GC_TDL_STRIDE-th carry bit is sampled. The first sampling register
-- must take the adder sum bit directly (see g_hw) so it packs into the same
-- ALM. RTL
-- simulators model it with zero delay, so for simulation a transport-delay
-- chain is selected with GC_SIM_TAP_DELAY_PS > 0. GC_TDL_LENGTH = 0 gives a
-- coarse-only TDC (fine = 0).
-- ************************************************************************

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.dsp_utils_pkg.all;

entity tdc_quantizer is
  generic(
    GC_TDL_LENGTH       : natural  := 64; -- Number of delay-line taps (0 = coarse only)
    GC_TAG_WIDTH        : positive := 4;
    GC_TDL_STRIDE       : positive := 1; -- Hardware: carry-chain bits per sampled tap
    GC_TDL_ONES_COUNT   : boolean  := true; -- Fine code = taps showing the new level (else leading run)
    GC_SIM_TAP_DELAY_PS : natural  := 0; -- Simulation-only tap delay (0 = synthesisable carry chain)
    GC_SIM_WIDE_EVERY   : natural  := 0  -- Simulation-only: every Nth tap is 4x slower (0 = uniform)
  );
  port(
    clk       : in  std_logic;          -- Fast TDC clock (400 MHz)
    reset     : in  std_logic;
    comp_in   : in  std_logic;          -- Asynchronous comparator output
    tag_in    : in  std_logic_vector(GC_TAG_WIDTH - 1 downto 0); -- Tag value before the edge
    comp_sync : out std_logic;          -- Metastability-safe comparator level (2 FF)
    event     : out std_logic;          -- Comparator changed in the interval ending at the tagged edge
    tag_out   : out std_logic_vector(GC_TAG_WIDTH - 1 downto 0);
    fine      : out unsigned(clog2(GC_TDL_LENGTH + 1) downto 0) -- Taps already passed at that edge
  );
end entity;

architecture rtl of tdc_quantizer is

  constant C_N       : natural := GC_TDL_LENGTH;
  constant C_FW      : natural := clog2(C_N + 1) + 1;
  constant C_GROUP   : natural := 8;
  constant C_NGROUPS : natural := (C_N + C_GROUP - 1) / C_GROUP;
  constant C_NP1     : positive := maximum(C_NGROUPS, 1);
  constant C_TREE_LV : natural := clog2(C_NP1); -- Pipelined adder-tree levels over the group counts
  constant C_LAT     : positive := 4 + C_TREE_LV; -- Stage of the fine code (ev_pipe(1) is stage 1)
  constant C_NB      : natural := C_NGROUPS * C_GROUP; -- Padded line length

  subtype T_TAG is std_logic_vector(GC_TAG_WIDTH - 1 downto 0);
  type T_TAG_PIPE    is array (0 to C_LAT + 1) of T_TAG;
  type T_GROUP_ARRAY is array (0 to C_NGROUPS) of unsigned(3 downto 0);
  type T_PART_ARRAY  is array (0 to C_NP1 - 1) of unsigned(C_FW - 1 downto 0);
  type T_TREE        is array (0 to C_TREE_LV) of T_PART_ARRAY;

  signal s0, s1, s2 : std_logic := '0';

  signal taps      : std_logic_vector(C_N downto 0) := (others => '0'); -- one spare bit for C_N = 0
  signal taps_q    : std_logic_vector(C_N downto 0) := (others => '0'); -- first sample (sim / coarse)
  signal taps_hw_q : std_logic_vector(C_N downto 0) := (others => '0'); -- first sample (carry chain)
  signal taps_s1   : std_logic_vector(C_N downto 0); -- first sample, whichever line is used
  signal taps_q2   : std_logic_vector(C_N downto 0) := (others => '0');
  signal taps_q3_0 : std_logic := '0';
  signal lvl_loop  : std_logic := '0'; -- Copy of taps_q2(0) for comp_sync: taps_q2(0) fans out to every match bit
  attribute preserve : boolean;
  attribute preserve of lvl_loop : signal is true;
  signal lvl       : std_logic;
  signal lvl_prev  : std_logic;

  -- Fine-code pipeline
  signal match_a  : std_logic_vector(C_NB downto 0)        := (others => '0');
  signal pin_b    : std_logic_vector(C_NB downto 0)        := (others => '0'); -- Intra-group prefix AND
  signal gall_b   : std_logic_vector(C_NGROUPS downto 0)   := (others => '0'); -- Group fully matching
  signal grp_loc  : T_GROUP_ARRAY                          := (others => (others => '0')); -- Ones within each group
  signal gpre_c   : std_logic_vector(C_NGROUPS downto 0)   := (others => '0'); -- All earlier groups fully matching
  signal tree     : T_TREE                                 := (others => (others => (others => '0'))); -- tree(0): group counts
  signal ev_pipe  : std_logic_vector(0 to C_LAT)           := (others => '0');
  signal tag_pipe : T_TAG_PIPE                             := (others => (others => '0'));

  attribute altera_attribute : string;
  attribute altera_attribute of s0 : signal is "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS";
  attribute altera_attribute of s1 : signal is "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS";

begin

  -- ========================================================================
  -- Tapped delay line: taps(i) takes the comparator level once the edge has
  -- propagated through i delay elements
  -- ========================================================================
  g_tdl : if C_N > 0 generate

    g_sim : if GC_SIM_TAP_DELAY_PS > 0 generate
      signal chain : std_logic_vector(0 to C_N - 1) := (others => '0');
    begin
      chain(0) <= comp_in;
      g_link : for i in 1 to C_N - 1 generate
        -- synthesis translate_off
        g_norm : if GC_SIM_WIDE_EVERY = 0 or i mod GC_SIM_WIDE_EVERY /= 0 generate
          chain(i) <= transport chain(i - 1) after GC_SIM_TAP_DELAY_PS * 1 ps;
        end generate;
        g_wide : if GC_SIM_WIDE_EVERY > 0 and i mod GC_SIM_WIDE_EVERY = 0 generate
          chain(i) <= transport chain(i - 1) after 4 * GC_SIM_TAP_DELAY_PS * 1 ps;
        end generate;
        -- synthesis translate_on
      end generate;
      g_map : for i in 0 to C_N - 1 generate
        taps(i) <= chain(i);
      end generate;
    end generate;

    g_hw : if GC_SIM_TAP_DELAY_PS = 0 generate
      -- Carry chain: ones + hit. The carry (and therefore NOT sum) follows
      -- 'hit' tap by tap. The all-ones operand comes from a preserved register
      -- so synthesis cannot constant-fold the adder away. It powers up as all
      -- ones and is never reset: flipping it would move every tap (including
      -- tap 0) at once and look like a transition through the whole line.
      constant C_CHAIN : positive := C_N * GC_TDL_STRIDE;
      signal ones_reg : unsigned(C_CHAIN - 1 downto 0) := (others => '1');
      signal hit_vec  : unsigned(C_CHAIN - 1 downto 0);
      signal sum      : unsigned(C_CHAIN - 1 downto 0);
      signal sum_q    : std_logic_vector(C_N - 1 downto 0) := (others => '0'); -- '0': a '1' power-up adds an inverter LUT
      attribute preserve : boolean;
      attribute preserve of ones_reg : signal is true;
    begin
      p_ones : process(clk)
      begin
        if rising_edge(clk) then
          ones_reg <= (others => '1');
        end if;
      end process;

      hit_vec <= (C_CHAIN - 1 downto 1 => '0') & comp_in;
      sum     <= ones_reg + hit_vec;

      -- Sample the raw sum bits so each tap register packs into the ALM of
      -- its adder bit (direct sum -> register path). Any logic between the
      -- carry chain and the first register (e.g. an inverter) forces the
      -- register out of the ALM, and the routing skew to the scattered
      -- registers (hundreds of ps per tap) swamps the carry delay. For the
      -- same reason 'sum' must not carry a keep attribute: it becomes a
      -- separate LUT buffer in another LAB.
      p_tap_sample : process(clk)
      begin
        if rising_edge(clk) then
          for i in 0 to C_N - 1 loop
            sum_q(i) <= sum(i * GC_TDL_STRIDE);
          end loop;
        end if;
      end process;

      g_tap : for i in 0 to C_N - 1 generate
        taps_hw_q(i) <= not sum_q(i);
      end generate;
    end generate;

  end generate;

  -- ========================================================================
  -- Sampling, synchronisation and comparator level
  -- ========================================================================
  p_sync : process(clk)
  begin
    if rising_edge(clk) then
      s0        <= comp_in;
      s1        <= s0;
      s2        <= s1;
      taps_q    <= taps;
      taps_q2   <= taps_s1;
      lvl_loop  <= taps_s1(0);
      taps_q3_0 <= taps_q2(0);
    end if;
  end process;

  taps_s1 <= taps_hw_q when C_N > 0 and GC_SIM_TAP_DELAY_PS = 0 else taps_q;

  -- After edge k+1: lvl = comp(t_k), lvl_prev = comp(t_k-1), taps_q2 = taps(t_k)
  g_lvl_tdl : if C_N > 0 generate
    lvl      <= taps_q2(0);
    lvl_prev <= taps_q3_0;
  end generate;
  g_lvl_coarse : if C_N = 0 generate
    lvl      <= s1;
    lvl_prev <= s2;
  end generate;

  comp_sync <= lvl_loop when C_N > 0 else lvl;

  -- ========================================================================
  -- Fine code: taps showing the new level (ones counter), or the leading run
  -- of bubble-filtered taps showing it
  --   A: match vector          B: bubble filter + intra-group prefix AND
  --   C: group prefix + count  D: masked group counts   E: pipelined adder tree
  -- With the ones counter B passes the match bits through and every group
  -- counts, so the same pipeline (and latency) serves both decoders.
  -- ========================================================================
  p_fine : process(clk)
    variable v_tag  : T_TAG;
    variable v_m    : std_logic_vector(C_NB + 1 downto 0);
    variable v_f    : std_logic;
    variable v_and  : std_logic;
    variable v_gp   : std_logic;
    variable v_cnt  : unsigned(3 downto 0);
  begin
    if rising_edge(clk) then
      if reset = '1' then
        ev_pipe <= (others => '0');
      else
        -- Tag of edge k is the value before edge k; align it with taps_q2 / lvl
        tag_pipe(0) <= tag_in;
        tag_pipe(1) <= tag_pipe(0);
        ev_pipe(1)  <= lvl xor lvl_prev;
        for i in 2 to C_LAT loop
          ev_pipe(i) <= ev_pipe(i - 1);
        end loop;
        for i in 2 to C_LAT + 1 loop
          tag_pipe(i) <= tag_pipe(i - 1);
        end loop;

        -- A
        match_a <= (others => '0');
        for i in 0 to C_N - 1 loop
          match_a(i) <= not (taps_q2(i) xor lvl);
        end loop;

        -- B
        v_m := '0' & match_a;
        for g in 0 to C_NGROUPS - 1 loop
          v_and := '1';
          for b in 0 to C_GROUP - 1 loop
            if g * C_GROUP + b = 0 then
              v_f := v_m(0);           -- tap 0 defines the level
            elsif g * C_GROUP + b < C_N then
              v_f := (v_m(g * C_GROUP + b - 1) and v_m(g * C_GROUP + b)) or
                     (v_m(g * C_GROUP + b) and v_m(g * C_GROUP + b + 1)) or
                     (v_m(g * C_GROUP + b - 1) and v_m(g * C_GROUP + b + 1));
            else
              v_f := '0';
            end if;
            v_and := v_and and v_f;
            if not GC_TDL_ONES_COUNT then
              pin_b(g * C_GROUP + b) <= v_and;
            elsif g * C_GROUP + b < C_N then
              pin_b(g * C_GROUP + b) <= v_m(g * C_GROUP + b);
            else
              pin_b(g * C_GROUP + b) <= '0';
            end if;
          end loop;
          if GC_TDL_ONES_COUNT then
            gall_b(g) <= '1';
          else
            gall_b(g) <= v_and;
          end if;
        end loop;

        -- C: the leading-run count within a group and whether all earlier groups matched
        v_gp := '1';
        for g in 0 to C_NGROUPS - 1 loop
          v_cnt := (others => '0');
          for b in 0 to C_GROUP - 1 loop
            if pin_b(g * C_GROUP + b) = '1' then
              v_cnt := v_cnt + 1;
            end if;
          end loop;
          grp_loc(g) <= v_cnt;
          gpre_c(g)  <= v_gp;
          v_gp       := v_gp and gall_b(g);
        end loop;

        -- D
        for g in 0 to C_NGROUPS - 1 loop
          if gpre_c(g) = '1' then
            tree(0)(g) <= resize(grp_loc(g), C_FW);
          else
            tree(0)(g) <= (others => '0');
          end if;
        end loop;

        -- E: one adder per level keeps the 400 MHz paths short
        for lv in 0 to C_TREE_LV - 1 loop
          for i in 0 to C_NP1 - 1 loop
            if 2 * i + 1 < C_NP1 then
              tree(lv + 1)(i) <= tree(lv)(2 * i) + tree(lv)(2 * i + 1);
            elsif 2 * i < C_NP1 then
              tree(lv + 1)(i) <= tree(lv)(2 * i);
            else
              tree(lv + 1)(i) <= (others => '0');
            end if;
          end loop;
        end loop;
      end if;
    end if;
  end process;

  event   <= ev_pipe(C_LAT);
  tag_out <= tag_pipe(C_LAT + 1);
  fine    <= tree(C_TREE_LV)(0);

end architecture;
