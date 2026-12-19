--==========================================================================================
-- Description: Test harness for the SpaceWire VVC against SpaceWire Light (spwstream).
--   Contains the UVVM engine, clock, DUT, SpaceWire VVC and a DUT status monitor.
--   The serial link connects the VVC and the DUT. The DUT's application FIFOs and
--   link controls are brought out to the test sequencer in spw_vvc_dut_tb.
--==========================================================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library uvvm_util;
context uvvm_util.uvvm_util_context;

library uvvm_vvc_framework;
use uvvm_vvc_framework.ti_vvc_framework_support_pkg.all;

library vip_spw;
use vip_spw.spw_link_pkg.all;

library spw_core;
use spw_core.spwpkg.all;

entity spw_vvc_dut_th is
  generic (
    GC_CLK_PERIOD : time     := 10 ns;
    GC_RUN_CLOCKS : positive := 10;   -- Run bit period in clock cycles for both endpoints
    GC_SCOPE      : string   := "SPW DUT TH"
  );
  port (
    -- Reset and link control
    rst               : in  std_logic;
    linkdis           : in  std_logic;
    expect_link_error : in  boolean;   -- Suppress the DUT error check during fault tests
    running           : out std_logic;

    -- DUT transmit FIFO (sequencer writes)
    clk     : out std_logic;
    txwrite : in  std_logic;
    txflag  : in  std_logic;
    txdata  : in  std_logic_vector(7 downto 0);
    txrdy   : out std_logic;

    -- DUT receive FIFO (sequencer reads)
    rxread  : in  std_logic;
    rxvalid : out std_logic;
    rxflag  : out std_logic;
    rxdata  : out std_logic_vector(7 downto 0)
  );
end entity spw_vvc_dut_th;

architecture struct of spw_vvc_dut_th is

  -- The VVC's receive buffer is kept small (eight N-Chars) to exercise flow control.
  function vvc_link_config return t_spw_link_config is
    variable v_config : t_spw_link_config := C_SPW_LINK_CONFIG_DEFAULT;
  begin
    v_config.run_bit_time := GC_RUN_CLOCKS * GC_CLK_PERIOD;
    v_config.rx_capacity  := 8;
    return v_config;
  end function;

  signal clk_i                          : std_logic := '0';
  signal vvc_to_dut_d, vvc_to_dut_s     : std_logic;
  signal dut_to_vvc_d, dut_to_vvc_s     : std_logic;
  signal started, connecting, running_i : std_logic;
  signal errdisc, errpar, erresc, errcred : std_logic;

begin

  --==========================================================================================
  -- UVVM engine and clock
  --==========================================================================================
  i_ti_uvvm_engine : entity uvvm_vvc_framework.ti_uvvm_engine;

  clk_i   <= not clk_i after GC_CLK_PERIOD / 2;
  clk     <= clk_i;
  running <= running_i;

  --==========================================================================================
  -- SpaceWire VVC (instance 0)
  --==========================================================================================
  i1_spw_vvc : entity vip_spw.spw_vvc
    generic map (
      GC_INSTANCE_IDX    => 0,
      GC_SPW_LINK_CONFIG => vvc_link_config
    )
    port map (
      data_in    => dut_to_vvc_d,
      strobe_in  => dut_to_vvc_s,
      data_out   => vvc_to_dut_d,
      strobe_out => vvc_to_dut_s
    );

  --==========================================================================================
  -- DUT: SpaceWire Light with generic TX/RX and 64-entry application FIFOs
  --==========================================================================================
  i_dut : entity spw_core.spwstream
    generic map (
      sysfreq         => real(1 sec / GC_CLK_PERIOD),
      rximpl          => impl_generic,
      tximpl          => impl_generic,
      rxchunk         => 1,
      rxfifosize_bits => 6,
      txfifosize_bits => 6
    )
    port map (
      clk        => clk_i,
      rxclk      => '0',
      txclk      => '0',
      rst        => rst,
      autostart  => '0',
      linkstart  => '1',
      linkdis    => linkdis,
      txdivcnt   => std_logic_vector(to_unsigned(GC_RUN_CLOCKS - 1, 8)),
      tick_in    => '0',
      ctrl_in    => "00",
      time_in    => "000000",
      txwrite    => txwrite,
      txflag     => txflag,
      txdata     => txdata,
      txrdy      => txrdy,
      txhalff    => open,
      tick_out   => open,
      ctrl_out   => open,
      time_out   => open,
      rxvalid    => rxvalid,
      rxhalff    => open,
      rxflag     => rxflag,
      rxdata     => rxdata,
      rxread     => rxread,
      started    => started,
      connecting => connecting,
      running    => running_i,
      errdisc    => errdisc,
      errpar     => errpar,
      erresc     => erresc,
      errcred    => errcred,
      spw_di     => vvc_to_dut_d,
      spw_si     => vvc_to_dut_s,
      spw_do     => dut_to_vvc_d,
      spw_so     => dut_to_vvc_s
    );

  --==========================================================================================
  -- DUT monitor: log link state changes and flag unexpected DUT link errors
  --==========================================================================================
  p_dut_monitor : process(clk_i)
    variable v_previous : std_logic_vector(2 downto 0) := "UUU";
    variable v_state    : std_logic_vector(2 downto 0);
  begin
    if rising_edge(clk_i) then
      if not expect_link_error and (errdisc or errpar or erresc or errcred) = '1' then
        alert(ERROR, "DUT reported a link error: errdisc=" & to_string(errdisc) & " errpar=" & to_string(errpar) &
              " erresc=" & to_string(erresc) & " errcred=" & to_string(errcred), GC_SCOPE);
      end if;
      v_state := started & connecting & running_i;
      if v_state /= v_previous then
        if running_i = '1' then
          log(ID_SEQUENCER_SUB, "DUT link state: Run", GC_SCOPE);
        elsif connecting = '1' then
          log(ID_SEQUENCER_SUB, "DUT link state: Connecting", GC_SCOPE);
        elsif started = '1' then
          log(ID_SEQUENCER_SUB, "DUT link state: Started", GC_SCOPE);
        else
          log(ID_SEQUENCER_SUB, "DUT link state: Reset/Ready", GC_SCOPE);
        end if;
        v_previous := v_state;
      end if;
    end if;
  end process p_dut_monitor;

end architecture struct;
