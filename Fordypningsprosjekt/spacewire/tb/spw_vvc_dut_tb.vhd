--==========================================================================================
-- Description: SpaceWire VVC demo testbench against SpaceWire Light (spwstream).
--   The VVC is the far end of the DUT's SpaceWire link. Packets sent by the VVC are
--   checked at the DUT's receive FIFO, and packets written to the DUT's transmit FIFO
--   are checked at the VVC.
--
--   Structure follows bitvis_vip_uart/tb/uvvm_demo_tb.vhd: the harness (spw_vvc_dut_th)
--   holds DUT, VVC and clock; p_main holds helpers, one procedure per test, and the
--   test list at the end.
--
--   GC_RUN_CLOCKS sets the Run bit period of both endpoints in 10 ns clock cycles
--   (10 -> 10 Mbit/s, 4 -> 25 Mbit/s).
--==========================================================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library uvvm_util;
context uvvm_util.uvvm_util_context;

library uvvm_vvc_framework;
context uvvm_vvc_framework.vvc_framework_context;

library vip_spw;
context vip_spw.vvc_context;

use work.spw_dut_fifo_pkg.all;

entity spw_vvc_dut_tb is
  generic (
    GC_RUN_CLOCKS : positive := 10
  );
end entity spw_vvc_dut_tb;

architecture func of spw_vvc_dut_tb is

  constant C_SCOPE        : string := "SPW DUT TB";
  constant C_TEST_NAME    : string := "spw_vvc_dut_" & to_string(100 / GC_RUN_CLOCKS) & "mbit";
  constant C_TIMEOUT      : time   := 500 us;
  constant C_FIFO_TIMEOUT : time   := 200 us;

  -- Deterministic test data: byte i = seed + 37 * i (mod 256)
  function make_packet(
    constant length : natural;
    constant seed   : natural
  ) return t_spw_data_array is
    variable v_packet : t_spw_data_array(0 to length - 1);
  begin
    for i in v_packet'range loop
      v_packet(i) := std_logic_vector(to_unsigned((seed + 37 * i) mod 256, 8));
    end loop;
    return v_packet;
  end function;

  constant C_EMPTY : t_spw_data_array(0 to -1) := (others => x"00");

  signal clk               : std_logic;
  signal rst               : std_logic := '1';
  signal linkdis           : std_logic := '0';
  signal expect_link_error : boolean   := false;
  signal running           : std_logic;
  signal txwrite, txflag   : std_logic := '0';
  signal txdata            : std_logic_vector(7 downto 0) := x"00";
  signal txrdy             : std_logic;
  signal rxread            : std_logic := '0';
  signal rxvalid, rxflag   : std_logic;
  signal rxdata            : std_logic_vector(7 downto 0);

begin

  --==========================================================================================
  -- Test harness: UVVM engine, clock, DUT and SpaceWire VVC
  --==========================================================================================
  i_test_harness : entity work.spw_vvc_dut_th
    generic map (
      GC_RUN_CLOCKS => GC_RUN_CLOCKS
    )
    port map (
      rst               => rst,
      linkdis           => linkdis,
      expect_link_error => expect_link_error,
      running           => running,
      clk               => clk,
      txwrite           => txwrite,
      txflag            => txflag,
      txdata            => txdata,
      txrdy             => txrdy,
      rxread            => rxread,
      rxvalid           => rxvalid,
      rxflag            => rxflag,
      rxdata            => rxdata
    );


  --==========================================================================================
  -- p_main: test sequencer
  --==========================================================================================
  p_main : process

    ----------------------------------------------------------------------------
    -- Helpers: DUT application FIFOs
    ----------------------------------------------------------------------------
    procedure dut_write(
      constant data_array  : t_spw_data_array;
      constant termination : t_spw_packet_termination;
      constant msg         : string
    ) is
    begin
      dut_write_packet(data_array, termination, msg, clk, txrdy, txwrite, txflag, txdata, C_FIFO_TIMEOUT, C_SCOPE);
    end procedure;

    procedure dut_expect(
      constant data_array  : t_spw_data_array;
      constant termination : t_spw_packet_termination;
      constant msg         : string
    ) is
    begin
      dut_expect_packet(data_array, termination, msg, clk, rxvalid, rxflag, rxdata, rxread, C_FIFO_TIMEOUT, C_SCOPE);
    end procedure;

    ----------------------------------------------------------------------------
    -- test_link_initialization
    -- A packet is queued on the VVC while the DUT is still in reset. Releasing reset
    -- must bring both ends to Run, after which the packet is delivered.
    ----------------------------------------------------------------------------
    procedure test_link_initialization(constant dummy : t_void) is
      constant C_PACKET : t_spw_data_array := make_packet(4, 1);
    begin
      log(ID_LOG_HDR, "Link initialization with a packet queued during startup", C_SCOPE);
      spw_transmit(SPW_VVCT, 0, C_PACKET, "Queued before the DUT leaves reset");
      wait until falling_edge(clk);
      rst <= '0';
      await_value(running, '1', 0 ns, C_TIMEOUT, ERROR, "DUT reaches Run", C_SCOPE);
      dut_expect(C_PACKET, SPW_EOP, "Startup packet at DUT");
      await_completion(SPW_VVCT, 0, TX, C_TIMEOUT);
    end procedure;

    ----------------------------------------------------------------------------
    -- test_bidirectional_flow_control
    -- Both directions are loaded with more data than the receiving side can buffer:
    --   VVC -> DUT: 80 bytes into a 64-entry DUT FIFO that is not read yet.
    --   DUT -> VVC: 24 bytes into an 8-entry VVC buffer with no receive pending.
    -- The transfers can only complete when the receivers start reading. A sender that
    -- ignored its credit would be caught by the receiver: the DUT raises errcred (checked
    -- by the harness monitor) and the VVC raises a SPW_CREDIT_ERROR alert.
    ----------------------------------------------------------------------------
    procedure test_bidirectional_flow_control(constant dummy : t_void) is
      constant C_TO_DUT   : t_spw_data_array := make_packet(80, 11);
      constant C_FROM_DUT : t_spw_data_array := make_packet(24, 42);
      constant C_STALL    : time := 200 us;  -- Longer than either transfer would take unthrottled
    begin
      log(ID_LOG_HDR, "Flow control in both directions at the same time", C_SCOPE);
      spw_transmit(SPW_VVCT, 0, C_TO_DUT, "80 bytes towards the DUT");
      dut_write(C_FROM_DUT, SPW_EOP, "24 bytes towards the VVC");
      wait for C_STALL;
      check_value(running, '1', ERROR, "Link stays in Run while both receivers are full", C_SCOPE);

      spw_expect(SPW_VVCT, 0, C_FROM_DUT, "Packet at VVC after the stall", timeout => C_TIMEOUT);
      dut_expect(C_TO_DUT, SPW_EOP, "Long packet at DUT");
      await_completion(SPW_VVCT, 0, TX, C_TIMEOUT);
      await_completion(SPW_VVCT, 0, RX, C_TIMEOUT);
    end procedure;

    ----------------------------------------------------------------------------
    -- test_packet_termination
    -- EEP termination and empty packets in both directions.
    ----------------------------------------------------------------------------
    procedure test_packet_termination(constant dummy : t_void) is
      constant C_SHORT : t_spw_data_array := make_packet(3, 7);
    begin
      log(ID_LOG_HDR, "EEP termination and empty packets in both directions", C_SCOPE);
      spw_transmit(SPW_VVCT, 0, C_SHORT, "EEP packet to DUT", termination => SPW_EEP);
      spw_transmit(SPW_VVCT, 0, C_EMPTY, "Empty packet to DUT");
      dut_expect(C_SHORT, SPW_EEP, "EEP packet at DUT");
      dut_expect(C_EMPTY, SPW_EOP, "Empty packet at DUT");

      spw_expect(SPW_VVCT, 0, C_SHORT, "EEP packet at VVC", termination => SPW_EEP, timeout => C_TIMEOUT);
      spw_expect(SPW_VVCT, 0, C_EMPTY, "Empty EEP packet at VVC", termination => SPW_EEP, timeout => C_TIMEOUT);
      dut_write(C_SHORT, SPW_EEP, "EEP packet to VVC");
      dut_write(C_EMPTY, SPW_EEP, "Empty EEP packet to VVC");
      await_completion(SPW_VVCT, 0, RX, C_TIMEOUT);
    end procedure;

    ----------------------------------------------------------------------------
    -- test_oversized_packet
    -- The DUT sends one byte more than a VVC result can hold. The VVC reports an error,
    -- returns the bytes that fit, and the following packet is still received correctly.
    ----------------------------------------------------------------------------
    procedure test_oversized_packet(constant dummy : t_void) is
      constant C_OVERSIZED : t_spw_data_array := make_packet(C_SPW_VVC_MAX_PACKET_LENGTH + 1, 9);
      constant C_NEXT      : t_spw_data_array := make_packet(5, 13);
      variable v_big    : natural;
      variable v_result : t_vvc_result;
    begin
      log(ID_LOG_HDR, "Packet longer than the VVC result buffer", C_SCOPE);
      spw_receive(SPW_VVCT, 0, "Receive oversized packet", timeout => C_TIMEOUT);
      v_big := get_last_received_cmd_idx(SPW_VVCT, 0, RX);
      spw_expect(SPW_VVCT, 0, C_NEXT, "Packet after the oversized one", timeout => C_TIMEOUT);
      increment_expected_alerts_and_stop_limit(ERROR, 1, "VVC reports that the packet did not fit", C_SCOPE);
      dut_write(C_OVERSIZED, SPW_EOP, "Oversized packet to VVC");
      dut_write(C_NEXT, SPW_EOP, "Following packet to VVC");
      await_completion(SPW_VVCT, 0, RX, C_TIMEOUT);

      fetch_result(SPW_VVCT, 0, RX, v_big, v_result, "Oversized packet result");
      check_value(not v_result.success, ERROR, "Oversized packet is marked unsuccessful", C_SCOPE);
      check_value(v_result.packet.length, C_SPW_VVC_MAX_PACKET_LENGTH, ERROR, "Bytes that fit are returned", C_SCOPE);
      check_value(v_result.packet.data = C_OVERSIZED(0 to C_SPW_VVC_MAX_PACKET_LENGTH - 1), ERROR,
                  "Returned bytes match the start of the packet", C_SCOPE);
    end procedure;

    ----------------------------------------------------------------------------
    -- test_link_recovery
    -- The DUT link is disabled for a short time. The VVC detects the disconnect,
    -- reconnects automatically, and traffic works again in both directions.
    ----------------------------------------------------------------------------
    procedure test_link_recovery(constant dummy : t_void) is
      constant C_TO_DUT   : t_spw_data_array := make_packet(6, 21);
      constant C_FROM_DUT : t_spw_data_array := make_packet(6, 22);
      variable v_status   : t_spw_link_status;
    begin
      log(ID_LOG_HDR, "Disconnect and automatic reconnect", C_SCOPE);
      increment_expected_alerts_and_stop_limit(ERROR, 1, "VVC detects the disconnect", C_SCOPE);
      expect_link_error <= true;
      linkdis <= '1';
      wait for 5 us;
      linkdis <= '0';
      await_value(running, '1', 0 ns, C_TIMEOUT, ERROR, "DUT is back in Run", C_SCOPE);
      spw_await_link_phase(0, SPW_LINK_RUN, C_TIMEOUT, "VVC is back in Run", ERROR, C_SCOPE);
      -- When disabled, the DUT drives Data and Strobe to 0. That last change is a valid
      -- Data/Strobe transition, so the VVC reads one extra bit. If it lands on a character
      -- header, a parity error is detected before the 850 ns disconnect timeout. Which of
      -- the two is seen depends on where in the character the DUT stopped.
      v_status := spw_get_link_status(0);
      check_value(v_status.errors, 1, ERROR, "VVC counted one link error", C_SCOPE);
      check_value(v_status.last_error = SPW_DISCONNECT or v_status.last_error = SPW_PARITY_ERROR, ERROR,
                  "VVC classified it as disconnect or parity error (was " &
                  to_upper(t_spw_link_error'image(v_status.last_error)) & ")", C_SCOPE);
      wait for 10 us;
      expect_link_error <= false;

      spw_transmit(SPW_VVCT, 0, C_TO_DUT, "Packet to DUT after reconnect");
      dut_expect(C_TO_DUT, SPW_EOP, "Packet at DUT after reconnect");
      spw_expect(SPW_VVCT, 0, C_FROM_DUT, "Packet at VVC after reconnect", timeout => C_TIMEOUT);
      dut_write(C_FROM_DUT, SPW_EOP, "Packet to VVC after reconnect");
      await_completion(SPW_VVCT, 0, RX, C_TIMEOUT);
    end procedure;

    ----------------------------------------------------------------------------
    -- test_bit_rate_change
    -- The VVC changes its Run rate to 20 Mbit/s while the link is running. The DUT
    -- receiver recovers the clock from Data/Strobe, so it must follow without errors.
    ----------------------------------------------------------------------------
    procedure test_bit_rate_change(constant dummy : t_void) is
      constant C_PACKET : t_spw_data_array := make_packet(30, 31);
    begin
      log(ID_LOG_HDR, "VVC changes its Run rate to 20 Mbit/s while running", C_SCOPE);
      spw_set_bit_time(SPW_VVCT, 0, 50 ns, "20 Mbit/s towards the DUT");
      spw_transmit(SPW_VVCT, 0, C_PACKET, "Packet at 20 Mbit/s");
      dut_expect(C_PACKET, SPW_EOP, "Packet at DUT after the rate change");
      await_completion(SPW_VVCT, 0, TX, C_TIMEOUT);
      spw_set_bit_time(SPW_VVCT, 0, GC_RUN_CLOCKS * 10 ns, "Back to the test rate");
      await_completion(SPW_VVCT, 0, TX, C_TIMEOUT);
      check_value(spw_get_link_status(0).errors, 0, ERROR, "No link errors after the rate change", C_SCOPE);
    end procedure;

    ----------------------------------------------------------------------------
    -- test_link_stop_and_restart
    -- The VVC stops its link (the DUT sees a disconnect) and starts it again. Both
    -- ends must come back to Run, and a packet sent afterwards must arrive.
    ----------------------------------------------------------------------------
    procedure test_link_stop_and_restart(constant dummy : t_void) is
    begin
      log(ID_LOG_HDR, "VVC stops and restarts the link", C_SCOPE);
      expect_link_error <= true;  -- The DUT will report the disconnect
      spw_link_stop(SPW_VVCT, 0, "Stop the VVC link");
      await_value(running, '0', 0 ns, 10 us, ERROR, "DUT leaves Run", C_SCOPE);
      spw_link_start(SPW_VVCT, 0, "Start the VVC link again");
      spw_await_link_phase(0, SPW_LINK_RUN, C_TIMEOUT, "VVC back in Run", ERROR, C_SCOPE);
      await_value(running, '1', 0 ns, C_TIMEOUT, ERROR, "DUT back in Run", C_SCOPE);
      wait for 10 us;
      expect_link_error <= false;
      spw_transmit(SPW_VVCT, 0, C_EMPTY, "Empty packet after restart");
      dut_expect(C_EMPTY, SPW_EOP, "Empty packet at DUT after restart");
      check_value(spw_get_link_status(0).errors, 0, ERROR, "A stop is not a link error", C_SCOPE);
    end procedure;

  begin
    await_uvvm_initialization(VOID);
    set_log_file_name(C_TEST_NAME & "_Log.txt");
    set_alert_file_name(C_TEST_NAME & "_Alert.txt");
    disable_log_msg(ALL_MESSAGES);
    enable_log_msg(ID_LOG_HDR);
    enable_log_msg(ID_SEQUENCER);
    enable_log_msg(ID_SEQUENCER_SUB);
    enable_log_msg(ID_POS_ACK);
    enable_log_msg(ID_UVVM_SEND_CMD);
    disable_log_msg(SPW_VVCT, ALL_INSTANCES, ALL_CHANNELS, ALL_MESSAGES);
    enable_log_msg(SPW_VVCT, ALL_INSTANCES, ALL_CHANNELS, ID_BFM);
    log(ID_LOG_HDR_XL, "SpaceWire VVC against SpaceWire Light: " & C_TEST_NAME, C_SCOPE);

    ----------------------------------------------------------------------------
    -- Tests
    ----------------------------------------------------------------------------
    test_link_initialization(VOID);
    test_bidirectional_flow_control(VOID);
    test_packet_termination(VOID);
    test_oversized_packet(VOID);
    test_bit_rate_change(VOID);
    test_link_recovery(VOID);
    test_link_stop_and_restart(VOID);

    ----------------------------------------------------------------------------
    -- End of test
    ----------------------------------------------------------------------------
    wait for 10 us;
    check_value(running, '1', ERROR, "DUT is still in Run", C_SCOPE);
    check_value(rxvalid, '0', ERROR, "DUT RX FIFO has no unexpected data", C_SCOPE);
    report_alert_counters(FINAL);
    log(ID_LOG_HDR, "SIMULATION COMPLETED", C_SCOPE);
    std.env.stop;
    wait;
  end process p_main;

  --==========================================================================================
  -- p_watchdog
  --==========================================================================================
  p_watchdog : process
  begin
    wait for 10 ms;
    alert(TB_FAILURE, "Watchdog expired", C_SCOPE);
    wait;
  end process;

end architecture func;
