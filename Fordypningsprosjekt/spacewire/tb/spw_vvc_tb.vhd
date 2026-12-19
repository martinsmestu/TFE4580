--==========================================================================================
-- Description: SpaceWire VVC testbench, two VVCs connected back to back.
--   Exercises the VVC through its public command API only: link startup, full-duplex
--   packet transfer, packet termination, the packet scoreboard, end-to-end flow control,
--   receive timeout, link status, stop/restart, changing the bit rate while running,
--   partial packets (timeout and link stop in the middle of a packet), and that
--   spw_expect really reports a wrong packet.
--
--   VVC 0 runs at 25 Mbit/s and VVC 1 at 10 Mbit/s, so the two directions also run
--   at different rates. VVC 1 has a receive buffer of only eight N-Chars, so long
--   packets towards it can only get through if flow control works.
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

entity spw_vvc_tb is
end entity spw_vvc_tb;

architecture func of spw_vvc_tb is

  constant C_SCOPE   : string := "SPW VVC TB";
  constant C_TIMEOUT : time   := 500 us;

  -- Link configuration of each VVC
  function link_config(
    constant run_bit_time : time;
    constant rx_capacity  : positive
  ) return t_spw_link_config is
    variable v_config : t_spw_link_config := C_SPW_LINK_CONFIG_DEFAULT;
  begin
    v_config.run_bit_time := run_bit_time;
    v_config.rx_capacity  := rx_capacity;
    return v_config;
  end function;

  constant C_VVC0_CONFIG : t_spw_link_config := link_config(40 ns, 256);
  constant C_VVC1_CONFIG : t_spw_link_config := link_config(100 ns, 8);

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

  -- Wires: VVC 0 TX -> VVC 1 RX and VVC 1 TX -> VVC 0 RX
  signal data_0_to_1, strobe_0_to_1 : std_logic;
  signal data_1_to_0, strobe_1_to_0 : std_logic;

  -- Time between the last two Data/Strobe transitions in each direction = bit period
  signal period_0_to_1, period_1_to_0 : time := 0 ns;

begin

  --==========================================================================================
  -- UVVM engine and the two SpaceWire VVCs
  --==========================================================================================
  i_ti_uvvm_engine : entity uvvm_vvc_framework.ti_uvvm_engine;

  i0_spw_vvc : entity vip_spw.spw_vvc
    generic map (
      GC_INSTANCE_IDX    => 0,
      GC_SPW_LINK_CONFIG => C_VVC0_CONFIG
    )
    port map (
      data_in    => data_1_to_0,
      strobe_in  => strobe_1_to_0,
      data_out   => data_0_to_1,
      strobe_out => strobe_0_to_1
    );

  i1_spw_vvc : entity vip_spw.spw_vvc
    generic map (
      GC_INSTANCE_IDX    => 1,
      GC_SPW_LINK_CONFIG => C_VVC1_CONFIG
    )
    port map (
      data_in    => data_0_to_1,
      strobe_in  => strobe_0_to_1,
      data_out   => data_1_to_0,
      strobe_out => strobe_1_to_0
    );


  --==========================================================================================
  -- Wire monitors: measure the bit period actually used on each direction
  --==========================================================================================
  p_period_0_to_1 : process
    variable v_last : time := 0 ns;
  begin
    wait on data_0_to_1, strobe_0_to_1;
    period_0_to_1 <= now - v_last;
    v_last := now;
  end process;

  p_period_1_to_0 : process
    variable v_last : time := 0 ns;
  begin
    wait on data_1_to_0, strobe_1_to_0;
    period_1_to_0 <= now - v_last;
    v_last := now;
  end process;


  --==========================================================================================
  -- p_main: test sequencer
  --==========================================================================================
  p_main : process

    procedure await_all(constant dummy : t_void) is
    begin
      await_completion(SPW_VVCT, 0, TX, C_TIMEOUT);
      await_completion(SPW_VVCT, 1, TX, C_TIMEOUT);
      await_completion(SPW_VVCT, 0, RX, C_TIMEOUT);
      await_completion(SPW_VVCT, 1, RX, C_TIMEOUT);
    end procedure;

    ----------------------------------------------------------------------------
    -- test_startup_and_full_duplex
    -- Packets are queued before the link is up. Both directions run at the same time.
    ----------------------------------------------------------------------------
    procedure test_startup_and_full_duplex(constant dummy : t_void) is
      constant C_TO_1   : t_spw_data_array := make_packet(20, 1);
      constant C_TO_0   : t_spw_data_array := make_packet(12, 2);
      variable v_status : t_spw_link_status;
    begin
      log(ID_LOG_HDR, "Link startup and simultaneous transfer in both directions", C_SCOPE);
      spw_transmit(SPW_VVCT, 0, C_TO_1, "VVC 0 -> VVC 1, queued during startup");
      spw_transmit(SPW_VVCT, 1, C_TO_0, "VVC 1 -> VVC 0, queued during startup");
      spw_expect(SPW_VVCT, 1, C_TO_1, "Packet at VVC 1", timeout => C_TIMEOUT);
      spw_expect(SPW_VVCT, 0, C_TO_0, "Packet at VVC 0", timeout => C_TIMEOUT);
      await_all(VOID);

      v_status := spw_get_link_status(0);
      check_value(v_status.phase = SPW_LINK_RUN, ERROR, "VVC 0 link is in Run", C_SCOPE);
      check_value(v_status.errors, 0, ERROR, "VVC 0 link has no errors", C_SCOPE);
      check_value(v_status.tx_packets, 1, ERROR, "VVC 0 has sent one packet", C_SCOPE);
      check_value(v_status.rx_packets, 1, ERROR, "VVC 0 has received one packet", C_SCOPE);
    end procedure;

    ----------------------------------------------------------------------------
    -- test_packet_termination
    -- EEP termination, an empty packet, and a maximum-length packet checked by the
    -- scoreboard instead of spw_expect.
    ----------------------------------------------------------------------------
    procedure test_packet_termination(constant dummy : t_void) is
      constant C_SHORT : t_spw_data_array := make_packet(3, 3);
      constant C_EMPTY : t_spw_data_array(0 to -1) := (others => x"00");
      constant C_MAX   : t_spw_data_array := make_packet(C_SPW_VVC_MAX_PACKET_LENGTH, 4);
    begin
      log(ID_LOG_HDR, "EEP, empty and maximum-length packets", C_SCOPE);
      spw_transmit(SPW_VVCT, 1, C_SHORT, "EEP packet", termination => SPW_EEP);
      spw_transmit(SPW_VVCT, 1, C_EMPTY, "Empty packet");
      spw_transmit(SPW_VVCT, 1, C_MAX, "Maximum-length packet");
      spw_expect(SPW_VVCT, 0, C_SHORT, "EEP packet", termination => SPW_EEP, timeout => C_TIMEOUT);
      spw_expect(SPW_VVCT, 0, C_EMPTY, "Empty packet", timeout => C_TIMEOUT);
      spw_vvc_sb.add_expected(0, to_spw_packet(C_MAX));
      spw_receive(SPW_VVCT, 0, TO_SB, "Maximum-length packet to scoreboard", timeout => C_TIMEOUT);
      await_all(VOID);
    end procedure;

    ----------------------------------------------------------------------------
    -- test_flow_control
    -- VVC 1 can buffer only eight N-Chars. VVC 0 must stop sending until VVC 1 starts
    -- receiving, so the transmit command cannot complete before the receive starts.
    ----------------------------------------------------------------------------
    procedure test_flow_control(constant dummy : t_void) is
      constant C_LONG     : t_spw_data_array := make_packet(200, 5);
      constant C_RX_DELAY : time := 100 us;  -- Longer than the unthrottled transfer (80 us)
      variable v_rx_start : time;
    begin
      log(ID_LOG_HDR, "Flow control: 200-byte packet into an 8-character receive buffer", C_SCOPE);
      spw_transmit(SPW_VVCT, 0, C_LONG, "Long packet towards the small buffer");
      wait for C_RX_DELAY;
      v_rx_start := now;
      spw_expect(SPW_VVCT, 1, C_LONG, "Start receiving after the delay", timeout => C_TIMEOUT);
      await_completion(SPW_VVCT, 0, TX, C_TIMEOUT);
      check_value(now > v_rx_start, ERROR, "Transmit waited for the receiver (flow control)", C_SCOPE);
      await_completion(SPW_VVCT, 1, RX, C_TIMEOUT);
    end procedure;

    ----------------------------------------------------------------------------
    -- test_receive_timeout
    -- With no incoming traffic, spw_receive returns an unsuccessful, empty result.
    ----------------------------------------------------------------------------
    procedure test_receive_timeout(constant dummy : t_void) is
      constant C_RX_TIMEOUT : time := 2 us;
      variable v_rx     : natural;
      variable v_start  : time;
      variable v_result : t_vvc_result;
    begin
      log(ID_LOG_HDR, "Receive timeout without incoming packet", C_SCOPE);
      v_start := now;
      spw_receive(SPW_VVCT, 0, "Receive with nothing sent", timeout => C_RX_TIMEOUT);
      v_rx := get_last_received_cmd_idx(SPW_VVCT, 0, RX);
      await_completion(SPW_VVCT, 0, RX, 2 * C_RX_TIMEOUT);
      fetch_result(SPW_VVCT, 0, RX, v_rx, v_result, "Fetch timeout result");
      check_value(now - v_start >= C_RX_TIMEOUT, ERROR, "Receive waited for the full timeout", C_SCOPE);
      check_value(not v_result.success, ERROR, "Result marked unsuccessful", C_SCOPE);
      check_value(v_result.packet.length, 0, ERROR, "No data returned", C_SCOPE);
    end procedure;

    ----------------------------------------------------------------------------
    -- test_link_stop_and_restart
    -- Stop both links, give VVC 0 a new Run bit time, and start again. Startup must
    -- use 10 Mbit/s (100 ns) regardless of the configured Run rate.
    ----------------------------------------------------------------------------
    procedure test_link_stop_and_restart(constant dummy : t_void) is
      constant C_PACKET : t_spw_data_array := make_packet(10, 6);
      variable v_status : t_spw_link_status;
    begin
      log(ID_LOG_HDR, "Stop both links, change VVC 0 Run rate to 20 Mbit/s, restart", C_SCOPE);
      spw_link_stop(SPW_VVCT, 0, "Stop VVC 0");
      spw_link_stop(SPW_VVCT, 1, "Stop VVC 1");
      spw_await_link_phase(0, SPW_LINK_DISABLED, 1 us, "VVC 0 stopped", ERROR, C_SCOPE);
      spw_await_link_phase(1, SPW_LINK_DISABLED, 1 us, "VVC 1 stopped", ERROR, C_SCOPE);
      wait for 1 us;
      check_value(data_0_to_1 = '0' and strobe_0_to_1 = '0', ERROR, "VVC 0 TX lines are quiet", C_SCOPE);
      check_value(data_1_to_0 = '0' and strobe_1_to_0 = '0', ERROR, "VVC 1 TX lines are quiet", C_SCOPE);

      shared_spw_vvc_config(TX, 0).bfm_config.run_bit_time := 50 ns;
      spw_link_start(SPW_VVCT, 0, "Restart VVC 0 with 50 ns Run bit time");
      spw_link_start(SPW_VVCT, 1, "Restart VVC 1");
      spw_await_link_phase(0, SPW_LINK_STARTED, 100 us, "VVC 0 sends NULLs", ERROR, C_SCOPE);
      wait for 1 us;
      check_value(period_0_to_1, 100 ns, ERROR, "Startup uses 10 Mbit/s", C_SCOPE);
      spw_await_link_phase(0, SPW_LINK_RUN, 100 us, "VVC 0 back in Run", ERROR, C_SCOPE);
      spw_await_link_phase(1, SPW_LINK_RUN, 100 us, "VVC 1 back in Run", ERROR, C_SCOPE);
      wait for 1 us;
      check_value(period_0_to_1, 50 ns, ERROR, "VVC 0 uses the new Run rate (20 Mbit/s)", C_SCOPE);

      v_status := spw_get_link_status(0);
      check_value(v_status.errors, 0, ERROR, "A stop is not counted as a link error", C_SCOPE);
      check_value(v_status.tx_packets, 0, ERROR, "Counters are reset by the restart", C_SCOPE);
      spw_transmit(SPW_VVCT, 0, C_PACKET, "Packet after restart");
      spw_expect(SPW_VVCT, 1, C_PACKET, "Packet after restart", timeout => C_TIMEOUT);
      await_all(VOID);
    end procedure;

    ----------------------------------------------------------------------------
    -- test_bit_time_change
    -- Change VVC 1's Run rate while the link is running.
    ----------------------------------------------------------------------------
    procedure test_bit_time_change(constant dummy : t_void) is
      constant C_PACKET : t_spw_data_array := make_packet(10, 7);
    begin
      log(ID_LOG_HDR, "Change VVC 1 Run rate from 10 to 25 Mbit/s while running", C_SCOPE);
      check_value(period_1_to_0, 100 ns, ERROR, "VVC 1 starts at 10 Mbit/s", C_SCOPE);
      spw_set_bit_time(SPW_VVCT, 1, 40 ns, "25 Mbit/s");
      await_completion(SPW_VVCT, 1, TX, 1 us);
      wait for 1 us;
      check_value(period_1_to_0, 40 ns, ERROR, "VVC 1 now sends at 25 Mbit/s", C_SCOPE);
      spw_transmit(SPW_VVCT, 1, C_PACKET, "Packet at the new rate");
      spw_expect(SPW_VVCT, 0, C_PACKET, "Packet at the new rate", timeout => C_TIMEOUT);
      await_all(VOID);
      check_value(spw_get_link_status(0).errors, 0, ERROR, "No link errors after the rate change", C_SCOPE);
    end procedure;

    ----------------------------------------------------------------------------
    -- test_partial_packets
    -- 1. A receive that times out in the middle of a packet returns what it got, and the
    --    rest of that packet is dropped: the next receive gets the next packet.
    -- 2. When a link stops in the middle of a packet, the receiver ends the partial
    --    packet with EEP (ECSS 5.5.8.4) and the other end sees a link error.
    ----------------------------------------------------------------------------
    procedure test_partial_packets(constant dummy : t_void) is
      constant C_LONG   : t_spw_data_array := make_packet(200, 8);
      constant C_NEXT   : t_spw_data_array := make_packet(5, 9);
      variable v_rx     : natural;
      variable v_result : t_vvc_result;
      variable v_status : t_spw_link_status;
    begin
      log(ID_LOG_HDR, "Receive timeout in the middle of a packet", C_SCOPE);
      spw_transmit(SPW_VVCT, 0, C_LONG, "Long packet");
      spw_receive(SPW_VVCT, 1, "Receive with a too short timeout", timeout => 5 us);
      v_rx := get_last_received_cmd_idx(SPW_VVCT, 1, RX);
      await_completion(SPW_VVCT, 1, RX, C_TIMEOUT);
      fetch_result(SPW_VVCT, 1, RX, v_rx, v_result, "Fetch partial result");
      check_value(not v_result.success, ERROR, "Partial packet is marked unsuccessful", C_SCOPE);
      check_value(v_result.packet.length > 0 and v_result.packet.length < C_LONG'length, ERROR,
                  "Part of the packet was returned (" & to_string(v_result.packet.length) & " bytes)", C_SCOPE);
      spw_transmit(SPW_VVCT, 0, C_NEXT, "Next packet");
      spw_expect(SPW_VVCT, 1, C_NEXT, "Next receive gets the next packet, not the rest", timeout => C_TIMEOUT);
      await_all(VOID);
      check_value(spw_get_link_status(1).errors, 0, ERROR, "A receive timeout is not a link error", C_SCOPE);

      log(ID_LOG_HDR, "Link stops in the middle of a packet", C_SCOPE);
      -- VVC 0 sees the stop as a link error, and its transmit fails.
      increment_expected_alerts_and_stop_limit(ERROR, 2, "VVC 0 link error and failed transmit", C_SCOPE);
      spw_transmit(SPW_VVCT, 0, C_LONG, "Long packet that will be cut");
      spw_receive(SPW_VVCT, 1, "Receive the cut packet", timeout => C_TIMEOUT);
      v_rx := get_last_received_cmd_idx(SPW_VVCT, 1, RX);
      wait for 20 us;
      spw_link_stop(SPW_VVCT, 1, "Stop VVC 1 in the middle of the packet");
      await_completion(SPW_VVCT, 1, RX, 1 us);
      fetch_result(SPW_VVCT, 1, RX, v_rx, v_result, "Fetch cut packet");
      check_value(v_result.success, ERROR, "Cut packet was received", C_SCOPE);
      check_value(v_result.packet.termination = SPW_EEP, ERROR, "Cut packet ends with EEP", C_SCOPE);
      check_value(v_result.packet.data(0 to v_result.packet.length - 1) = C_LONG(0 to v_result.packet.length - 1), ERROR,
                  "Bytes before the cut are correct (" & to_string(v_result.packet.length) & " bytes)", C_SCOPE);
      await_completion(SPW_VVCT, 0, TX, C_TIMEOUT);

      spw_link_start(SPW_VVCT, 1, "Restart VVC 1");
      spw_await_link_phase(0, SPW_LINK_RUN, 100 us, "VVC 0 reconnected", ERROR, C_SCOPE);
      spw_await_link_phase(1, SPW_LINK_RUN, 100 us, "VVC 1 back in Run", ERROR, C_SCOPE);
      v_status := spw_get_link_status(0);
      check_value(v_status.errors, 1, ERROR, "VVC 0 counted one link error", C_SCOPE);
      spw_transmit(SPW_VVCT, 0, C_NEXT, "Packet after the cut");
      spw_expect(SPW_VVCT, 1, C_NEXT, "Packet after the cut", timeout => C_TIMEOUT);
      await_all(VOID);
    end procedure;

    ----------------------------------------------------------------------------
    -- test_expect_detects_errors
    -- spw_expect must report a wrong byte, a wrong terminator and a missing packet.
    ----------------------------------------------------------------------------
    procedure test_expect_detects_errors(constant dummy : t_void) is
    begin
      log(ID_LOG_HDR, "spw_expect reports wrong data, wrong terminator and missing packet", C_SCOPE);
      increment_expected_alerts_and_stop_limit(ERROR, 3, "Three deliberate spw_expect failures", C_SCOPE);
      spw_transmit(SPW_VVCT, 1, (x"01", x"02"), "Packet with second byte 02");
      spw_expect(SPW_VVCT, 0, (x"01", x"03"), "Expect 03 (wrong byte)", timeout => C_TIMEOUT);
      spw_transmit(SPW_VVCT, 1, (x"01", x"02"), "Packet with EOP");
      spw_expect(SPW_VVCT, 0, (x"01", x"02"), "Expect EEP (wrong terminator)", termination => SPW_EEP, timeout => C_TIMEOUT);
      await_all(VOID);
      spw_expect(SPW_VVCT, 0, (x"01", x"02"), "Expect a packet that is never sent", timeout => 2 us);
      await_completion(SPW_VVCT, 0, RX, C_TIMEOUT);
    end procedure;

  begin
    await_uvvm_initialization(VOID);
    set_log_file_name("spw_vvc_tb_Log.txt");
    set_alert_file_name("spw_vvc_tb_Alert.txt");
    disable_log_msg(ALL_MESSAGES);
    enable_log_msg(ID_LOG_HDR);
    enable_log_msg(ID_SEQUENCER);
    enable_log_msg(ID_POS_ACK);
    enable_log_msg(ID_UVVM_SEND_CMD);
    disable_log_msg(SPW_VVCT, ALL_INSTANCES, ALL_CHANNELS, ALL_MESSAGES);
    enable_log_msg(SPW_VVCT, ALL_INSTANCES, ALL_CHANNELS, ID_BFM);
    log(ID_LOG_HDR_XL, "SpaceWire VVC back-to-back testbench", C_SCOPE);

    test_startup_and_full_duplex(VOID);
    test_packet_termination(VOID);
    test_flow_control(VOID);
    test_receive_timeout(VOID);
    test_link_stop_and_restart(VOID);
    test_bit_time_change(VOID);
    test_partial_packets(VOID);
    test_expect_detects_errors(VOID);

    spw_vvc_sb.report_counters(ALL_INSTANCES);
    check_value(spw_vvc_sb.get_match_count(0), 1, ERROR, "Scoreboard matched one packet", C_SCOPE);
    check_value(spw_vvc_sb.is_empty(0), ERROR, "Scoreboard has no packets left", C_SCOPE);
    report_alert_counters(FINAL);
    log(ID_LOG_HDR, "SIMULATION COMPLETED", C_SCOPE);
    std.env.stop;
    wait;
  end process p_main;

end architecture func;
