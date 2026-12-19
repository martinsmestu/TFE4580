--==========================================================================================
-- Description: Link-layer fault regression; one malformed-peer scenario per run (GC_CASE).
--   A hand-written peer uses the BFM procedures to send invalid traffic. This checks that
--   the link detects and classifies each error (and accepts valid broadcast codes).
--==========================================================================================

library ieee;
use ieee.std_logic_1164.all;

library uvvm_util;
context uvvm_util.uvvm_util_context;

library vip_spw;
use vip_spw.spw_bfm_pkg.all;
use vip_spw.spw_link_pkg.all;

entity spw_link_fault_tb is
  generic (GC_CASE : string := "parity");
end entity spw_link_fault_tb;

architecture test of spw_link_fault_tb is
  shared variable link : t_spw_link;
  signal tx_data     : std_logic := '0';
  signal tx_strobe   : std_logic := '0';
  signal peer_data   : std_logic := '0';
  signal peer_strobe : std_logic := '0';
begin
  --------------------------------------------------------------------------------
  -- PROCESS: p_tx
  --------------------------------------------------------------------------------
  p_tx : process
  begin
    spw_link_tx(link, tx_data, tx_strobe);
    wait;
  end process;

  --------------------------------------------------------------------------------
  -- PROCESS: p_rx
  --------------------------------------------------------------------------------
  p_rx : process
  begin
    spw_link_rx(link, peer_data, peer_strobe);
    wait;
  end process;

  --------------------------------------------------------------------------------
  -- PROCESS: p_peer
  --------------------------------------------------------------------------------
  p_peer : process
    constant C_ODD    : t_spw_data := x"01";
    constant C_ZERO   : t_spw_data := x"00";
    constant C_NEXT   : t_spw_data := x"5A";
    variable v_state  : t_spw_tx_state;
    variable v_status : t_spw_link_status;
    procedure control(constant code : t_spw_control_code) is
    begin
      spw_send_character('1', code, v_state, peer_data, peer_strobe);
    end procedure;
    procedure idle_null is
    begin
      control(C_SPW_ESC_CODE);
      control(C_SPW_FCT_CODE);
    end procedure;
  begin
    spw_init_tx(v_state);
    if GC_CASE = "startup" then
      wait;
    end if;
    wait for 20 us;
    for i in 1 to 3 loop
      idle_null;
    end loop;
    if GC_CASE = "unexpected" then
      -- N-Char before the link is in Run
      spw_send_character('0', C_ODD, v_state, peer_data, peer_strobe);
      loop
        idle_null;
      end loop;
    end if;
    control(C_SPW_FCT_CODE);
    loop
      v_status := link.status;
      exit when v_status.phase = SPW_LINK_RUN;
      idle_null;
    end loop;
    if GC_CASE = "disconnect" then
      wait;
    elsif GC_CASE = "parity" then
      spw_send_character('0', C_ODD, v_state, peer_data, peer_strobe);
      spw_send_bit('0', peer_data, peer_strobe); -- Expected 1 after payload 01.
      spw_send_bit('1', peer_data, peer_strobe);
      spw_send_bit('0', peer_data, peer_strobe);
      spw_send_bit('0', peer_data, peer_strobe);
    elsif GC_CASE = "escape" then
      control(C_SPW_ESC_CODE);
      control(C_SPW_EOP_CODE);
    elsif GC_CASE = "escapeesc" then
      control(C_SPW_ESC_CODE);
      control(C_SPW_ESC_CODE);
    elsif GC_CASE = "broadcast" then
      -- ESC + data character is a valid broadcast code (time-code), not an error
      spw_send_token((SPW_TOKEN_BROADCAST, x"25"), v_state, peer_data, peer_strobe);
    elsif GC_CASE = "ds" then
      peer_data <= not peer_data;
      peer_strobe <= not peer_strobe;
      wait for C_BIT_TIME;
    elsif GC_CASE = "ds_delta" then
      peer_data <= not peer_data;
      wait for 0 ns;
      peer_strobe <= not peer_strobe;
      wait for C_BIT_TIME;
    elsif GC_CASE = "txcredit" then
      -- 8 + 7*8 > 56.
      for i in 1 to 7 loop
        control(C_SPW_FCT_CODE);
      end loop;
    elsif GC_CASE = "rxcredit" then
      for i in 1 to 9 loop
        spw_send_character('0', C_ZERO, v_state, peer_data, peer_strobe);
      end loop;
    elsif GC_CASE = "packet_timeout" then
      spw_send_character('0', C_ODD, v_state, peer_data, peer_strobe); -- No EOP.
    elsif GC_CASE = "overflow" then
      for i in 1 to 3 loop
        spw_send_character('0', C_ODD, v_state, peer_data, peer_strobe);
      end loop;
      control(C_SPW_EOP_CODE);
      spw_send_character('0', C_NEXT, v_state, peer_data, peer_strobe);
      control(C_SPW_EEP_CODE);
    else
      assert false report "Unknown fault case" severity failure;
    end if;
    loop
      idle_null;
    end loop;
  end process;

  --------------------------------------------------------------------------------
  -- PROCESS: p_main
  --------------------------------------------------------------------------------
  p_main : process
    variable v_config   : t_spw_link_config := C_SPW_LINK_CONFIG_DEFAULT;
    variable v_status   : t_spw_link_status;
    variable v_success  : boolean;
    variable v_received : t_spw_data_array(0 to 0);
    variable v_length   : natural;
    variable v_ending   : t_spw_packet_termination;
    variable v_expected : t_spw_link_error;
    variable v_deadline : time;
  begin
    set_log_file_name("spw_link_fault_" & GC_CASE & "_Log.txt");
    set_alert_file_name("spw_link_fault_" & GC_CASE & "_Alert.txt");
    set_alert_stop_limit(ERROR, 2);
    if GC_CASE /= "broadcast" and GC_CASE /= "packet_timeout" then
      increment_expected_alerts(ERROR);
    end if;
    v_config.auto_reconnect := false;
    v_config.rx_capacity := 8;
    link.start(v_config);
    if GC_CASE = "startup" then
      v_expected := SPW_STARTUP_TIMEOUT;
    elsif GC_CASE = "unexpected" then
      v_expected := SPW_UNEXPECTED_CHAR;
    else
      spw_await_running(link, v_success);
      assert v_success report "Fault peer did not establish link" severity failure;
      if GC_CASE = "parity" then
        v_expected := SPW_PARITY_ERROR;
      elsif GC_CASE = "escape" or GC_CASE = "escapeesc" then
        v_expected := SPW_ESCAPE_ERROR;
      elsif GC_CASE = "ds" or GC_CASE = "ds_delta" then
        v_expected := SPW_DS_ERROR;
      elsif GC_CASE = "disconnect" then
        v_expected := SPW_DISCONNECT;
      elsif GC_CASE = "txcredit" or GC_CASE = "rxcredit" then
        v_expected := SPW_CREDIT_ERROR;
      elsif GC_CASE = "packet_timeout" then
          -- A receive that times out in the middle of a packet is not a link error
          spw_receive_packet(link, v_received, v_length, v_ending, v_success, 8 us);
          assert not v_success and v_length = 1 report "Partial-packet deadline failed" severity failure;
      elsif GC_CASE = "broadcast" then
          wait for 5 us;
      elsif GC_CASE = "overflow" then
          spw_receive_packet(link, v_received, v_length, v_ending, v_success);
          assert not v_success and v_length = 1 and v_ending = SPW_EOP report "Overflow was accepted" severity failure;
          spw_receive_packet(link, v_received, v_length, v_ending, v_success);
          assert v_success and v_length = 1 and v_received(0) = x"5A" and v_ending = SPW_EEP
            report "Overflow drain lost next packet" severity failure;
          v_status := link.status;
          assert v_status.phase = SPW_LINK_RUN and v_status.errors = 0 report "Application overflow reset healthy link" severity failure;
      else
        assert false report "Unknown fault case" severity failure;
      end if;
    end if;
    if GC_CASE = "overflow" or GC_CASE = "packet_timeout" or GC_CASE = "broadcast" then
      v_status := link.status;
      assert v_status.phase = SPW_LINK_RUN and v_status.errors = 0
        report "Link left Run or counted an error" severity failure;
    else
      v_deadline := now + 50 us;
      loop
        v_status := link.status;
        exit when v_status.phase = SPW_LINK_ERROR;
        wait for 100 ns;
        assert now < v_deadline report "Fault was not detected" severity failure;
      end loop;
      assert v_status.errors = 1 and v_status.last_error = v_expected
        report "Wrong error classification: " & t_spw_link_error'image(v_status.last_error) severity failure;
      wait for 2 us;
      v_status := link.status;
      assert v_status.phase = SPW_LINK_ERROR and v_status.errors = 1 report "Error did not latch" severity failure;
    end if;
    report_alert_counters(FINAL);
    report "PASS: managed fault " & GC_CASE severity note;
    std.env.stop;
    wait;
  end process;

  --------------------------------------------------------------------------------
  -- PROCESS: p_watchdog
  --------------------------------------------------------------------------------
  p_watchdog : process
  begin
    wait for 200 us;
    assert false report "Fault test watchdog" severity failure;
    wait;
  end process;
end architecture test;
