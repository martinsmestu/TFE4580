--==========================================================================================
-- Description: SpaceWire BFM testbench.
--   Checks the serial building blocks used by the VVC: Data/Strobe encoding, odd parity
--   across character boundaries, token decoding with one-character lookahead, and
--   detection of malformed input. No link startup, flow control, VVC or DUT is involved.
--
--   p_main is the test sequencer and also the receiver. p_tx is a scripted transmitter
--   that plays one stimulus scenario (t_scenario) each time the sequencer asks for it.
--==========================================================================================

library ieee;
use ieee.std_logic_1164.all;

library uvvm_util;
context uvvm_util.uvvm_util_context;

library vip_spw;
use vip_spw.spw_bfm_pkg.all;

entity spw_bfm_tb is
end entity spw_bfm_tb;

architecture func of spw_bfm_tb is

  constant C_SCOPE        : string := "SPW BFM TB";
  constant C_READ_TIMEOUT : time   := 1 us;

  -- Stimulus scenarios played by p_tx
  type t_scenario is (
    WIRE_PATTERN,          -- DATA 01, EEP, ESC, FCT, see C_WIRE_BITS
    TOKEN_STREAM,          -- Valid NULL/FCT/DATA/EOP/EEP traffic, see C_STREAM
    PARITY_ERROR,          -- Data 01 followed by an FCT header with wrong parity
    ESC_FOLLOWED_BY_EOP,   -- ESC must be followed by FCT or a data character
    ESC_FOLLOWED_BY_ESC,   -- ESC must be followed by FCT or a data character
    DS_BOTH_TOGGLE,        -- Data and Strobe change in the same bit period
    TRUNCATED_CHARACTER    -- One bit, then silence
  );

  -- Token sequence sent and expected in the TOKEN_STREAM scenario. It contains two
  -- packets separated by idle traffic and a broadcast code, followed by a packet that
  -- starts directly after the previous EOP (tests that lookahead does not lose the first byte).
  type t_token_array is array (natural range <>) of t_spw_token;
  constant C_NULL : t_spw_token := (SPW_TOKEN_NULL, x"00");
  constant C_FCT  : t_spw_token := (SPW_TOKEN_FCT, x"00");
  constant C_EOP  : t_spw_token := (SPW_TOKEN_EOP, x"00");
  constant C_EEP  : t_spw_token := (SPW_TOKEN_EEP, x"00");
  constant C_STREAM : t_token_array := (
    C_NULL, C_NULL, C_FCT, (SPW_TOKEN_DATA, x"01"), C_NULL, C_FCT, (SPW_TOKEN_DATA, x"96"), C_EOP,
    C_EEP, (SPW_TOKEN_BROADCAST, x"25"),  -- ESC + data: broadcast code (time-code)
    C_NULL, C_NULL, C_FCT, (SPW_TOKEN_DATA, x"01"), C_NULL, C_FCT, C_NULL, (SPW_TOKEN_DATA, x"96"), C_EOP,
    (SPW_TOKEN_DATA, x"96"), C_EOP
  );

  -- Wire-level expectation, written independently of the encoder:
  -- [parity, flag, payload LSB first] for DATA 01, EEP, ESC and FCT, starting from
  -- an empty parity history.
  constant C_WIRE_BITS : std_logic_vector(0 to 21) := "1010000000" & "1110" & "1111" & "0100";

  -- Serial wires
  signal data   : std_logic := '0';
  signal strobe : std_logic := '0';

  -- Sequencer -> transmitter handshake
  signal tx_scenario  : t_scenario := TOKEN_STREAM;
  signal tx_bit_time  : time       := C_BIT_TIME;
  signal tx_start     : boolean    := false;  -- Toggled to start a scenario
  signal tx_stop_idle : boolean    := false;  -- Ends the trailing idle NULLs
  signal tx_done      : boolean    := true;   -- Transmitter is quiet

begin

  --==========================================================================================
  -- p_tx: scripted transmitter
  -- - Plays tx_scenario, then sends idle NULLs (which also supply the parity bit for the
  --   last character) until the sequencer sets tx_stop_idle.
  --==========================================================================================
  p_tx : process
    variable v_state  : t_spw_tx_state;
    variable v_config : t_spw_bfm_config;

    procedure send(constant token : t_spw_token) is
    begin
      spw_send_token(token, v_state, data, strobe, v_config);
    end procedure;

    procedure send_control(constant code : t_spw_control_code) is
    begin
      spw_send_character('1', code, v_state, data, strobe, v_config);
    end procedure;

    procedure send_data(constant value : t_spw_data) is
    begin
      spw_send_character('0', value, v_state, data, strobe, v_config);
    end procedure;
  begin
    wait on tx_start;
    tx_done  <= false;
    v_config := (bit_time => tx_bit_time);
    spw_init_tx(v_state);

    case tx_scenario is
      when WIRE_PATTERN =>
        send_data(x"01");
        send(C_EEP);
        send_control(C_SPW_ESC_CODE);
        send_control(C_SPW_FCT_CODE);

      when TOKEN_STREAM =>
        for i in C_STREAM'range loop
          send(C_STREAM(i));
        end loop;

      when PARITY_ERROR =>
        send_data(x"01");
        -- The FCT header after payload 01 must carry parity '1'. Send '0' instead.
        spw_send_bit('0', data, strobe, v_config);
        spw_send_bit('1', data, strobe, v_config);
        spw_send_bit('0', data, strobe, v_config);
        spw_send_bit('0', data, strobe, v_config);

      when ESC_FOLLOWED_BY_EOP =>
        send_control(C_SPW_ESC_CODE);
        send_control(C_SPW_EOP_CODE);

      when ESC_FOLLOWED_BY_ESC =>
        send_control(C_SPW_ESC_CODE);
        send_control(C_SPW_ESC_CODE);

      when DS_BOTH_TOGGLE =>
        send(C_NULL);
        data   <= not data;
        strobe <= not strobe;
        wait for v_config.bit_time;

      when TRUNCATED_CHARACTER =>
        spw_send_bit('0', data, strobe, v_config);
    end case;

    if tx_scenario /= TRUNCATED_CHARACTER then
      while not tx_stop_idle loop
        send(C_NULL);
      end loop;
    end if;
    tx_done <= true;
  end process p_tx;


  --==========================================================================================
  -- p_main: test sequencer and receiver
  --==========================================================================================
  p_main : process
    variable v_rx_state : t_spw_rx_state;

    ----------------------------------------------------------------------------
    -- Helpers
    ----------------------------------------------------------------------------
    -- Initialise the receiver at the current (quiet) line state and start p_tx.
    procedure start_scenario(
      constant scenario : t_scenario;
      constant bit_time : time := C_BIT_TIME
    ) is
    begin
      check_value(tx_done, ERROR, "Transmitter is quiet before a new scenario", C_SCOPE, msg_id => ID_NEVER);
      spw_init_rx(v_rx_state, data, strobe);
      tx_scenario  <= scenario;
      tx_bit_time  <= bit_time;
      tx_stop_idle <= false;
      tx_start     <= not tx_start;
      wait for 0 ns;  -- p_tx samples scenario and bit time in the next delta
    end procedure;

    procedure stop_scenario is
    begin
      tx_stop_idle <= true;
      if not tx_done then
        wait until tx_done;
      end if;
    end procedure;

    procedure expect_token(
      constant expected : t_spw_token;
      constant msg      : string
    ) is
      variable v_token : t_spw_token;
    begin
      spw_read_token(v_token, v_rx_state, data, strobe, C_READ_TIMEOUT);
      check_value(v_rx_state.valid, ERROR, msg & ": receiver still valid", C_SCOPE, msg_id => ID_NEVER);
      check_value(t_spw_token_kind'image(v_token.kind), t_spw_token_kind'image(expected.kind),
                  ERROR, msg & ": token kind", C_SCOPE, msg_id => ID_NEVER);
      if expected.kind = SPW_TOKEN_DATA or expected.kind = SPW_TOKEN_BROADCAST then
        check_value(v_token.data, expected.data, ERROR, msg & ": data byte", C_SCOPE, msg_id => ID_NEVER);
      end if;
    end procedure;

    -- Read once and expect the receiver to reject the input with one ERROR alert.
    -- A second read must return immediately: the error is latched until spw_init_rx.
    procedure expect_rejected(
      constant msg : string
    ) is
      variable v_token  : t_spw_token;
      variable v_before : time;
    begin
      increment_expected_alerts_and_stop_limit(ERROR, 1, msg, C_SCOPE);
      spw_read_token(v_token, v_rx_state, data, strobe, C_READ_TIMEOUT);
      check_value(not v_rx_state.valid, ERROR, msg & ": input rejected", C_SCOPE);
      check_value(v_token.kind /= SPW_TOKEN_DATA, ERROR, msg & ": no unverified data delivered", C_SCOPE, msg_id => ID_NEVER);
      v_before := now;
      spw_read_token(v_token, v_rx_state, data, strobe, C_READ_TIMEOUT);
      check_value(now = v_before and not v_rx_state.valid, ERROR, msg & ": error stays latched", C_SCOPE, msg_id => ID_NEVER);
    end procedure;

    ----------------------------------------------------------------------------
    -- test_wire_encoding
    -- Sample the wires directly (not through the decoder) and compare each bit with an
    -- independent expectation. Checks the DS rule, parity and the bit period.
    ----------------------------------------------------------------------------
    procedure test_wire_encoding(constant bit_time : time) is
      variable v_previous_data   : std_logic;
      variable v_previous_strobe : std_logic;
      variable v_previous_time   : time;
    begin
      log(ID_LOG_HDR, "Wire encoding of DATA 01, EEP, ESC, FCT at " & to_string(bit_time, ns), C_SCOPE);
      v_previous_data   := data;
      v_previous_strobe := strobe;
      start_scenario(WIRE_PATTERN, bit_time);
      for i in C_WIRE_BITS'range loop
        wait on data, strobe for 2 * bit_time;
        check_value(data'event or strobe'event, ERROR, "Bit " & to_string(i) & ": transition", C_SCOPE, msg_id => ID_NEVER);
        check_value((data /= v_previous_data) xor (strobe /= v_previous_strobe), ERROR,
                    "Bit " & to_string(i) & ": exactly one of Data/Strobe changes", C_SCOPE, msg_id => ID_NEVER);
        check_value(data, C_WIRE_BITS(i), ERROR, "Bit " & to_string(i) & ": value", C_SCOPE, msg_id => ID_NEVER);
        if i > 0 then
          check_value(now - v_previous_time, bit_time, ERROR, "Bit " & to_string(i) & ": period", C_SCOPE, msg_id => ID_NEVER);
        end if;
        v_previous_data   := data;
        v_previous_strobe := strobe;
        v_previous_time   := now;
      end loop;
      log(ID_SEQUENCER, "All " & to_string(C_WIRE_BITS'length) & " bits matched", C_SCOPE);
      stop_scenario;
    end procedure;

    ----------------------------------------------------------------------------
    -- test_token_stream
    ----------------------------------------------------------------------------
    procedure test_token_stream(constant bit_time : time) is
    begin
      log(ID_LOG_HDR, "Token stream with interleaved controls and back-to-back packets at " &
          to_string(bit_time, ns), C_SCOPE);
      start_scenario(TOKEN_STREAM, bit_time);
      for i in C_STREAM'range loop
        expect_token(C_STREAM(i), "Token " & to_string(i));
      end loop;
      stop_scenario;
    end procedure;

    ----------------------------------------------------------------------------
    -- test_malformed_input
    ----------------------------------------------------------------------------
    procedure test_malformed_input(constant dummy : t_void) is
    begin
      log(ID_LOG_HDR, "Malformed input is rejected and latched", C_SCOPE);

      start_scenario(PARITY_ERROR);
      expect_rejected("Parity error");
      stop_scenario;

      start_scenario(ESC_FOLLOWED_BY_EOP);
      expect_rejected("ESC followed by EOP");
      stop_scenario;

      start_scenario(ESC_FOLLOWED_BY_ESC);
      expect_rejected("ESC followed by ESC");
      stop_scenario;

      start_scenario(DS_BOTH_TOGGLE);
      expect_rejected("Data and Strobe toggle together");
      stop_scenario;

      start_scenario(TRUNCATED_CHARACTER);
      expect_rejected("Truncated character (timeout)");
      stop_scenario;
    end procedure;

  begin
    set_log_file_name("spw_bfm_tb_Log.txt");
    set_alert_file_name("spw_bfm_tb_Alert.txt");
    disable_log_msg(ID_POS_ACK);
    log(ID_LOG_HDR_XL, "SpaceWire BFM testbench", C_SCOPE);

    test_wire_encoding(C_BIT_TIME);
    test_wire_encoding(40 ns);
    test_token_stream(C_BIT_TIME);
    test_token_stream(40 ns);
    test_malformed_input(VOID);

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
    wait for 1 ms;
    alert(TB_FAILURE, "Watchdog expired", C_SCOPE);
    wait;
  end process;

end architecture func;
