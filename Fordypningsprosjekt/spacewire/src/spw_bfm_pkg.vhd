--==========================================================================================
-- Description: SpaceWire BFM: Data/Strobe encoding and character/token decoding.
--
--   This package handles one direction of the wire at a time and knows nothing about
--   link startup or flow control (see spw_link_pkg). It provides:
--     - Transmit:  spw_send_bit -> spw_send_character -> spw_send_token
--     - Receive:   spw_sample_bit + spw_decode_bit (one bit at a time, used by the link)
--                  spw_read_token (blocking convenience wrapper around the two above)
--
--   Parity and line history must survive between calls, so the caller owns one
--   t_spw_tx_state or t_spw_rx_state per direction and passes it to every call.
--==========================================================================================

library ieee;
use ieee.std_logic_1164.all;

library uvvm_util;
context uvvm_util.uvvm_util_context;

package spw_bfm_pkg is

  --==========================================================================================
  -- Types and constants
  --==========================================================================================
  constant C_BFM_SCOPE : string := "SPW BFM";
  constant C_BIT_TIME  : time   := 100 ns;  -- 10 Mbit/s, the mandatory startup rate

  subtype t_spw_data is std_logic_vector(7 downto 0);
  type t_spw_data_array is array (natural range <>) of t_spw_data;

  -- Control characters and their two-bit codes, written (bit 1 downto bit 0); bit 0 is sent first.
  type t_spw_control is (SPW_FCT, SPW_EOP, SPW_EEP, SPW_ESC);
  subtype t_spw_control_code is std_logic_vector(1 downto 0);
  constant C_SPW_FCT_CODE : t_spw_control_code := "00";
  constant C_SPW_EOP_CODE : t_spw_control_code := "10";
  constant C_SPW_EEP_CODE : t_spw_control_code := "01";
  constant C_SPW_ESC_CODE : t_spw_control_code := "11";

  -- A packet ends with EOP (normal) or EEP (error end of packet).
  subtype t_spw_packet_termination is t_spw_control range SPW_EOP to SPW_EEP;

  -- Tokens are what the link layer works with. NULL is the ESC+FCT pair; a standalone
  -- FCT grants credit. DATA, EOP and EEP are N-Chars and consume credit.
  -- BROADCAST is ESC followed by a data character (time-codes, ECSS 5.4.3.3). It is
  -- decoded so that it is not mistaken for an error, but the VVC does not use it.
  type t_spw_token_kind is (SPW_TOKEN_DATA, SPW_TOKEN_NULL, SPW_TOKEN_FCT, SPW_TOKEN_EOP, SPW_TOKEN_EEP,
                            SPW_TOKEN_BROADCAST);
  type t_spw_token is record
    kind : t_spw_token_kind;
    data : t_spw_data;  -- SPW_TOKEN_DATA: the byte. SPW_TOKEN_BROADCAST: the broadcast code.
  end record;
  constant C_SPW_NULL_TOKEN : t_spw_token := (SPW_TOKEN_NULL, x"00");

  type t_spw_bfm_config is record
    bit_time : time;  -- Duration of one bit on the wire
  end record;
  constant C_SPW_BFM_CONFIG_DEFAULT : t_spw_bfm_config := (bit_time => C_BIT_TIME);

  -- Transmit history: parity of the previous character's payload.
  type t_spw_tx_state is record
    previous_payload_xor : std_logic;
  end record;
  constant C_SPW_TX_STATE_DEFAULT : t_spw_tx_state := (previous_payload_xor => '0');

  -- Receive history. A character's parity bit is sent at the start of the NEXT character,
  -- so a decoded character is held back (pending) until the following header confirms it.
  type t_spw_character is record
    is_control : boolean;
    data       : t_spw_data;     -- Data characters
    control    : t_spw_control;  -- Control characters
  end record;

  type t_spw_rx_state is record
    -- Line history
    previous_data   : std_logic;
    previous_strobe : std_logic;
    initialized     : boolean;
    valid           : boolean;   -- Cleared on the first error; stays cleared until spw_init_rx
    -- Character being decoded
    bit_index       : natural range 0 to 9;
    parity_bit      : std_logic;
    flag            : std_logic;
    payload         : t_spw_data;
    -- Lookahead and escape handling
    previous_payload_xor : std_logic;
    pending              : t_spw_character;
    has_pending          : boolean;
    escaped              : boolean;
  end record;
  constant C_SPW_RX_STATE_DEFAULT : t_spw_rx_state := (
    previous_data        => '0',
    previous_strobe      => '0',
    initialized          => false,
    valid                => true,
    bit_index            => 0,
    parity_bit           => '0',
    flag                 => '0',
    payload              => x"00",
    previous_payload_xor => '0',
    pending              => (false, x"00", SPW_FCT),
    has_pending          => false,
    escaped              => false
  );

  type t_spw_bit_sample is (SPW_BIT_RECEIVED, SPW_BIT_TIMEOUT, SPW_BIT_NONBINARY, SPW_BIT_BAD_TRANSITION);
  type t_spw_decode_error is (SPW_DECODE_OK, SPW_DECODE_PARITY, SPW_DECODE_ESCAPE);


  --==========================================================================================
  -- State initialization
  --==========================================================================================

  ------------------------------------------
  -- spw_init_tx
  ------------------------------------------
  -- - Clear the parity history before starting a new stream. Does not touch the wires.
  procedure spw_init_tx(
    variable state : out t_spw_tx_state
  );

  ------------------------------------------
  -- spw_init_rx
  ------------------------------------------
  -- - Clear the receive history and sample the current line values.
  -- - Must be called at a character boundary (the next bit must be a parity bit).
  procedure spw_init_rx(
    variable state  : out t_spw_rx_state;
    signal   data   : in  std_logic;
    signal   strobe : in  std_logic;
    constant scope  : in  string := C_BFM_SCOPE
  );


  --==========================================================================================
  -- Transmit
  --==========================================================================================

  ------------------------------------------
  -- spw_send_bit
  ------------------------------------------
  -- - Send one bit with Data/Strobe encoding and hold it for config.bit_time.
  -- - Data carries the bit; Strobe toggles when Data does not change.
  procedure spw_send_bit(
    constant value  : in    std_logic;
    signal   data   : inout std_logic;
    signal   strobe : inout std_logic;
    constant config : in    t_spw_bfm_config := C_SPW_BFM_CONFIG_DEFAULT;
    constant scope  : in    string           := C_BFM_SCOPE
  );

  ------------------------------------------
  -- spw_send_character
  ------------------------------------------
  -- - Send parity, data/control flag and payload (LSB first).
  -- - flag '0': 8-bit data payload. flag '1': 2-bit control code.
  procedure spw_send_character(
    constant flag    : in    std_logic;
    constant payload : in    std_logic_vector;
    variable state   : inout t_spw_tx_state;
    signal   data    : inout std_logic;
    signal   strobe  : inout std_logic;
    constant config  : in    t_spw_bfm_config := C_SPW_BFM_CONFIG_DEFAULT;
    constant scope   : in    string           := C_BFM_SCOPE
  );

  ------------------------------------------
  -- spw_send_token
  ------------------------------------------
  -- - Send one token. NULL is sent as ESC+FCT, BROADCAST as ESC+data character.
  procedure spw_send_token(
    constant token  : in    t_spw_token;
    variable state  : inout t_spw_tx_state;
    signal   data   : inout std_logic;
    signal   strobe : inout std_logic;
    constant config : in    t_spw_bfm_config := C_SPW_BFM_CONFIG_DEFAULT;
    constant scope  : in    string           := C_BFM_SCOPE
  );


  --==========================================================================================
  -- Receive
  --==========================================================================================

  ------------------------------------------
  -- spw_sample_bit
  ------------------------------------------
  -- - Wait up to timeout for the next Data/Strobe transition and classify it.
  -- - Updates the line history in state. Does not raise alerts: the caller decides.
  procedure spw_sample_bit(
    variable value   : out   std_logic;
    variable sample  : out   t_spw_bit_sample;
    variable state   : inout t_spw_rx_state;
    signal   data    : in    std_logic;
    signal   strobe  : in    std_logic;
    constant timeout : in    time
  );

  ------------------------------------------
  -- spw_decode_bit
  ------------------------------------------
  -- - Feed one received bit to the decoder. ready is true when a token is complete.
  -- - A token is delivered one character late, when the next header has confirmed its parity.
  -- - Does not raise alerts: error tells the caller what went wrong.
  procedure spw_decode_bit(
    constant bit_value : in    std_logic;
    variable state     : inout t_spw_rx_state;
    variable token     : out   t_spw_token;
    variable ready     : out   boolean;
    variable error     : out   t_spw_decode_error
  );

  ------------------------------------------
  -- spw_read_token
  ------------------------------------------
  -- - Wait for and return the next token. timeout applies to each bit.
  -- - On any error an ERROR alert is raised and state.valid is cleared; later calls then
  --   return immediately until spw_init_rx is called.
  procedure spw_read_token(
    variable token   : out   t_spw_token;
    variable state   : inout t_spw_rx_state;
    signal   data    : in    std_logic;
    signal   strobe  : in    std_logic;
    constant timeout : in    time   := 10 us;
    constant scope   : in    string := C_BFM_SCOPE
  );

  function to_string(sample : t_spw_bit_sample) return string;
  function to_string(error : t_spw_decode_error) return string;

end package spw_bfm_pkg;


package body spw_bfm_pkg is

  function is_binary(value : std_logic) return boolean is
  begin
    return value = '0' or value = '1';
  end function;

  --==========================================================================================
  -- State initialization
  --==========================================================================================
  procedure spw_init_tx(
    variable state : out t_spw_tx_state
  ) is
  begin
    state := C_SPW_TX_STATE_DEFAULT;
  end procedure;

  procedure spw_init_rx(
    variable state  : out t_spw_rx_state;
    signal   data   : in  std_logic;
    signal   strobe : in  std_logic;
    constant scope  : in  string := C_BFM_SCOPE
  ) is
  begin
    state                 := C_SPW_RX_STATE_DEFAULT;
    state.previous_data   := data;
    state.previous_strobe := strobe;
    state.initialized     := true;
    state.valid           := is_binary(data) and is_binary(strobe);
    if not state.valid then
      alert(TB_ERROR, "spw_init_rx: Data and Strobe must be '0' or '1'", scope);
    end if;
  end procedure;


  --==========================================================================================
  -- Transmit
  --==========================================================================================
  procedure spw_send_bit(
    constant value  : in    std_logic;
    signal   data   : inout std_logic;
    signal   strobe : inout std_logic;
    constant config : in    t_spw_bfm_config := C_SPW_BFM_CONFIG_DEFAULT;
    constant scope  : in    string           := C_BFM_SCOPE
  ) is
  begin
    if config.bit_time <= 0 ns or not (is_binary(value) and is_binary(data) and is_binary(strobe)) then
      alert(TB_ERROR, "spw_send_bit: needs a positive bit time and '0'/'1' on value, Data and Strobe", scope);
      return;
    end if;
    if value = data then
      strobe <= not strobe;
    end if;
    data <= value;
    wait for config.bit_time;
  end procedure;

  procedure spw_send_character(
    constant flag    : in    std_logic;
    constant payload : in    std_logic_vector;
    variable state   : inout t_spw_tx_state;
    signal   data    : inout std_logic;
    signal   strobe  : inout std_logic;
    constant config  : in    t_spw_bfm_config := C_SPW_BFM_CONFIG_DEFAULT;
    constant scope   : in    string           := C_BFM_SCOPE
  ) is
    constant C_PAYLOAD : std_logic_vector(payload'length - 1 downto 0) := payload;
  begin
    if not ((flag = '0' and payload'length = 8) or (flag = '1' and payload'length = 2)) or is_x(payload) then
      alert(TB_ERROR, "spw_send_character: data needs 8 payload bits, control needs 2", scope);
      return;
    end if;
    -- Odd parity over the previous payload, this parity bit and this flag.
    spw_send_bit(not (state.previous_payload_xor xor flag), data, strobe, config, scope);
    spw_send_bit(flag, data, strobe, config, scope);
    for i in 0 to C_PAYLOAD'high loop
      spw_send_bit(C_PAYLOAD(i), data, strobe, config, scope);
    end loop;
    state.previous_payload_xor := xor C_PAYLOAD;
  end procedure;

  procedure spw_send_token(
    constant token  : in    t_spw_token;
    variable state  : inout t_spw_tx_state;
    signal   data   : inout std_logic;
    signal   strobe : inout std_logic;
    constant config : in    t_spw_bfm_config := C_SPW_BFM_CONFIG_DEFAULT;
    constant scope  : in    string           := C_BFM_SCOPE
  ) is
  begin
    case token.kind is
      when SPW_TOKEN_DATA => spw_send_character('0', token.data, state, data, strobe, config, scope);
      when SPW_TOKEN_FCT  => spw_send_character('1', C_SPW_FCT_CODE, state, data, strobe, config, scope);
      when SPW_TOKEN_EOP  => spw_send_character('1', C_SPW_EOP_CODE, state, data, strobe, config, scope);
      when SPW_TOKEN_EEP  => spw_send_character('1', C_SPW_EEP_CODE, state, data, strobe, config, scope);
      when SPW_TOKEN_NULL =>
        spw_send_character('1', C_SPW_ESC_CODE, state, data, strobe, config, scope);
        spw_send_character('1', C_SPW_FCT_CODE, state, data, strobe, config, scope);
      when SPW_TOKEN_BROADCAST =>
        spw_send_character('1', C_SPW_ESC_CODE, state, data, strobe, config, scope);
        spw_send_character('0', token.data, state, data, strobe, config, scope);
    end case;
  end procedure;


  --==========================================================================================
  -- Receive
  --==========================================================================================
  procedure spw_sample_bit(
    variable value   : out   std_logic;
    variable sample  : out   t_spw_bit_sample;
    variable state   : inout t_spw_rx_state;
    signal   data    : in    std_logic;
    signal   strobe  : in    std_logic;
    constant timeout : in    time
  ) is
  begin
    wait on data, strobe for timeout;
    if not (data'event or strobe'event) then
      sample := SPW_BIT_TIMEOUT;
    elsif not (is_binary(data) and is_binary(strobe)) then
      sample := SPW_BIT_NONBINARY;
    elsif not ((data /= state.previous_data) xor (strobe /= state.previous_strobe)) then
      sample := SPW_BIT_BAD_TRANSITION;  -- Exactly one line must change per bit
    else
      sample := SPW_BIT_RECEIVED;
    end if;
    value                 := data;
    state.previous_data   := data;
    state.previous_strobe := strobe;
  end procedure;

  -- Map a completed character to the token it starts. ESC is not a token by itself:
  -- it sets 'escaped' and is combined with the next character.
  procedure character_to_token(
    constant character : in    t_spw_character;
    variable state     : inout t_spw_rx_state;
    variable token     : out   t_spw_token;
    variable ready     : out   boolean;
    variable error     : out   t_spw_decode_error
  ) is
  begin
    token := C_SPW_NULL_TOKEN;
    ready := true;
    error := SPW_DECODE_OK;
    if state.escaped then
      -- ESC+FCT is NULL, ESC+data is a broadcast code. ESC+ESC/EOP/EEP is an ESC error (ECSS 5.4.9).
      state.escaped := false;
      if not character.is_control then
        token := (SPW_TOKEN_BROADCAST, character.data);
      elsif character.control /= SPW_FCT then
        error := SPW_DECODE_ESCAPE;
        ready := false;
      end if;
      return;
    end if;
    if not character.is_control then
      token := (SPW_TOKEN_DATA, character.data);
      return;
    end if;
    case character.control is
      when SPW_FCT => token.kind := SPW_TOKEN_FCT;
      when SPW_EOP => token.kind := SPW_TOKEN_EOP;
      when SPW_EEP => token.kind := SPW_TOKEN_EEP;
      when SPW_ESC =>
        state.escaped := true;
        ready         := false;
    end case;
  end procedure;

  procedure spw_decode_bit(
    constant bit_value : in    std_logic;
    variable state     : inout t_spw_rx_state;
    variable token     : out   t_spw_token;
    variable ready     : out   boolean;
    variable error     : out   t_spw_decode_error
  ) is
    variable v_last_bit  : natural;
    variable v_character : t_spw_character;
  begin
    token := C_SPW_NULL_TOKEN;
    ready := false;
    error := SPW_DECODE_OK;

    case state.bit_index is
      when 0 =>
        state.parity_bit := bit_value;
      when 1 =>
        -- The header confirms the parity of the previous character's payload.
        if state.parity_bit /= not (state.previous_payload_xor xor bit_value) then
          error := SPW_DECODE_PARITY;
          return;
        end if;
        state.flag    := bit_value;
        state.payload := x"00";
        -- The pending character is now confirmed and can be released as a token.
        if state.has_pending then
          state.has_pending := false;
          character_to_token(state.pending, state, token, ready, error);
        end if;
      when others =>
        state.payload(state.bit_index - 2) := bit_value;
    end case;

    v_last_bit := 9;
    if state.flag = '1' then
      v_last_bit := 3;
    end if;
    if state.bit_index >= 2 and state.bit_index = v_last_bit then
      -- Character complete: hold it until the next header confirms its parity.
      state.previous_payload_xor := xor state.payload;
      v_character := (is_control => state.flag = '1', data => state.payload, control => SPW_FCT);
      if state.flag = '1' then
        case state.payload(1 downto 0) is
          when C_SPW_FCT_CODE => v_character.control := SPW_FCT;
          when C_SPW_EOP_CODE => v_character.control := SPW_EOP;
          when C_SPW_EEP_CODE => v_character.control := SPW_EEP;
          when others         => v_character.control := SPW_ESC;
        end case;
      end if;
      state.pending     := v_character;
      state.has_pending := true;
      state.bit_index   := 0;
    else
      state.bit_index := state.bit_index + 1;
    end if;
  end procedure;

  procedure spw_read_token(
    variable token   : out   t_spw_token;
    variable state   : inout t_spw_rx_state;
    signal   data    : in    std_logic;
    signal   strobe  : in    std_logic;
    constant timeout : in    time   := 10 us;
    constant scope   : in    string := C_BFM_SCOPE
  ) is
    variable v_bit    : std_logic;
    variable v_sample : t_spw_bit_sample;
    variable v_ready  : boolean := false;
    variable v_error  : t_spw_decode_error;
  begin
    token := C_SPW_NULL_TOKEN;
    if state.valid and not state.initialized then
      state.valid := false;
      alert(TB_ERROR, "spw_read_token: call spw_init_rx first", scope);
    end if;
    while state.valid and not v_ready loop
      spw_sample_bit(v_bit, v_sample, state, data, strobe, timeout);
      if v_sample /= SPW_BIT_RECEIVED then
        state.valid := false;
        alert(ERROR, "spw_read_token: " & to_string(v_sample), scope);
        exit;
      end if;
      spw_decode_bit(v_bit, state, token, v_ready, v_error);
      if v_error /= SPW_DECODE_OK then
        state.valid := false;
        v_ready     := false;
        alert(ERROR, "spw_read_token: " & to_string(v_error), scope);
      end if;
    end loop;
  end procedure;

  function to_string(sample : t_spw_bit_sample) return string is
  begin
    case sample is
      when SPW_BIT_RECEIVED       => return "Bit received";
      when SPW_BIT_TIMEOUT        => return "Timeout waiting for a Data/Strobe transition";
      when SPW_BIT_NONBINARY      => return "Data or Strobe is not '0'/'1'";
      when SPW_BIT_BAD_TRANSITION => return "Data and Strobe changed in the same bit (exactly one must change)";
    end case;
  end function;

  function to_string(error : t_spw_decode_error) return string is
  begin
    case error is
      when SPW_DECODE_OK     => return "OK";
      when SPW_DECODE_PARITY => return "Parity error";
      when SPW_DECODE_ESCAPE => return "ESC followed by ESC, EOP or EEP";
    end case;
  end function;

end package body spw_bfm_pkg;
