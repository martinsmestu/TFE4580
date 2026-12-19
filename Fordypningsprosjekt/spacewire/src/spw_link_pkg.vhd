--==========================================================================================
-- Description: SpaceWire link layer: startup state machine, flow control and buffering.
--
--   One t_spw_link object represents one link endpoint. Two processes keep the link
--   alive in the background:
--     spw_link_tx  owns the outgoing wires: sends NULLs, FCTs and queued packet data.
--     spw_link_rx  owns the incoming wires: finds the first NULL, decodes tokens, and
--                  hands them to the link (credit from FCTs, N-Chars to the RX buffer).
--   The test sequencer (or VVC executor) only talks to the t_spw_link object:
--     send_packet / spw_await_tx_idle   to transmit
--     spw_receive_packet                to receive
--     start / stop / status             to control and observe the link
--
--   Every time the connection is (re)started or fails, 'generation' is incremented.
--   Processes and waiting procedures compare it with the value they started with to
--   notice that the connection they were working on no longer exists.
--==========================================================================================

library ieee;
use ieee.std_logic_1164.all;

library uvvm_util;
context uvvm_util.uvvm_util_context;

use work.spw_bfm_pkg.all;

package spw_link_pkg is

  --==========================================================================================
  -- Types and constants
  --==========================================================================================
  constant C_SPW_RX_CAPACITY  : positive := 256;     -- Max receive buffer (N-Chars)
  constant C_SPW_TX_CAPACITY  : positive := 256;     -- Transmit queue (N-Chars, incl. terminator)
  constant C_SPW_MAX_BIT_TIME : time     := 500 ns;  -- Slowest allowed rate, 2 Mbit/s (ECSS 5.4.10.2)

  -- Link states (ECSS-E-ST-50-12C: ErrorReset, ErrorWait, Ready/Started, Connecting, Run)
  type t_spw_link_phase is (SPW_LINK_DISABLED, SPW_LINK_RESET, SPW_LINK_WAIT,
                            SPW_LINK_STARTED, SPW_LINK_CONNECTING, SPW_LINK_RUN,
                            SPW_LINK_ERROR);

  -- DISCONNECT, PARITY, ESCAPE and CREDIT are the ECSS error flags (5.5.3).
  -- The others are reasons the state machine goes to ErrorReset that ECSS does not name:
  --   STARTUP_TIMEOUT  no NULL/FCT within 12.8 us in Started/Connecting
  --   UNEXPECTED_CHAR  FCT, N-Char or broadcast code in a state where it is not allowed
  --   DS_ERROR         Data and Strobe changed together, or not '0'/'1'
  --   BUFFER_OVERFLOW  RX buffer full (cannot happen if the peer respects credit)
  type t_spw_link_error is (SPW_NO_ERROR, SPW_DISCONNECT, SPW_PARITY_ERROR, SPW_ESCAPE_ERROR,
                            SPW_CREDIT_ERROR, SPW_STARTUP_TIMEOUT, SPW_UNEXPECTED_CHAR,
                            SPW_DS_ERROR, SPW_BUFFER_OVERFLOW);

  type t_spw_link_config is record
    run_bit_time       : time;                                   -- TX bit period in Run, max 500 ns (startup is always 100 ns)
    disconnect_timeout : time;                                   -- Max silence on RX once traffic has started
    startup_timeout    : time;                                   -- Deadline for each NULL/FCT handshake stage
    reset_time         : time;                                   -- Quiet time after TX has stopped (ErrorReset)
    wait_time          : time;                                   -- Settling time before starting (ErrorWait)
    poll_interval      : time;                                   -- Resolution of the background processes
    rx_capacity        : positive range 8 to C_SPW_RX_CAPACITY;  -- RX buffer size; limits credit given to the peer
    auto_reconnect     : boolean;                                -- Restart the handshake after a link error
    error_severity     : t_alert_level;                          -- Alert level for detected link errors
  end record;
  constant C_SPW_LINK_CONFIG_DEFAULT : t_spw_link_config := (
    run_bit_time       => 100 ns,
    disconnect_timeout => 850 ns,
    startup_timeout    => 12.8 us,
    reset_time         => 6.4 us,
    wait_time          => 12.8 us,
    poll_interval      => 10 ns,
    rx_capacity        => C_SPW_RX_CAPACITY,
    auto_reconnect     => true,
    error_severity     => ERROR
  );

  type t_spw_link_status is record
    phase                    : t_spw_link_phase;
    generation               : natural;           -- Incremented on every start, stop and link error
    tx_credit                : natural;           -- N-Chars we may still send (granted by the peer)
    rx_credit                : natural;           -- N-Chars the peer may still send (granted by us)
    tx_queued                : natural;           -- N-Chars waiting in the TX queue
    tx_busy                  : boolean;           -- An N-Char is being sent right now
    rx_buffered              : natural;           -- N-Chars waiting in the RX buffer
    errors                   : natural;           -- Link errors since the last start
    last_error               : t_spw_link_error;
    tx_nchars, rx_nchars     : natural;           -- Traffic counters
    tx_packets, rx_packets   : natural;
    fcts_sent, fcts_received : natural;
  end record;


  --==========================================================================================
  -- t_spw_link: one link endpoint. No method waits for simulation time.
  --==========================================================================================
  type t_spw_link is protected

    ----------------------------------------------------------------------------
    -- Control and status (sequencer / VVC)
    ----------------------------------------------------------------------------
    -- Start a new handshake with the given configuration. Like an ECSS Port Reset, a
    -- restart empties both the TX queue and the RX buffer.
    procedure start(constant config : in t_spw_link_config := C_SPW_LINK_CONFIG_DEFAULT);
    -- Stop the link (ECSS LinkDisabled). TX goes quiet and queued TX data is dropped.
    -- Received packets stay in the RX buffer; a partly received packet gets an EEP.
    procedure stop;
    -- Change the TX bit period used in Run.
    procedure set_bit_time(constant bit_time : in time);
    impure function status return t_spw_link_status;
    impure function get_config return t_spw_link_config;

    ----------------------------------------------------------------------------
    -- Packet data (sequencer / VVC)
    ----------------------------------------------------------------------------
    -- Queue a whole packet plus terminator. accepted=false if it does not fit or the
    -- link is stopped/failed; the queue is then left unchanged.
    procedure send_packet(
      constant data_array  : in  t_spw_data_array;
      constant termination : in  t_spw_packet_termination;
      variable accepted    : out boolean
    );
    -- Take the next received N-Char (DATA, EOP or EEP) from the RX buffer, if any.
    procedure take_received(
      variable token     : out t_spw_token;
      variable available : out boolean
    );
    -- Drop the rest of the packet currently being read (up to and including its EOP/EEP).
    procedure discard_rest_of_packet;

    ----------------------------------------------------------------------------
    -- Internal: used only by spw_link_tx, spw_link_rx and spw_receive_packet
    ----------------------------------------------------------------------------
    procedure tick;                                                 -- Advance timers/handshake
    procedure acknowledge_reset(constant generation : in natural);  -- TX wires are quiet
    procedure next_tx_token(                                        -- What TX should send next
      variable token    : out t_spw_token;
      variable bit_time : out time;
      variable send     : out boolean
    );
    procedure end_token(constant token : in t_spw_token);           -- TX finished a token
    procedure saw_null;                                             -- RX found the first NULL
    procedure receive_token(constant token : in t_spw_token);      -- RX decoded a token
    procedure fail(constant reason : in t_spw_link_error; constant detail : in string);

  end protected t_spw_link;


  --==========================================================================================
  -- Background processes (one of each per link endpoint, never return)
  --==========================================================================================
  procedure spw_link_tx(
    variable link   : inout t_spw_link;
    signal   data   : inout std_logic;
    signal   strobe : inout std_logic
  );

  procedure spw_link_rx(
    variable link   : inout t_spw_link;
    signal   data   : in    std_logic;
    signal   strobe : in    std_logic
  );


  --==========================================================================================
  -- Blocking operations for the sequencer / VVC executor
  --==========================================================================================

  ------------------------------------------
  -- spw_await_running
  ------------------------------------------
  -- - Wait until the link is in Run. success=false on timeout.
  procedure spw_await_running(
    variable link    : inout t_spw_link;
    variable success : out   boolean;
    constant timeout : in    time := 100 us
  );

  ------------------------------------------
  -- spw_await_tx_idle
  ------------------------------------------
  -- - Wait until all queued data has been sent. success=false on timeout or link error.
  procedure spw_await_tx_idle(
    variable link    : inout t_spw_link;
    variable success : out   boolean;
    constant timeout : in    time := 100 us
  );

  ------------------------------------------
  -- spw_receive_packet
  ------------------------------------------
  -- - Receive one packet (data up to EOP/EEP). timeout covers the whole packet.
  -- - If the packet is longer than data_array, the rest is read and dropped so the next
  --   receive starts at a packet boundary; success is then false and an ERROR is raised.
  -- - On a timeout in the middle of a packet, the bytes so far are returned with
  --   success=false, and the rest of that packet is dropped when it arrives.
  -- - A link error does not stop the receive: the link ends a partly received packet
  --   with EEP (ECSS 5.5.8.4), which is returned like any other packet.
  procedure spw_receive_packet(
    variable link            : inout t_spw_link;
    variable data_array      : out   t_spw_data_array;
    variable received_length : out   natural;
    variable termination     : out   t_spw_packet_termination;
    variable success         : out   boolean;
    constant timeout         : in    time := 100 us
  );

end package spw_link_pkg;


package body spw_link_pkg is

  --==========================================================================================
  -- t_spw_link
  --==========================================================================================
  type t_spw_link is protected body

    -- One extra RX slot so an EEP can always be added after a link error (ECSS 5.5.8.4).
    constant C_RX_SLOTS : positive := C_SPW_RX_CAPACITY + 1;
    type t_rx_buffer is array (0 to C_RX_SLOTS - 1) of t_spw_token;
    type t_tx_buffer is array (0 to C_SPW_TX_CAPACITY - 1) of t_spw_token;

    variable v_config : t_spw_link_config := C_SPW_LINK_CONFIG_DEFAULT;
    variable v_status : t_spw_link_status := (
      phase => SPW_LINK_DISABLED, generation => 0, tx_credit => 0, rx_credit => 0,
      tx_queued => 0, tx_busy => false, rx_buffered => 0, errors => 0, last_error => SPW_NO_ERROR,
      tx_nchars => 0, rx_nchars => 0, tx_packets => 0, rx_packets => 0,
      fcts_sent => 0, fcts_received => 0
    );

    -- Circular buffers. Fill level is v_status.rx_buffered / v_status.tx_queued.
    variable v_rx_buffer       : t_rx_buffer;
    variable v_rx_head         : natural := 0;
    variable v_rx_in_packet    : boolean := false;  -- Last N-Char written was DATA
    variable v_rx_skip         : boolean := false;  -- Drop N-Chars up to the next EOP/EEP
    variable v_tx_buffer : t_tx_buffer;
    variable v_tx_head   : natural := 0;

    -- Handshake progress for the current generation
    variable v_deadline           : time    := 0 ns;
    variable v_got_null           : boolean := false;
    variable v_sent_null          : boolean := false;
    variable v_got_fct            : boolean := false;
    variable v_sent_fct           : boolean := false;
    variable v_reset_acknowledged : boolean := false;

    ----------------------------------------------------------------------------
    -- Private helpers
    ----------------------------------------------------------------------------
    procedure clear_tx_queue is
    begin
      v_status.tx_queued := 0;
      v_tx_head          := 0;
    end procedure;

    procedure clear_rx_buffer is
    begin
      v_status.rx_buffered := 0;
      v_rx_head            := 0;
      v_rx_in_packet       := false;
      v_rx_skip            := false;
    end procedure;

    procedure write_rx(constant token : in t_spw_token) is
    begin
      v_rx_buffer((v_rx_head + v_status.rx_buffered) mod C_RX_SLOTS) := token;
      v_status.rx_buffered := v_status.rx_buffered + 1;
      v_rx_in_packet       := token.kind = SPW_TOKEN_DATA;
    end procedure;

    -- ECSS 5.5.8.4: when leaving Run because of an error or LinkDisabled, a packet that
    -- was only partly received is ended with EEP. (The TX queue holds at most the packet
    -- being sent, so dropping the queue drops "the remainder of the packet".)
    procedure end_partial_rx_packet is
    begin
      if v_status.phase = SPW_LINK_RUN and v_rx_in_packet then
        write_rx((SPW_TOKEN_EEP, x"00"));
      end if;
    end procedure;

    -- Forget everything about the current connection (but not the buffers).
    procedure new_generation(constant phase : in t_spw_link_phase) is
    begin
      v_status.generation  := v_status.generation + 1;
      v_status.phase       := phase;
      v_status.tx_credit   := 0;
      v_status.rx_credit   := 0;
      v_status.tx_busy     := false;
      v_got_null           := false;
      v_sent_null          := false;
      v_got_fct            := false;
      v_sent_fct           := false;
      v_reset_acknowledged := false;
    end procedure;

    ----------------------------------------------------------------------------
    -- Control and status
    ----------------------------------------------------------------------------
    procedure start(constant config : in t_spw_link_config := C_SPW_LINK_CONFIG_DEFAULT) is
    begin
      if config.run_bit_time <= 0 ns or config.run_bit_time > C_SPW_MAX_BIT_TIME or
         config.run_bit_time >= config.disconnect_timeout or
         config.disconnect_timeout <= 100 ns or config.poll_interval <= 0 ns or
         config.poll_interval >= config.disconnect_timeout or config.startup_timeout <= 0 ns or
         config.reset_time <= 0 ns or config.wait_time <= 0 ns then
        alert(TB_ERROR, "spw_link.start: invalid timing configuration", C_BFM_SCOPE);
        return;
      end if;
      if v_status.phase /= SPW_LINK_DISABLED then
        clear_tx_queue;  -- Restart: data queued for the old connection is dropped
      end if;
      clear_rx_buffer;
      v_config := config;
      new_generation(SPW_LINK_RESET);
      v_status.errors        := 0;
      v_status.last_error    := SPW_NO_ERROR;
      v_status.tx_nchars     := 0;
      v_status.rx_nchars     := 0;
      v_status.tx_packets    := 0;
      v_status.rx_packets    := 0;
      v_status.fcts_sent     := 0;
      v_status.fcts_received := 0;
    end procedure;

    procedure stop is
    begin
      end_partial_rx_packet;
      new_generation(SPW_LINK_DISABLED);
      clear_tx_queue;
    end procedure;

    procedure set_bit_time(constant bit_time : in time) is
    begin
      if bit_time <= 0 ns or bit_time > C_SPW_MAX_BIT_TIME or bit_time >= v_config.disconnect_timeout then
        alert(TB_ERROR, "spw_link.set_bit_time: bit time must be positive, at most 500 ns (2 Mbit/s) " &
              "and below the disconnect timeout", C_BFM_SCOPE);
      else
        v_config.run_bit_time := bit_time;
      end if;
    end procedure;

    impure function status return t_spw_link_status is
    begin
      return v_status;
    end function;

    impure function get_config return t_spw_link_config is
    begin
      return v_config;
    end function;

    ----------------------------------------------------------------------------
    -- Packet data
    ----------------------------------------------------------------------------
    procedure send_packet(
      constant data_array  : in  t_spw_data_array;
      constant termination : in  t_spw_packet_termination;
      variable accepted    : out boolean
    ) is
      variable v_token : t_spw_token;
      variable v_index : natural;
    begin
      accepted := false;
      if v_status.phase = SPW_LINK_DISABLED or v_status.phase = SPW_LINK_ERROR or
         data_array'length + 1 > C_SPW_TX_CAPACITY - v_status.tx_queued then
        return;
      end if;
      for i in 0 to data_array'length loop
        if i < data_array'length then
          v_token := (SPW_TOKEN_DATA, data_array(data_array'left + i));
        elsif termination = SPW_EEP then
          v_token := (SPW_TOKEN_EEP, x"00");
        else
          v_token := (SPW_TOKEN_EOP, x"00");
        end if;
        v_index              := (v_tx_head + v_status.tx_queued) mod C_SPW_TX_CAPACITY;
        v_tx_buffer(v_index) := v_token;
        v_status.tx_queued   := v_status.tx_queued + 1;
      end loop;
      accepted := true;
    end procedure;

    procedure take_received(
      variable token     : out t_spw_token;
      variable available : out boolean
    ) is
    begin
      token     := C_SPW_NULL_TOKEN;
      available := false;
      while v_status.rx_buffered > 0 loop
        token                := v_rx_buffer(v_rx_head);
        v_rx_head            := (v_rx_head + 1) mod C_RX_SLOTS;
        v_status.rx_buffered := v_status.rx_buffered - 1;
        if not v_rx_skip then
          available := true;
          return;
        end if;
        -- Skipping the rest of a packet: stop skipping after its terminator.
        v_rx_skip := token.kind = SPW_TOKEN_DATA;
      end loop;
      token := C_SPW_NULL_TOKEN;
    end procedure;

    procedure discard_rest_of_packet is
    begin
      v_rx_skip := true;
    end procedure;

    ----------------------------------------------------------------------------
    -- Internal: startup state machine and error handling
    ----------------------------------------------------------------------------
    procedure fail(constant reason : in t_spw_link_error; constant detail : in string) is
    begin
      if v_status.phase = SPW_LINK_DISABLED or v_status.phase = SPW_LINK_RESET or v_status.phase = SPW_LINK_ERROR then
        return;  -- Already down: report only the first error
      end if;
      v_status.errors     := v_status.errors + 1;
      v_status.last_error := reason;
      end_partial_rx_packet;
      new_generation(SPW_LINK_ERROR);
      clear_tx_queue;
      alert(v_config.error_severity, "SpaceWire link: " & t_spw_link_error'image(reason) & ": " & detail, C_BFM_SCOPE);
    end procedure;

    procedure tick is
      alias phase is v_status.phase;
    begin
      if phase = SPW_LINK_RESET and v_reset_acknowledged and now >= v_deadline then
        phase      := SPW_LINK_WAIT;
        v_deadline := now + v_config.wait_time;
      elsif phase = SPW_LINK_WAIT and now >= v_deadline then
        phase      := SPW_LINK_STARTED;
        v_deadline := now + v_config.startup_timeout;
      end if;
      if phase = SPW_LINK_STARTED and v_got_null and v_sent_null then
        phase      := SPW_LINK_CONNECTING;
        v_deadline := now + v_config.startup_timeout;
      end if;
      if phase = SPW_LINK_CONNECTING and v_got_fct and v_sent_fct then
        phase := SPW_LINK_RUN;
      end if;
      if (phase = SPW_LINK_STARTED or phase = SPW_LINK_CONNECTING) and now >= v_deadline then
        fail(SPW_STARTUP_TIMEOUT, "NULL/FCT handshake did not complete");
      end if;
    end procedure;

    procedure acknowledge_reset(constant generation : in natural) is
    begin
      if generation /= v_status.generation then
        return;
      end if;
      if v_status.phase = SPW_LINK_RESET or (v_status.phase = SPW_LINK_ERROR and v_config.auto_reconnect) then
        v_status.phase       := SPW_LINK_RESET;
        v_reset_acknowledged := true;
        v_deadline           := now + v_config.reset_time;  -- Timed from actual TX silence
      end if;
    end procedure;

    ----------------------------------------------------------------------------
    -- Internal: transmit side
    ----------------------------------------------------------------------------
    -- Priority: FCT (if we have room to grant 8 more), then queued data (if we have
    -- credit), then NULL. send=false when the link is not in a sending state.
    procedure next_tx_token(
      variable token    : out t_spw_token;
      variable bit_time : out time;
      variable send     : out boolean
    ) is
      alias phase is v_status.phase;
    begin
      tick;
      token    := C_SPW_NULL_TOKEN;
      bit_time := C_BIT_TIME;
      send     := phase = SPW_LINK_STARTED or phase = SPW_LINK_CONNECTING or phase = SPW_LINK_RUN;
      if phase = SPW_LINK_RUN then
        bit_time := v_config.run_bit_time;
      end if;
      if phase /= SPW_LINK_CONNECTING and phase /= SPW_LINK_RUN then
        return;
      end if;

      -- In Connecting we send one FCT; in Run as many as the RX buffer allows (max 56 outstanding).
      if v_status.rx_credit <= 48 and v_status.rx_buffered + v_status.rx_credit + 8 <= v_config.rx_capacity and
         (phase = SPW_LINK_RUN or not v_sent_fct) then
        v_status.rx_credit := v_status.rx_credit + 8;  -- Reserve room before the FCT is sent
        token.kind         := SPW_TOKEN_FCT;
        return;
      end if;

      if phase = SPW_LINK_RUN and v_status.tx_queued > 0 and v_status.tx_credit > 0 then
        token              := v_tx_buffer(v_tx_head);
        v_tx_head          := (v_tx_head + 1) mod C_SPW_TX_CAPACITY;
        v_status.tx_queued := v_status.tx_queued - 1;
        v_status.tx_credit := v_status.tx_credit - 1;
        v_status.tx_busy   := true;
      end if;
    end procedure;

    procedure end_token(constant token : in t_spw_token) is
    begin
      v_status.tx_busy := false;
      case token.kind is
        when SPW_TOKEN_NULL =>
          v_sent_null := true;
        when SPW_TOKEN_FCT =>
          v_sent_fct         := true;
          v_status.fcts_sent := v_status.fcts_sent + 1;
        when SPW_TOKEN_DATA =>
          v_status.tx_nchars := v_status.tx_nchars + 1;
        when SPW_TOKEN_EOP | SPW_TOKEN_EEP =>
          v_status.tx_nchars  := v_status.tx_nchars + 1;
          v_status.tx_packets := v_status.tx_packets + 1;
        when SPW_TOKEN_BROADCAST =>
          null;  -- Never sent by the link
      end case;
      tick;
    end procedure;

    ----------------------------------------------------------------------------
    -- Internal: receive side
    ----------------------------------------------------------------------------
    procedure saw_null is
    begin
      if v_status.phase = SPW_LINK_WAIT or v_status.phase = SPW_LINK_STARTED or
         v_status.phase = SPW_LINK_CONNECTING or v_status.phase = SPW_LINK_RUN then
        v_got_null := true;
        tick;
      end if;
    end procedure;

    procedure receive_token(constant token : in t_spw_token) is
      alias phase is v_status.phase;
    begin
      tick;
      if token.kind = SPW_TOKEN_NULL then
        saw_null;
        return;
      end if;
      -- FCTs are allowed from Connecting, N-Chars and broadcast codes only in Run
      -- (ECSS 5.5.7.3-5.5.7.6).
      if phase /= SPW_LINK_CONNECTING and phase /= SPW_LINK_RUN then
        if phase = SPW_LINK_WAIT or phase = SPW_LINK_STARTED then
          fail(SPW_UNEXPECTED_CHAR, t_spw_token_kind'image(token.kind) & " before Connecting");
        end if;
        return;
      end if;

      if token.kind = SPW_TOKEN_BROADCAST then
        if phase /= SPW_LINK_RUN then
          fail(SPW_UNEXPECTED_CHAR, "Broadcast code before Run");
        end if;
        return;  -- Valid in Run; time-codes are not used by this VVC
      end if;

      if token.kind = SPW_TOKEN_FCT then
        if v_status.tx_credit > 48 then
          fail(SPW_CREDIT_ERROR, "Received FCT would exceed 56 transmit credits");
          return;
        end if;
        v_status.tx_credit     := v_status.tx_credit + 8;
        v_status.fcts_received := v_status.fcts_received + 1;
        v_got_fct              := true;
        tick;
        return;
      end if;

      -- N-Char (DATA, EOP or EEP)
      if phase /= SPW_LINK_RUN then
        fail(SPW_UNEXPECTED_CHAR, "N-Char before Run");
      elsif v_status.rx_credit = 0 then
        fail(SPW_CREDIT_ERROR, "Peer sent an N-Char without credit");
      elsif v_status.rx_buffered >= v_config.rx_capacity then
        fail(SPW_BUFFER_OVERFLOW, "Receive buffer overflow");
      else
        v_status.rx_credit := v_status.rx_credit - 1;
        write_rx(token);
        v_status.rx_nchars := v_status.rx_nchars + 1;
        if token.kind /= SPW_TOKEN_DATA then
          v_status.rx_packets := v_status.rx_packets + 1;
        end if;
      end if;
    end procedure;

  end protected body t_spw_link;


  --==========================================================================================
  -- spw_link_tx
  --==========================================================================================
  procedure spw_link_tx(
    variable link   : inout t_spw_link;
    signal   data   : inout std_logic;
    signal   strobe : inout std_logic
  ) is
    variable v_state      : t_spw_tx_state;
    variable v_generation : natural := natural'high;
    variable v_token      : t_spw_token;
    variable v_bit_time   : time;
    variable v_send       : boolean;
  begin
    loop
      link.tick;
      if v_generation /= link.status.generation then
        -- New connection (or stop/error): finish quietly with both lines low, so the
        -- peer sees silence, then let the link start its reset timer.
        v_generation := link.status.generation;
        data   <= data and strobe;
        strobe <= '0';
        wait for C_BIT_TIME;
        data   <= '0';
        wait for C_BIT_TIME;
        spw_init_tx(v_state);
        link.acknowledge_reset(v_generation);
      else
        link.next_tx_token(v_token, v_bit_time, v_send);
        if v_send then
          spw_send_token(v_token, v_state, data, strobe, (bit_time => v_bit_time));
          if link.status.generation = v_generation then
            link.end_token(v_token);
          end if;
        else
          wait for link.get_config.poll_interval;
        end if;
      end if;
    end loop;
  end procedure;


  --==========================================================================================
  -- spw_link_rx
  --==========================================================================================
  procedure spw_link_rx(
    variable link   : inout t_spw_link;
    signal   data   : in    std_logic;
    signal   strobe : in    std_logic
  ) is
    -- First NULL incl. its three parity bits: ESC, FCT and the next character's parity
    -- bit (always 0, since the next character is a control character). ECSS 5.4.6.
    constant C_NULL_PATTERN : std_logic_vector(8 downto 0) := "011101000";

    variable v_config       : t_spw_link_config;
    variable v_status       : t_spw_link_status;
    variable v_generation   : natural;
    variable v_state        : t_spw_rx_state;
    variable v_value        : std_logic;
    variable v_sample       : t_spw_bit_sample;
    variable v_seen_bit     : boolean;
    variable v_last_bit     : time;
    variable v_synchronized : boolean;
    variable v_window       : std_logic_vector(8 downto 0);
    variable v_bits_seen    : natural;
    variable v_token        : t_spw_token;
    variable v_ready        : boolean;
    variable v_error        : t_spw_decode_error;

    procedure fail(constant reason : t_spw_link_error; constant message : string) is
    begin
      v_state.valid := false;
      link.fail(reason, message);
    end procedure;

    impure function receiving(status : t_spw_link_status) return boolean is
    begin
      return status.phase = SPW_LINK_WAIT or status.phase = SPW_LINK_STARTED or
             status.phase = SPW_LINK_CONNECTING or status.phase = SPW_LINK_RUN;
    end function;
  begin
    loop
      -- Wait until the link expects traffic
      link.tick;
      v_config := link.get_config;
      v_status := link.status;
      if not receiving(v_status) then
        wait for v_config.poll_interval;
        next;
      end if;

      -- New connection: start from scratch
      v_generation          := v_status.generation;
      v_state               := C_SPW_RX_STATE_DEFAULT;
      v_state.previous_data   := data;
      v_state.previous_strobe := strobe;
      v_seen_bit            := false;
      v_synchronized        := false;
      v_window              := (others => '0');
      v_bits_seen           := 0;
      if (data /= '0' and data /= '1') or (strobe /= '0' and strobe /= '1') then
        fail(SPW_DS_ERROR, "Data or Strobe is not '0'/'1'");
      end if;

      while v_state.valid loop
        spw_sample_bit(v_value, v_sample, v_state, data, strobe, v_config.poll_interval);
        link.tick;
        v_status := link.status;
        exit when v_status.generation /= v_generation or not receiving(v_status);

        -- Line-level checks
        case v_sample is
          when SPW_BIT_TIMEOUT =>
            if v_seen_bit and now - v_last_bit >= v_config.disconnect_timeout then
              fail(SPW_DISCONNECT, "No Data/Strobe transition within disconnect timeout");
            end if;
            next;
          when SPW_BIT_NONBINARY | SPW_BIT_BAD_TRANSITION =>
            fail(SPW_DS_ERROR, to_string(v_sample));
            exit;
          when SPW_BIT_RECEIVED =>
            if v_seen_bit and now = v_last_bit then
              fail(SPW_DS_ERROR, "Data and Strobe changed in different delta cycles of the same time step");
              exit;
            elsif v_seen_bit and now - v_last_bit > v_config.disconnect_timeout then
              fail(SPW_DISCONNECT, "Late Data/Strobe transition");
              exit;
            end if;
        end case;
        v_last_bit := now;
        v_seen_bit := true;

        -- Before the first NULL we do not know where characters start: search for it.
        if not v_synchronized then
          v_window    := v_window(7 downto 0) & v_value;
          v_bits_seen := v_bits_seen + 1;
          if v_bits_seen >= 9 and v_window = C_NULL_PATTERN then
            v_synchronized := true;
            -- The last bit was the parity bit of the next character: continue decoding there.
            v_state.parity_bit := '0';
            v_state.bit_index  := 1;
            link.saw_null;
          end if;
          next;
        end if;

        -- Decode
        spw_decode_bit(v_value, v_state, v_token, v_ready, v_error);
        case v_error is
          when SPW_DECODE_OK     => null;
          when SPW_DECODE_PARITY => fail(SPW_PARITY_ERROR, to_string(v_error));
          when SPW_DECODE_ESCAPE => fail(SPW_ESCAPE_ERROR, to_string(v_error));
        end case;
        if v_ready then
          link.receive_token(v_token);
          v_state.valid := link.status.generation = v_generation;
        end if;
      end loop;
    end loop;
  end procedure;


  --==========================================================================================
  -- Blocking operations
  --==========================================================================================

  -- Wait one poll interval, but not past the deadline.
  procedure wait_poll(variable link : inout t_spw_link; constant deadline : time) is
    constant C_POLL : time := link.get_config.poll_interval;
  begin
    if now + C_POLL < deadline then
      wait for C_POLL;
    elsif now < deadline then
      wait for deadline - now;
    end if;
  end procedure;

  procedure spw_await_running(
    variable link    : inout t_spw_link;
    variable success : out   boolean;
    constant timeout : in    time := 100 us
  ) is
    constant C_DEADLINE : time := now + timeout;
  begin
    loop
      success := link.status.phase = SPW_LINK_RUN;
      exit when success or now >= C_DEADLINE;
      wait_poll(link, C_DEADLINE);
    end loop;
  end procedure;

  procedure spw_await_tx_idle(
    variable link    : inout t_spw_link;
    variable success : out   boolean;
    constant timeout : in    time := 100 us
  ) is
    constant C_DEADLINE   : time    := now + timeout;
    constant C_GENERATION : natural := link.status.generation;
    variable v_status     : t_spw_link_status;
  begin
    success := false;
    loop
      v_status := link.status;
      -- A new generation means the queued data was discarded: not sent.
      exit when v_status.generation /= C_GENERATION or
                v_status.phase = SPW_LINK_DISABLED or v_status.phase = SPW_LINK_ERROR;
      if v_status.phase = SPW_LINK_RUN and v_status.tx_queued = 0 and not v_status.tx_busy then
        success := true;
        exit;
      end if;
      exit when now >= C_DEADLINE;
      wait_poll(link, C_DEADLINE);
    end loop;
  end procedure;

  procedure spw_receive_packet(
    variable link            : inout t_spw_link;
    variable data_array      : out   t_spw_data_array;
    variable received_length : out   natural;
    variable termination     : out   t_spw_packet_termination;
    variable success         : out   boolean;
    constant timeout         : in    time := 100 us
  ) is
    constant C_DEADLINE  : time := now + timeout;
    variable v_token     : t_spw_token;
    variable v_available : boolean;
    variable v_length    : natural := 0;
    variable v_started   : boolean := false;
    variable v_overflow  : boolean := false;
  begin
    data_array      := (data_array'range => (others => '0'));
    received_length := 0;
    termination     := SPW_EOP;
    success         := false;
    if not data_array'ascending then
      alert(TB_ERROR, "spw_receive_packet: data_array must have an ascending range", C_BFM_SCOPE);
      return;
    end if;
    loop
      link.take_received(v_token, v_available);
      if v_available then
        v_started := true;
        if v_token.kind = SPW_TOKEN_EOP or v_token.kind = SPW_TOKEN_EEP then
          if v_token.kind = SPW_TOKEN_EEP then
            termination := SPW_EEP;
          end if;
          success := not v_overflow;
          if v_overflow then
            alert(ERROR, "spw_receive_packet: packet longer than " & to_string(data_array'length) &
                  " bytes; the rest was dropped", C_BFM_SCOPE);
          end if;
          exit;
        elsif v_length = data_array'length then
          v_overflow := true;  -- Keep reading to the terminator
        else
          data_array(data_array'left + v_length) := v_token.data;
          v_length                               := v_length + 1;
          received_length                        := v_length;
        end if;
      elsif now >= C_DEADLINE then
        if v_started then
          link.discard_rest_of_packet;  -- So the next receive starts at a packet boundary
        end if;
        exit;
      else
        wait_poll(link, C_DEADLINE);
      end if;
    end loop;
  end procedure;

end package body spw_link_pkg;
