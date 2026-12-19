--==========================================================================================
-- Description: SpaceWire VVC: configuration, status and the commands a test sequencer uses.
--
--   spw_transmit  (TX channel)  Send one packet and wait until it has left the VVC.
--   spw_receive   (RX channel)  Receive one packet. Read it with fetch_result(), or let
--                               the scoreboard check it (data_routing => TO_SB).
--   spw_expect    (RX channel)  Receive one packet and compare it with an expected packet.
--
--   Link control (TX channel, so it runs in order with transmits):
--   spw_link_stop     Stop the link: TX goes quiet, queued data is dropped.
--   spw_link_start    (Re)start the link with shared_spw_vvc_config(TX, idx).bfm_config.
--   spw_set_bit_time  Change the TX bit period used in Run.
--
--   Link status (read directly by the sequencer, no command):
--   spw_get_link_status(idx)       Phase, credits, counters and last error.
--   spw_await_link_phase(idx, ...) Wait until the link reaches a phase, e.g. SPW_LINK_RUN.
--
--   The channel is given by the command, so the sequencer only names the instance:
--     spw_transmit(SPW_VVCT, 0, (x"12", x"34"), "Send two bytes");
--     spw_expect(SPW_VVCT, 1, (x"12", x"34"), "Expect them at the other end");
--==========================================================================================

library ieee;
use ieee.std_logic_1164.all;

library uvvm_util;
context uvvm_util.uvvm_util_context;

library uvvm_vvc_framework;
use uvvm_vvc_framework.ti_vvc_framework_support_pkg.all;

use work.spw_bfm_pkg.all;
use work.spw_link_pkg.all;
use work.transaction_pkg.all;
use work.vvc_cmd_pkg.all;
use work.td_target_support_pkg.all;
use work.vvc_sb_pkg.all;

package vvc_methods_pkg is

  --==========================================================================================
  -- VVC target, configuration and status
  --==========================================================================================
  constant C_VVC_NAME : string := "SPW_VVC";

  signal SPW_VVCT : t_vvc_target_record := set_vvc_target_defaults(C_VVC_NAME);
  alias THIS_VVCT : t_vvc_target_record is SPW_VVCT;

  -- The VVC's "BFM configuration" is the link configuration it was started with.
  -- (INSERT_DELAY with an integer argument waits that many Run bit periods.)
  alias t_bfm_config is t_spw_link_config;

  constant C_SPW_INTER_BFM_DELAY_DEFAULT : t_inter_bfm_delay := (
    delay_type                         => NO_DELAY,
    delay_in_time                      => 0 ns,
    inter_bfm_delay_violation_severity => WARNING
  );

  type t_vvc_config is record
    inter_bfm_delay                       : t_inter_bfm_delay;
    cmd_queue_count_max                   : natural;        -- DEPRECATED in UVVM: use entity generics
    cmd_queue_count_threshold             : natural;        -- DEPRECATED in UVVM: use entity generics
    cmd_queue_count_threshold_severity    : t_alert_level;  -- DEPRECATED in UVVM: use entity generics
    result_queue_count_max                : natural;        -- DEPRECATED in UVVM: use entity generics
    result_queue_count_threshold          : natural;        -- DEPRECATED in UVVM: use entity generics
    result_queue_count_threshold_severity : t_alert_level;  -- DEPRECATED in UVVM: use entity generics
    bfm_config                            : t_bfm_config;
    msg_id_panel                          : t_msg_id_panel;
    unwanted_activity_severity            : t_alert_level;  -- Required by the framework; not used
  end record;

  type t_vvc_config_array is array (t_channel range <>, natural range <>) of t_vvc_config;

  constant C_SPW_VVC_CONFIG_DEFAULT : t_vvc_config := (
    inter_bfm_delay                       => C_SPW_INTER_BFM_DELAY_DEFAULT,
    cmd_queue_count_max                   => C_CMD_QUEUE_COUNT_MAX,
    cmd_queue_count_threshold             => C_CMD_QUEUE_COUNT_THRESHOLD,
    cmd_queue_count_threshold_severity    => C_CMD_QUEUE_COUNT_THRESHOLD_SEVERITY,
    result_queue_count_max                => C_RESULT_QUEUE_COUNT_MAX,
    result_queue_count_threshold          => C_RESULT_QUEUE_COUNT_THRESHOLD,
    result_queue_count_threshold_severity => C_RESULT_QUEUE_COUNT_THRESHOLD_SEVERITY,
    bfm_config                            => C_SPW_LINK_CONFIG_DEFAULT,
    msg_id_panel                          => C_VVC_MSG_ID_PANEL_DEFAULT,
    unwanted_activity_severity            => C_UNWANTED_ACTIVITY_SEVERITY
  );

  type t_vvc_status is record
    current_cmd_idx  : natural;
    previous_cmd_idx : natural;
    pending_cmd_cnt  : natural;
  end record;

  type t_vvc_status_array is array (t_channel range <>, natural range <>) of t_vvc_status;

  constant C_VVC_STATUS_DEFAULT : t_vvc_status := (
    current_cmd_idx  => 0,
    previous_cmd_idx => 0,
    pending_cmd_cnt  => 0
  );

  shared variable shared_spw_vvc_config : t_vvc_config_array(t_channel'left to t_channel'right, 0 to C_VVC_MAX_INSTANCE_NUM - 1) := (others => (others => C_SPW_VVC_CONFIG_DEFAULT));
  shared variable shared_spw_vvc_status : t_vvc_status_array(t_channel'left to t_channel'right, 0 to C_VVC_MAX_INSTANCE_NUM - 1) := (others => (others => C_VVC_STATUS_DEFAULT));

  -- Packet scoreboard, one instance per VVC index (see vvc_sb_pkg)
  shared variable spw_vvc_sb : t_generic_sb;

  -- Copy of each VVC's link status, updated by spw_vvc every poll_interval.
  -- Read it with spw_get_link_status / spw_await_link_phase.
  type t_spw_link_status_array is array (natural range <>) of t_spw_link_status;
  shared variable shared_spw_link_status : t_spw_link_status_array(0 to C_VVC_MAX_INSTANCE_NUM - 1);


  --==========================================================================================
  -- Commands
  --==========================================================================================

  ------------------------------------------
  -- spw_transmit
  ------------------------------------------
  -- - Send data followed by EOP (or EEP). Completes when the last character has been sent.
  -- - Waits for link startup and for credit from the receiver. ERROR if not done within timeout.
  procedure spw_transmit(
    signal   VVCT                : inout t_vvc_target_record;
    constant vvc_instance_idx    : in    integer;
    constant data                : in    t_spw_data_array;
    constant msg                 : in    string;
    constant termination         : in    t_spw_packet_termination := SPW_EOP;
    constant timeout             : in    time                     := 1 ms;
    constant scope               : in    string                   := C_VVC_CMD_SCOPE_DEFAULT;
    constant parent_msg_id_panel : in    t_msg_id_panel           := C_UNUSED_MSG_ID_PANEL
  );

  ------------------------------------------
  -- spw_receive
  ------------------------------------------
  -- - Receive one packet within timeout.
  -- - data_routing NA: store the result for fetch_result(). A timeout gives success=false
  --   without an alert, so the sequencer can check for "no packet".
  -- - data_routing TO_SB: check the packet in spw_vvc_sb. A failed receive raises alert_level.
  procedure spw_receive(
    signal   VVCT                : inout t_vvc_target_record;
    constant vvc_instance_idx    : in    integer;
    constant data_routing        : in    t_data_routing;
    constant msg                 : in    string;
    constant timeout             : in    time           := 1 ms;
    constant alert_level         : in    t_alert_level  := ERROR;
    constant scope               : in    string         := C_VVC_CMD_SCOPE_DEFAULT;
    constant parent_msg_id_panel : in    t_msg_id_panel := C_UNUSED_MSG_ID_PANEL
  );

  procedure spw_receive(
    signal   VVCT                : inout t_vvc_target_record;
    constant vvc_instance_idx    : in    integer;
    constant msg                 : in    string;
    constant timeout             : in    time           := 1 ms;
    constant alert_level         : in    t_alert_level  := ERROR;
    constant scope               : in    string         := C_VVC_CMD_SCOPE_DEFAULT;
    constant parent_msg_id_panel : in    t_msg_id_panel := C_UNUSED_MSG_ID_PANEL
  );

  ------------------------------------------
  -- spw_expect
  ------------------------------------------
  -- - Receive one packet within timeout and compare length, terminator and data.
  -- - Raises alert_level on any difference or if no complete packet arrives.
  procedure spw_expect(
    signal   VVCT                : inout t_vvc_target_record;
    constant vvc_instance_idx    : in    integer;
    constant data                : in    t_spw_data_array;
    constant msg                 : in    string;
    constant termination         : in    t_spw_packet_termination := SPW_EOP;
    constant timeout             : in    time                     := 1 ms;
    constant alert_level         : in    t_alert_level            := ERROR;
    constant scope               : in    string                   := C_VVC_CMD_SCOPE_DEFAULT;
    constant parent_msg_id_panel : in    t_msg_id_panel           := C_UNUSED_MSG_ID_PANEL
  );


  ------------------------------------------
  -- spw_link_start
  ------------------------------------------
  -- - Start a new link handshake using shared_spw_vvc_config(TX, idx).bfm_config.
  -- - A link that is already running is restarted (queued data is dropped).
  -- - Returns when the start has been requested; use spw_await_link_phase to wait for Run.
  procedure spw_link_start(
    signal   VVCT                : inout t_vvc_target_record;
    constant vvc_instance_idx    : in    integer;
    constant msg                 : in    string;
    constant scope               : in    string         := C_VVC_CMD_SCOPE_DEFAULT;
    constant parent_msg_id_panel : in    t_msg_id_panel := C_UNUSED_MSG_ID_PANEL
  );

  ------------------------------------------
  -- spw_link_stop
  ------------------------------------------
  -- - Stop the link. TX goes quiet (both lines low) and queued data is dropped.
  -- - The peer will see a disconnect.
  procedure spw_link_stop(
    signal   VVCT                : inout t_vvc_target_record;
    constant vvc_instance_idx    : in    integer;
    constant msg                 : in    string;
    constant scope               : in    string         := C_VVC_CMD_SCOPE_DEFAULT;
    constant parent_msg_id_panel : in    t_msg_id_panel := C_UNUSED_MSG_ID_PANEL
  );

  ------------------------------------------
  -- spw_set_bit_time
  ------------------------------------------
  -- - Change the TX bit period used in Run (e.g. 50 ns = 20 Mbit/s). Takes effect from
  --   the next character. Startup always uses 100 ns. The peer's rate is not changed.
  procedure spw_set_bit_time(
    signal   VVCT                : inout t_vvc_target_record;
    constant vvc_instance_idx    : in    integer;
    constant bit_time            : in    time;
    constant msg                 : in    string;
    constant scope               : in    string         := C_VVC_CMD_SCOPE_DEFAULT;
    constant parent_msg_id_panel : in    t_msg_id_panel := C_UNUSED_MSG_ID_PANEL
  );


  --==========================================================================================
  -- Link status
  --==========================================================================================

  ------------------------------------------
  -- spw_get_link_status
  ------------------------------------------
  -- - Return the link status of a VVC instance (at most one poll_interval old).
  impure function spw_get_link_status(
    constant vvc_instance_idx : natural
  ) return t_spw_link_status;

  ------------------------------------------
  -- spw_await_link_phase
  ------------------------------------------
  -- - Wait until the link of a VVC instance is in the given phase.
  -- - Raises alert_level if it does not happen within timeout.
  procedure spw_await_link_phase(
    constant vvc_instance_idx : in natural;
    constant phase            : in t_spw_link_phase;
    constant timeout          : in time;
    constant msg              : in string;
    constant alert_level      : in t_alert_level := ERROR;
    constant scope            : in string        := C_TB_SCOPE_DEFAULT
  );


  --==========================================================================================
  -- Transaction info (called by the executors)
  --==========================================================================================
  procedure set_global_vvc_transaction_info(
    signal   vvc_transaction_info_trigger : inout std_logic;
    variable vvc_transaction_info_group   : inout t_transaction_group;
    constant vvc_cmd                      : in    t_vvc_cmd_record;
    constant packet                       : in    t_spw_packet;
    constant transaction_status           : in    t_transaction_status;
    constant scope                        : in    string := C_VVC_CMD_SCOPE_DEFAULT
  );

  procedure reset_vvc_transaction_info(
    variable vvc_transaction_info_group : inout t_transaction_group;
    constant vvc_cmd                    : in    t_vvc_cmd_record
  );

end package vvc_methods_pkg;


package body vvc_methods_pkg is

  -- Common part of every command: check the packet size and timeout, fill in the
  -- command record and hand it to the VVC.
  procedure send_spw_command(
    signal   VVCT                : inout t_vvc_target_record;
    constant vvc_instance_idx    : in    integer;
    constant channel             : in    t_channel;
    constant operation           : in    t_operation;
    constant proc_call           : in    string;
    constant msg                 : in    string;
    constant packet              : in    t_spw_packet;
    constant timeout             : in    time;
    constant alert_level         : in    t_alert_level;
    constant data_routing        : in    t_data_routing;
    constant scope               : in    string;
    constant parent_msg_id_panel : in    t_msg_id_panel
  ) is
    variable v_msg_id_panel : t_msg_id_panel := shared_msg_id_panel;
  begin
    if timeout <= 0 ns then
      alert(TB_ERROR, proc_call & ": timeout must be positive." & add_msg_delimiter(msg), scope);
      return;
    end if;
    set_general_target_and_command_fields(VVCT, vvc_instance_idx, channel, proc_call, msg, QUEUED, operation);
    shared_vvc_cmd.packet              := packet;
    shared_vvc_cmd.timeout             := timeout;
    shared_vvc_cmd.alert_level         := alert_level;
    shared_vvc_cmd.data_routing        := data_routing;
    shared_vvc_cmd.parent_msg_id_panel := parent_msg_id_panel;
    if parent_msg_id_panel /= C_UNUSED_MSG_ID_PANEL then
      v_msg_id_panel := parent_msg_id_panel;
    end if;
    send_command_to_vvc(VVCT, std.env.resolution_limit, scope, v_msg_id_panel);
  end procedure;

  function fits(data : t_spw_data_array) return boolean is
  begin
    return data'length <= C_SPW_VVC_MAX_PACKET_LENGTH;
  end function;

  procedure spw_transmit(
    signal   VVCT                : inout t_vvc_target_record;
    constant vvc_instance_idx    : in    integer;
    constant data                : in    t_spw_data_array;
    constant msg                 : in    string;
    constant termination         : in    t_spw_packet_termination := SPW_EOP;
    constant timeout             : in    time                     := 1 ms;
    constant scope               : in    string                   := C_VVC_CMD_SCOPE_DEFAULT;
    constant parent_msg_id_panel : in    t_msg_id_panel           := C_UNUSED_MSG_ID_PANEL
  ) is
    constant C_PROC_CALL : string := "spw_transmit(" & to_string(VVCT, vvc_instance_idx, TX) & ", " &
                                     to_string(data'length) & " bytes + " &
                                     to_upper(t_spw_packet_termination'image(termination))(5 to 7) & ")";
  begin
    if not fits(data) then
      alert(TB_ERROR, C_PROC_CALL & ": at most " & to_string(C_SPW_VVC_MAX_PACKET_LENGTH) & " bytes." & add_msg_delimiter(msg), scope);
      return;
    end if;
    send_spw_command(VVCT, vvc_instance_idx, TX, TRANSMIT, C_PROC_CALL, msg, to_spw_packet(data, termination),
                     timeout, ERROR, NA, scope, parent_msg_id_panel);
  end procedure;

  procedure spw_receive(
    signal   VVCT                : inout t_vvc_target_record;
    constant vvc_instance_idx    : in    integer;
    constant data_routing        : in    t_data_routing;
    constant msg                 : in    string;
    constant timeout             : in    time           := 1 ms;
    constant alert_level         : in    t_alert_level  := ERROR;
    constant scope               : in    string         := C_VVC_CMD_SCOPE_DEFAULT;
    constant parent_msg_id_panel : in    t_msg_id_panel := C_UNUSED_MSG_ID_PANEL
  ) is
    constant C_PROC_CALL : string := "spw_receive(" & to_string(VVCT, vvc_instance_idx, RX) & ", " &
                                     to_upper(to_string(data_routing)) & ")";
  begin
    send_spw_command(VVCT, vvc_instance_idx, RX, RECEIVE, C_PROC_CALL, msg, C_SPW_PACKET_DEFAULT,
                     timeout, alert_level, data_routing, scope, parent_msg_id_panel);
  end procedure;

  procedure spw_receive(
    signal   VVCT                : inout t_vvc_target_record;
    constant vvc_instance_idx    : in    integer;
    constant msg                 : in    string;
    constant timeout             : in    time           := 1 ms;
    constant alert_level         : in    t_alert_level  := ERROR;
    constant scope               : in    string         := C_VVC_CMD_SCOPE_DEFAULT;
    constant parent_msg_id_panel : in    t_msg_id_panel := C_UNUSED_MSG_ID_PANEL
  ) is
  begin
    spw_receive(VVCT, vvc_instance_idx, NA, msg, timeout, alert_level, scope, parent_msg_id_panel);
  end procedure;

  procedure spw_expect(
    signal   VVCT                : inout t_vvc_target_record;
    constant vvc_instance_idx    : in    integer;
    constant data                : in    t_spw_data_array;
    constant msg                 : in    string;
    constant termination         : in    t_spw_packet_termination := SPW_EOP;
    constant timeout             : in    time                     := 1 ms;
    constant alert_level         : in    t_alert_level            := ERROR;
    constant scope               : in    string                   := C_VVC_CMD_SCOPE_DEFAULT;
    constant parent_msg_id_panel : in    t_msg_id_panel           := C_UNUSED_MSG_ID_PANEL
  ) is
    constant C_PROC_CALL : string := "spw_expect(" & to_string(VVCT, vvc_instance_idx, RX) & ", " &
                                     to_string(data'length) & " bytes + " &
                                     to_upper(t_spw_packet_termination'image(termination))(5 to 7) & ")";
  begin
    if not fits(data) then
      alert(TB_ERROR, C_PROC_CALL & ": at most " & to_string(C_SPW_VVC_MAX_PACKET_LENGTH) & " bytes." & add_msg_delimiter(msg), scope);
      return;
    end if;
    send_spw_command(VVCT, vvc_instance_idx, RX, EXPECT, C_PROC_CALL, msg, to_spw_packet(data, termination),
                     timeout, alert_level, NA, scope, parent_msg_id_panel);
  end procedure;


  procedure send_link_command(
    signal   VVCT                : inout t_vvc_target_record;
    constant vvc_instance_idx    : in    integer;
    constant operation           : in    t_operation;
    constant proc_call           : in    string;
    constant msg                 : in    string;
    constant bit_time            : in    time;
    constant scope               : in    string;
    constant parent_msg_id_panel : in    t_msg_id_panel
  ) is
    variable v_msg_id_panel : t_msg_id_panel := shared_msg_id_panel;
  begin
    set_general_target_and_command_fields(VVCT, vvc_instance_idx, TX, proc_call, msg, QUEUED, operation);
    shared_vvc_cmd.bit_time            := bit_time;
    shared_vvc_cmd.parent_msg_id_panel := parent_msg_id_panel;
    if parent_msg_id_panel /= C_UNUSED_MSG_ID_PANEL then
      v_msg_id_panel := parent_msg_id_panel;
    end if;
    send_command_to_vvc(VVCT, std.env.resolution_limit, scope, v_msg_id_panel);
  end procedure;

  procedure spw_link_start(
    signal   VVCT                : inout t_vvc_target_record;
    constant vvc_instance_idx    : in    integer;
    constant msg                 : in    string;
    constant scope               : in    string         := C_VVC_CMD_SCOPE_DEFAULT;
    constant parent_msg_id_panel : in    t_msg_id_panel := C_UNUSED_MSG_ID_PANEL
  ) is
    constant C_PROC_CALL : string := "spw_link_start(" & to_string(VVCT, vvc_instance_idx, TX) & ")";
  begin
    send_link_command(VVCT, vvc_instance_idx, LINK_START, C_PROC_CALL, msg, 0 ns, scope, parent_msg_id_panel);
  end procedure;

  procedure spw_link_stop(
    signal   VVCT                : inout t_vvc_target_record;
    constant vvc_instance_idx    : in    integer;
    constant msg                 : in    string;
    constant scope               : in    string         := C_VVC_CMD_SCOPE_DEFAULT;
    constant parent_msg_id_panel : in    t_msg_id_panel := C_UNUSED_MSG_ID_PANEL
  ) is
    constant C_PROC_CALL : string := "spw_link_stop(" & to_string(VVCT, vvc_instance_idx, TX) & ")";
  begin
    send_link_command(VVCT, vvc_instance_idx, LINK_STOP, C_PROC_CALL, msg, 0 ns, scope, parent_msg_id_panel);
  end procedure;

  procedure spw_set_bit_time(
    signal   VVCT                : inout t_vvc_target_record;
    constant vvc_instance_idx    : in    integer;
    constant bit_time            : in    time;
    constant msg                 : in    string;
    constant scope               : in    string         := C_VVC_CMD_SCOPE_DEFAULT;
    constant parent_msg_id_panel : in    t_msg_id_panel := C_UNUSED_MSG_ID_PANEL
  ) is
    constant C_PROC_CALL : string := "spw_set_bit_time(" & to_string(VVCT, vvc_instance_idx, TX) & ", " &
                                     to_string(bit_time, ns) & ")";
  begin
    if bit_time <= 0 ns then
      alert(TB_ERROR, C_PROC_CALL & ": bit time must be positive." & add_msg_delimiter(msg), scope);
      return;
    end if;
    send_link_command(VVCT, vvc_instance_idx, SET_BIT_TIME, C_PROC_CALL, msg, bit_time, scope, parent_msg_id_panel);
  end procedure;


  --==========================================================================================
  -- Link status
  --==========================================================================================
  impure function spw_get_link_status(
    constant vvc_instance_idx : natural
  ) return t_spw_link_status is
  begin
    return shared_spw_link_status(vvc_instance_idx);
  end function;

  procedure spw_await_link_phase(
    constant vvc_instance_idx : in natural;
    constant phase            : in t_spw_link_phase;
    constant timeout          : in time;
    constant msg              : in string;
    constant alert_level      : in t_alert_level := ERROR;
    constant scope            : in string        := C_TB_SCOPE_DEFAULT
  ) is
    constant C_POLL     : time   := 10 ns;
    constant C_START    : time   := now;
    constant C_PROC_TXT : string := "spw_await_link_phase(" & to_string(vvc_instance_idx) & ", " &
                                    to_upper(t_spw_link_phase'image(phase)) & ")";
  begin
    while shared_spw_link_status(vvc_instance_idx).phase /= phase loop
      if now - C_START >= timeout then
        alert(alert_level, C_PROC_TXT & " => Failed. Still " &
              to_upper(t_spw_link_phase'image(shared_spw_link_status(vvc_instance_idx).phase)) &
              " after " & to_string(timeout, us) & "." & add_msg_delimiter(msg), scope);
        return;
      end if;
      wait for C_POLL;
    end loop;
    log(ID_POS_ACK, C_PROC_TXT & " => OK after " & to_string(now - C_START, ns) & "." & add_msg_delimiter(msg), scope);
  end procedure;


  --==========================================================================================
  -- Transaction info
  --==========================================================================================
  procedure set_global_vvc_transaction_info(
    signal   vvc_transaction_info_trigger : inout std_logic;
    variable vvc_transaction_info_group   : inout t_transaction_group;
    constant vvc_cmd                      : in    t_vvc_cmd_record;
    constant packet                       : in    t_spw_packet;
    constant transaction_status           : in    t_transaction_status;
    constant scope                        : in    string := C_VVC_CMD_SCOPE_DEFAULT
  ) is
  begin
    vvc_transaction_info_group.bt.operation          := vvc_cmd.operation;
    vvc_transaction_info_group.bt.packet             := packet;
    vvc_transaction_info_group.bt.vvc_meta.msg       := vvc_cmd.msg;
    vvc_transaction_info_group.bt.vvc_meta.cmd_idx   := vvc_cmd.cmd_idx;
    vvc_transaction_info_group.bt.transaction_status := transaction_status;
    gen_pulse(vvc_transaction_info_trigger, 0 ns, "pulsing global vvc transaction info trigger", scope, ID_NEVER);
    wait for 0 ns;
  end procedure;

  procedure reset_vvc_transaction_info(
    variable vvc_transaction_info_group : inout t_transaction_group;
    constant vvc_cmd                    : in    t_vvc_cmd_record
  ) is
  begin
    vvc_transaction_info_group.bt := C_BASE_TRANSACTION_SET_DEFAULT;
    -- Lets last_cmd_idx_executed update before the executor reports itself idle,
    -- so fetch_result right after await_completion finds the result.
    wait for 0 ns;
  end procedure;

end package body vvc_methods_pkg;
