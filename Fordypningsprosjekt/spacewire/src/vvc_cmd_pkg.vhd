--==========================================================================================
-- Description: SpaceWire VVC command record, result type and shared command variables.
--==========================================================================================

library ieee;
use ieee.std_logic_1164.all;

library uvvm_util;
context uvvm_util.uvvm_util_context;

library uvvm_vvc_framework;
use uvvm_vvc_framework.ti_vvc_framework_support_pkg.all;

use work.transaction_pkg.all;

package vvc_cmd_pkg is

  alias t_operation is work.transaction_pkg.t_operation;

  --==========================================================================================
  -- Command record: what the sequencer sends to the VVC
  --==========================================================================================
  type t_vvc_cmd_record is record
    -- SpaceWire specific
    packet              : t_spw_packet;   -- TRANSMIT: packet to send. EXPECT: expected packet.
    timeout             : time;           -- TRANSMIT/RECEIVE/EXPECT: max time for the whole packet
    alert_level         : t_alert_level;  -- RECEIVE/EXPECT: alert level on failure
    data_routing        : t_data_routing; -- RECEIVE: NA (store result) or TO_SB (check in scoreboard)
    bit_time            : time;           -- SET_BIT_TIME: new Run bit period
    -- UVVM common
    operation           : t_operation;
    proc_call           : string(1 to C_VVC_CMD_STRING_MAX_LENGTH);
    msg                 : string(1 to C_VVC_CMD_STRING_MAX_LENGTH);
    cmd_idx             : natural;
    command_type        : t_immediate_or_queued;
    msg_id              : t_msg_id;
    gen_integer_array   : t_integer_array(0 to 1);
    gen_boolean         : boolean;
    delay               : time;
    quietness           : t_quietness;
    parent_msg_id_panel : t_msg_id_panel;
  end record;

  constant C_VVC_CMD_DEFAULT : t_vvc_cmd_record := (
    packet              => C_SPW_PACKET_DEFAULT,
    timeout             => 1 ms,
    alert_level         => ERROR,
    data_routing        => NA,
    bit_time            => 0 ns,
    operation           => NO_OPERATION,
    proc_call           => (others => NUL),
    msg                 => (others => NUL),
    cmd_idx             => 0,
    command_type        => NO_COMMAND_TYPE,
    msg_id              => NO_ID,
    gen_integer_array   => (others => -1),
    gen_boolean         => false,
    delay               => 0 ns,
    quietness           => NON_QUIET,
    parent_msg_id_panel => C_UNUSED_MSG_ID_PANEL
  );

  shared variable shared_vvc_cmd : t_vvc_cmd_record := C_VVC_CMD_DEFAULT;

  --==========================================================================================
  -- Result of spw_receive, read with fetch_result()
  --==========================================================================================
  type t_vvc_result is record
    packet  : t_spw_packet;  -- Received bytes (those that fit) and terminator
    success : boolean;       -- false on timeout, link error or a packet that did not fit
  end record;

  type t_vvc_result_queue_element is record
    cmd_idx : natural;
    result  : t_vvc_result;
  end record;

  type t_vvc_response is record
    fetch_is_accepted  : boolean;
    transaction_result : t_transaction_result;
    result             : t_vvc_result;
  end record;

  shared variable shared_vvc_response : t_vvc_response;

  type t_last_received_cmd_idx is array (t_channel range <>, natural range <>) of integer;
  shared variable shared_vvc_last_received_cmd_idx : t_last_received_cmd_idx(t_channel'left to t_channel'right, 0 to C_VVC_MAX_INSTANCE_NUM - 1) := (others => (others => -1));

  function to_string(result : t_vvc_result) return string;

end package vvc_cmd_pkg;


package body vvc_cmd_pkg is

  function to_string(result : t_vvc_result) return string is
  begin
    if result.success then
      return to_string(result.packet);
    end if;
    return "FAILED after " & to_string(result.packet.length) & " bytes";
  end function;

end package body vvc_cmd_pkg;
