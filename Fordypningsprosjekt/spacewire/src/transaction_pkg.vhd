--==========================================================================================
-- Description: SpaceWire VVC operations, packet type and transaction info.
--==========================================================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library uvvm_util;
context uvvm_util.uvvm_util_context;

use work.spw_bfm_pkg.all;
use work.spw_link_pkg.all;

package transaction_pkg is

  --==========================================================================================
  -- Operations
  --==========================================================================================
  type t_operation is (
    -- UVVM common
    NO_OPERATION,
    AWAIT_COMPLETION,
    AWAIT_ANY_COMPLETION,
    ENABLE_LOG_MSG,
    DISABLE_LOG_MSG,
    FLUSH_COMMAND_QUEUE,
    FETCH_RESULT,
    INSERT_DELAY,
    TERMINATE_CURRENT_COMMAND,
    -- SpaceWire packets
    TRANSMIT,
    RECEIVE,
    EXPECT,
    -- SpaceWire link control (TX channel)
    LINK_START,
    LINK_STOP,
    SET_BIT_TIME
  );

  constant C_VVC_CMD_STRING_MAX_LENGTH : natural := 300;
  constant C_VVC_MAX_INSTANCE_NUM      : natural := C_MAX_VVC_INSTANCE_NUM;

  --==========================================================================================
  -- Packet: the unit the VVC sends, receives, expects and puts in the scoreboard
  --==========================================================================================
  -- The longest packet a command or result can hold (the link's TX queue also needs room
  -- for the terminator).
  constant C_SPW_VVC_MAX_PACKET_LENGTH : positive := C_SPW_TX_CAPACITY - 1;

  type t_spw_packet is record
    data        : t_spw_data_array(0 to C_SPW_VVC_MAX_PACKET_LENGTH - 1);
    length      : natural range 0 to C_SPW_VVC_MAX_PACKET_LENGTH;
    termination : t_spw_packet_termination;
  end record;
  constant C_SPW_PACKET_DEFAULT : t_spw_packet := (
    data        => (others => x"00"),
    length      => 0,
    termination => SPW_EOP
  );

  -- Build a packet from a data array of any range (at most C_SPW_VVC_MAX_PACKET_LENGTH bytes).
  function to_spw_packet(
    constant data        : t_spw_data_array;
    constant termination : t_spw_packet_termination := SPW_EOP
  ) return t_spw_packet;

  -- Same length, terminator and data bytes ('-' in an expected byte matches anything).
  function packet_match(
    constant received : t_spw_packet;
    constant expected : t_spw_packet
  ) return boolean;

  -- "<n> bytes + EOP: 12 34 56 ..." (data shortened after 16 bytes)
  function to_string(constant packet : t_spw_packet) return string;

  --==========================================================================================
  -- Transaction info (for waveform viewing and monitors/HVVCs)
  --==========================================================================================
  type t_vvc_meta is record
    msg     : string(1 to C_VVC_CMD_STRING_MAX_LENGTH);
    cmd_idx : integer;
  end record;
  constant C_VVC_META_DEFAULT : t_vvc_meta := (
    msg     => (others => ' '),
    cmd_idx => -1
  );

  type t_base_transaction is record
    operation          : t_operation;
    packet             : t_spw_packet;
    vvc_meta           : t_vvc_meta;
    transaction_status : t_transaction_status;
  end record;
  constant C_BASE_TRANSACTION_SET_DEFAULT : t_base_transaction := (
    operation          => NO_OPERATION,
    packet             => C_SPW_PACKET_DEFAULT,
    vvc_meta           => C_VVC_META_DEFAULT,
    transaction_status => INACTIVE
  );

  type t_transaction_group is record
    bt : t_base_transaction;
  end record;
  constant C_TRANSACTION_GROUP_DEFAULT : t_transaction_group := (
    bt => C_BASE_TRANSACTION_SET_DEFAULT
  );

  subtype t_sub_channel is t_channel range RX to TX;

  type t_spw_transaction_trigger_array is array (t_sub_channel range <>, natural range <>) of std_logic;
  signal global_spw_vvc_transaction_trigger : t_spw_transaction_trigger_array(t_sub_channel'left to t_sub_channel'right, 0 to C_VVC_MAX_INSTANCE_NUM - 1) := (others => (others => '0'));

  type t_spw_transaction_group_array is array (t_sub_channel range <>, natural range <>) of t_transaction_group;
  shared variable shared_spw_vvc_transaction_info : t_spw_transaction_group_array(t_sub_channel'left to t_sub_channel'right, 0 to C_VVC_MAX_INSTANCE_NUM - 1) := (others => (others => C_TRANSACTION_GROUP_DEFAULT));

end package transaction_pkg;


package body transaction_pkg is

  function to_spw_packet(
    constant data        : t_spw_data_array;
    constant termination : t_spw_packet_termination := SPW_EOP
  ) return t_spw_packet is
    variable v_packet : t_spw_packet := C_SPW_PACKET_DEFAULT;
  begin
    if data'length > C_SPW_VVC_MAX_PACKET_LENGTH then
      alert(TB_ERROR, "to_spw_packet: more than " & to_string(C_SPW_VVC_MAX_PACKET_LENGTH) & " bytes");
      return v_packet;
    end if;
    for i in 0 to data'length - 1 loop
      if data'ascending then
        v_packet.data(i) := data(data'left + i);
      else
        v_packet.data(i) := data(data'left - i);
      end if;
    end loop;
    v_packet.length      := data'length;
    v_packet.termination := termination;
    return v_packet;
  end function;

  function packet_match(
    constant received : t_spw_packet;
    constant expected : t_spw_packet
  ) return boolean is
  begin
    if received.length /= expected.length or received.termination /= expected.termination then
      return false;
    end if;
    for i in 0 to expected.length - 1 loop
      if not std_match(received.data(i), expected.data(i)) then
        return false;
      end if;
    end loop;
    return true;
  end function;

  function to_string(constant packet : t_spw_packet) return string is
    constant C_SHOWN   : natural := minimum(packet.length, 16);
    constant C_HEADER  : string  := to_string(packet.length) & " bytes + " &
                                    to_upper(t_spw_packet_termination'image(packet.termination))(5 to 7);  -- "EOP"/"EEP"
    variable v_bytes   : string(1 to 3 * C_SHOWN + 4);  -- " xx" per byte, then " ..."
    variable v_length  : natural := 0;
  begin
    for i in 0 to C_SHOWN - 1 loop
      v_bytes(v_length + 1 to v_length + 3) := ' ' & to_hstring(packet.data(i));
      v_length := v_length + 3;
    end loop;
    if packet.length > C_SHOWN then
      v_bytes(v_length + 1 to v_length + 4) := " ...";
      v_length := v_length + 4;
    end if;
    if v_length = 0 then
      return C_HEADER;
    end if;
    return C_HEADER & ":" & v_bytes(1 to v_length);
  end function;

end package body transaction_pkg;
