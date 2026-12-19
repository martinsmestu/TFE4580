--==========================================================================================
-- Description: SpaceWire RX leaf VVC. Executes spw_receive and spw_expect by taking the
--   next packet from the shared link's receive buffer. The wires are read by the
--   spw_link_rx process in spw_vvc, not by this entity.
--==========================================================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library uvvm_util;
context uvvm_util.uvvm_util_context;

library uvvm_vvc_framework;
use uvvm_vvc_framework.ti_vvc_framework_support_pkg.all;

use work.spw_bfm_pkg.all;
use work.spw_link_pkg.all;
use work.transaction_pkg.all;
use work.vvc_methods_pkg.all;
use work.vvc_cmd_pkg.all;
use work.td_target_support_pkg.all;
use work.td_vvc_entity_support_pkg.all;
use work.td_cmd_queue_pkg.all;
use work.td_result_queue_pkg.all;

library bitvis_vip_scoreboard;
use bitvis_vip_scoreboard.generic_sb_support_pkg.C_SB_CONFIG_DEFAULT;

entity spw_rx_vvc is
  generic (
    package link_instance is new work.spw_link_instance_pkg generic map (<>);
    GC_INSTANCE_IDX                          : natural;
    GC_SPW_LINK_CONFIG                       : t_spw_link_config;
    GC_CMD_QUEUE_COUNT_MAX                   : natural       := C_CMD_QUEUE_COUNT_MAX;
    GC_CMD_QUEUE_COUNT_THRESHOLD             : natural       := C_CMD_QUEUE_COUNT_THRESHOLD;
    GC_CMD_QUEUE_COUNT_THRESHOLD_SEVERITY    : t_alert_level := C_CMD_QUEUE_COUNT_THRESHOLD_SEVERITY;
    GC_RESULT_QUEUE_COUNT_MAX                : natural       := C_RESULT_QUEUE_COUNT_MAX;
    GC_RESULT_QUEUE_COUNT_THRESHOLD          : natural       := C_RESULT_QUEUE_COUNT_THRESHOLD;
    GC_RESULT_QUEUE_COUNT_THRESHOLD_SEVERITY : t_alert_level := C_RESULT_QUEUE_COUNT_THRESHOLD_SEVERITY
  );
end entity spw_rx_vvc;

architecture behave of spw_rx_vvc is

  use link_instance.link;

  constant C_CHANNEL    : t_channel    := RX;
  constant C_SCOPE      : string       := get_scope_for_log(C_VVC_NAME, GC_INSTANCE_IDX, C_CHANNEL);
  constant C_VVC_LABELS : t_vvc_labels := assign_vvc_labels(C_SCOPE, C_VVC_NAME, GC_INSTANCE_IDX, C_CHANNEL);

  signal executor_is_busy                   : boolean := false;
  signal queue_is_increasing                : boolean := false;
  signal last_cmd_idx_executed              : natural := 0;
  signal terminate_current_cmd              : t_flag_record;
  signal entry_num_in_vvc_activity_register : integer;

  shared variable command_queue : work.td_cmd_queue_pkg.t_generic_queue;
  shared variable result_queue  : work.td_result_queue_pkg.t_generic_queue;

  alias vvc_config                   : t_vvc_config        is shared_spw_vvc_config(C_CHANNEL, GC_INSTANCE_IDX);
  alias vvc_status                   : t_vvc_status        is shared_spw_vvc_status(C_CHANNEL, GC_INSTANCE_IDX);
  alias vvc_transaction_info_trigger : std_logic           is global_spw_vvc_transaction_trigger(C_CHANNEL, GC_INSTANCE_IDX);
  alias vvc_transaction_info         : t_transaction_group is shared_spw_vvc_transaction_info(C_CHANNEL, GC_INSTANCE_IDX);

begin

  --==========================================================================================
  -- Constructor
  --==========================================================================================
  work.td_vvc_entity_support_pkg.vvc_constructor(C_SCOPE, GC_INSTANCE_IDX, vvc_config, command_queue, result_queue, GC_SPW_LINK_CONFIG,
                                                 GC_CMD_QUEUE_COUNT_MAX, GC_CMD_QUEUE_COUNT_THRESHOLD, GC_CMD_QUEUE_COUNT_THRESHOLD_SEVERITY,
                                                 GC_RESULT_QUEUE_COUNT_MAX, GC_RESULT_QUEUE_COUNT_THRESHOLD, GC_RESULT_QUEUE_COUNT_THRESHOLD_SEVERITY,
                                                 C_VVC_MAX_INSTANCE_NUM);

  --==========================================================================================
  -- Command interpreter: receive commands from the sequencer; queue or run them at once
  --==========================================================================================
  p_cmd_interpreter : process
    variable v_cmd_has_been_acked : boolean;
    variable v_local_vvc_cmd      : t_vvc_cmd_record := C_VVC_CMD_DEFAULT;
    variable v_msg_id_panel       : t_msg_id_panel;
    variable v_temp_msg_id_panel  : t_msg_id_panel;  -- UVVM: temporary fix for HVVC, remove in v3.0
  begin
    work.td_vvc_entity_support_pkg.initialize_interpreter(terminate_current_cmd, global_awaiting_completion);
    shared_vvc_last_received_cmd_idx(C_CHANNEL, GC_INSTANCE_IDX) := 0;
    entry_num_in_vvc_activity_register <= shared_vvc_activity_register.priv_register_vvc(name     => C_VVC_NAME,
                                                                                         channel  => C_CHANNEL,
                                                                                         instance => GC_INSTANCE_IDX);
    v_msg_id_panel := vvc_config.msg_id_panel;

    loop
      work.td_vvc_entity_support_pkg.await_cmd_from_sequencer(C_VVC_LABELS, vvc_config, THIS_VVCT, VVC_BROADCAST, global_vvc_busy, global_vvc_ack, v_local_vvc_cmd);
      v_cmd_has_been_acked := false;
      shared_vvc_last_received_cmd_idx(C_CHANNEL, GC_INSTANCE_IDX) := v_local_vvc_cmd.cmd_idx;
      v_msg_id_panel := get_msg_id_panel(v_local_vvc_cmd, vvc_config);

      if v_local_vvc_cmd.command_type = QUEUED then
        work.td_vvc_entity_support_pkg.put_command_on_queue(v_local_vvc_cmd, command_queue, vvc_status, queue_is_increasing);

      elsif v_local_vvc_cmd.command_type = IMMEDIATE then
        if v_local_vvc_cmd.operation /= DISABLE_LOG_MSG and v_local_vvc_cmd.operation /= ENABLE_LOG_MSG then
          v_temp_msg_id_panel     := vvc_config.msg_id_panel;
          vvc_config.msg_id_panel := v_msg_id_panel;
        end if;

        case v_local_vvc_cmd.operation is
          when DISABLE_LOG_MSG =>
            uvvm_util.methods_pkg.disable_log_msg(v_local_vvc_cmd.msg_id, vvc_config.msg_id_panel, to_string(v_local_vvc_cmd.msg) & format_command_idx(v_local_vvc_cmd), C_SCOPE, v_local_vvc_cmd.quietness);
          when ENABLE_LOG_MSG =>
            uvvm_util.methods_pkg.enable_log_msg(v_local_vvc_cmd.msg_id, vvc_config.msg_id_panel, to_string(v_local_vvc_cmd.msg) & format_command_idx(v_local_vvc_cmd), C_SCOPE, v_local_vvc_cmd.quietness);
          when FLUSH_COMMAND_QUEUE =>
            work.td_vvc_entity_support_pkg.interpreter_flush_command_queue(v_local_vvc_cmd, command_queue, vvc_config, vvc_status, C_VVC_LABELS);
          when TERMINATE_CURRENT_COMMAND =>
            work.td_vvc_entity_support_pkg.interpreter_terminate_current_command(v_local_vvc_cmd, vvc_config, C_VVC_LABELS, terminate_current_cmd, executor_is_busy);
          when FETCH_RESULT =>
            work.td_vvc_entity_support_pkg.interpreter_fetch_result(result_queue, entry_num_in_vvc_activity_register, v_local_vvc_cmd, vvc_config, C_VVC_LABELS, shared_vvc_response);
          when others =>
            tb_error("Unsupported command received for IMMEDIATE execution: '" & to_string(v_local_vvc_cmd.operation) & "'", C_SCOPE);
        end case;

        if v_local_vvc_cmd.operation /= DISABLE_LOG_MSG and v_local_vvc_cmd.operation /= ENABLE_LOG_MSG then
          vvc_config.msg_id_panel := v_temp_msg_id_panel;
        end if;
      else
        tb_error("command_type is not IMMEDIATE or QUEUED", C_SCOPE);
      end if;

      if not v_cmd_has_been_acked then
        work.td_target_support_pkg.acknowledge_cmd(global_vvc_ack, v_local_vvc_cmd.cmd_idx);
      end if;
    end loop;
  end process p_cmd_interpreter;

  --==========================================================================================
  -- Command executor: run queued commands one at a time
  --==========================================================================================
  p_cmd_executor : process
    constant C_EXECUTOR_ID : natural := 0;
    variable v_cmd                                   : t_vvc_cmd_record;
    variable v_result                                : t_vvc_result;
    variable v_timestamp_start_of_current_bfm_access : time    := 0 ns;
    variable v_timestamp_start_of_last_bfm_access    : time    := 0 ns;
    variable v_timestamp_end_of_last_bfm_access      : time    := 0 ns;
    variable v_command_is_bfm_access                 : boolean := false;
    variable v_prev_command_was_bfm_access           : boolean := false;
    variable v_msg_id_panel                          : t_msg_id_panel;

    -- spw_expect: compare the received packet with the expected one in the command.
    procedure check_packet(
      constant result       : t_vvc_result;
      constant cmd          : t_vvc_cmd_record;
      constant msg_id_panel : t_msg_id_panel
    ) is
      constant C_RECEIVED : t_spw_packet := result.packet;
      constant C_EXPECTED : t_spw_packet := cmd.packet;
    begin
      if not result.success then
        alert(cmd.alert_level, "spw_expect: no complete packet within " & to_string(cmd.timeout, us) &
              " (got " & to_string(C_RECEIVED.length) & " bytes). " & format_msg(cmd), C_SCOPE);
      elsif packet_match(C_RECEIVED, C_EXPECTED) then
        log(ID_BFM, "spw_expect: received " & to_string(C_RECEIVED) & " as expected. " & format_msg(cmd), C_SCOPE, msg_id_panel);
      elsif C_RECEIVED.length /= C_EXPECTED.length or C_RECEIVED.termination /= C_EXPECTED.termination then
        alert(cmd.alert_level, "spw_expect: received " & to_string(C_RECEIVED) & ", expected " &
              to_string(C_EXPECTED) & ". " & format_msg(cmd), C_SCOPE);
      else
        for i in 0 to C_EXPECTED.length - 1 loop
          if not std_match(C_RECEIVED.data(i), C_EXPECTED.data(i)) then
            alert(cmd.alert_level, "spw_expect: byte " & to_string(i) & " was x" & to_hstring(C_RECEIVED.data(i)) &
                  ", expected x" & to_hstring(C_EXPECTED.data(i)) & ". " & format_msg(cmd), C_SCOPE);
            exit;
          end if;
        end loop;
      end if;
    end procedure;
  begin
    work.td_vvc_entity_support_pkg.initialize_executor(terminate_current_cmd);
    v_msg_id_panel := vvc_config.msg_id_panel;
    spw_vvc_sb.set_scope("SPW_VVC_SB");
    spw_vvc_sb.enable(GC_INSTANCE_IDX, "SPW VVC SB enabled");
    spw_vvc_sb.config(GC_INSTANCE_IDX, C_SB_CONFIG_DEFAULT);
    spw_vvc_sb.enable_log_msg(GC_INSTANCE_IDX, ID_DATA);

    loop
      -- 1. Fetch the next command
      update_vvc_activity_register(global_trigger_vvc_activity_register, vvc_status, INACTIVE, entry_num_in_vvc_activity_register, C_EXECUTOR_ID, last_cmd_idx_executed, command_queue.is_empty(VOID), C_SCOPE);
      work.td_vvc_entity_support_pkg.fetch_command_and_prepare_executor(v_cmd, command_queue, vvc_config, vvc_status, queue_is_increasing, executor_is_busy, C_VVC_LABELS);
      update_vvc_activity_register(global_trigger_vvc_activity_register, vvc_status, ACTIVE, entry_num_in_vvc_activity_register, C_EXECUTOR_ID, last_cmd_idx_executed, command_queue.is_empty(VOID), C_SCOPE);
      v_msg_id_panel := get_msg_id_panel(v_cmd, vvc_config);

      v_prev_command_was_bfm_access := v_command_is_bfm_access;
      v_command_is_bfm_access       := v_cmd.operation = RECEIVE or v_cmd.operation = EXPECT;
      work.td_vvc_entity_support_pkg.insert_inter_bfm_delay_if_requested(vvc_config                         => vvc_config,
                                                                         command_is_bfm_access              => v_prev_command_was_bfm_access,
                                                                         timestamp_start_of_last_bfm_access => v_timestamp_start_of_last_bfm_access,
                                                                         timestamp_end_of_last_bfm_access   => v_timestamp_end_of_last_bfm_access,
                                                                         scope                              => C_SCOPE,
                                                                         msg_id_panel                       => v_msg_id_panel);
      if v_command_is_bfm_access then
        v_timestamp_start_of_current_bfm_access := now;
      end if;

      -- 2. Execute it
      case v_cmd.operation is
        when RECEIVE | EXPECT =>
          set_global_vvc_transaction_info(vvc_transaction_info_trigger, vvc_transaction_info, v_cmd, v_cmd.packet, IN_PROGRESS, C_SCOPE);
          v_result := (packet => C_SPW_PACKET_DEFAULT, success => false);
          spw_receive_packet(link, v_result.packet.data, v_result.packet.length, v_result.packet.termination,
                             v_result.success, v_cmd.timeout);

          if v_cmd.operation = EXPECT then
            check_packet(v_result, v_cmd, v_msg_id_panel);
          elsif v_cmd.data_routing = TO_SB then
            if v_result.success then
              spw_vvc_sb.check_received(GC_INSTANCE_IDX, v_result.packet);
            else
              alert(v_cmd.alert_level, "spw_receive: no complete packet within " & to_string(v_cmd.timeout, us) &
                    ". " & format_msg(v_cmd), C_SCOPE);
            end if;
          else
            work.td_vvc_entity_support_pkg.store_result(result_queue => result_queue,
                                                        cmd_idx      => v_cmd.cmd_idx,
                                                        result       => v_result);
            log(ID_BFM, "spw_receive: " & to_string(v_result) & ". " & format_msg(v_cmd), C_SCOPE, v_msg_id_panel);
          end if;
          set_global_vvc_transaction_info(vvc_transaction_info_trigger, vvc_transaction_info, v_cmd, v_result.packet, COMPLETED, C_SCOPE);

        when INSERT_DELAY =>
          log(ID_INSERTED_DELAY, "Running: " & to_string(v_cmd.proc_call) & " " & format_command_idx(v_cmd), C_SCOPE, v_msg_id_panel);
          if v_cmd.gen_integer_array(0) = -1 then
            wait until terminate_current_cmd.is_active = '1' for v_cmd.delay;
          else
            wait until terminate_current_cmd.is_active = '1' for v_cmd.gen_integer_array(0) * vvc_config.bfm_config.run_bit_time;
          end if;

        when others =>
          tb_error("Unsupported local command received for execution: '" & to_string(v_cmd.operation) & "'", C_SCOPE);
      end case;

      -- 3. Bookkeeping
      if v_command_is_bfm_access then
        v_timestamp_end_of_last_bfm_access   := now;
        v_timestamp_start_of_last_bfm_access := v_timestamp_start_of_current_bfm_access;
        if vvc_config.inter_bfm_delay.delay_type = TIME_START2START and
           (now - v_timestamp_start_of_current_bfm_access) > vvc_config.inter_bfm_delay.delay_in_time then
          alert(vvc_config.inter_bfm_delay.inter_bfm_delay_violation_severity, "BFM access exceeded specified start-to-start inter-bfm delay, " &
                to_string(vvc_config.inter_bfm_delay.delay_in_time) & ".", C_SCOPE);
        end if;
      end if;
      if terminate_current_cmd.is_active = '1' then
        log(ID_CMD_EXECUTOR, "Termination request received", C_SCOPE, v_msg_id_panel);
        uvvm_vvc_framework.ti_vvc_framework_support_pkg.reset_flag(terminate_current_cmd);
      end if;
      last_cmd_idx_executed <= v_cmd.cmd_idx;
      reset_vvc_transaction_info(vvc_transaction_info, v_cmd);
    end loop;
  end process p_cmd_executor;

  --==========================================================================================
  -- Command termination handler
  --==========================================================================================
  cmd_terminator : uvvm_vvc_framework.ti_vvc_framework_support_pkg.flag_handler(terminate_current_cmd);

end architecture behave;
