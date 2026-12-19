--==========================================================================================
-- Description: SpaceWire VVC: one link endpoint with a TX and an RX channel.
--
--   Instantiate this entity in the test harness. It contains
--     - the link object (one per instance, shared through spw_link_instance_pkg),
--     - the background processes that drive and read the wires,
--     - the TX and RX leaf VVCs that execute sequencer commands.
--   The link starts at time 0 with GC_SPW_LINK_CONFIG and keeps itself alive (NULLs,
--   FCTs, reconnect after errors) independently of the commands. Its status is copied
--   to shared_spw_link_status(GC_INSTANCE_IDX) for the sequencer, and to the signal
--   link_phase for the waveform viewer.
--==========================================================================================

library ieee;
use ieee.std_logic_1164.all;

library uvvm_util;
context uvvm_util.uvvm_util_context;

use work.spw_link_pkg.all;
use work.vvc_methods_pkg.shared_spw_link_status;

entity spw_vvc is
  generic (
    GC_INSTANCE_IDX                          : natural;
    GC_SPW_LINK_CONFIG                       : t_spw_link_config := C_SPW_LINK_CONFIG_DEFAULT;
    GC_CMD_QUEUE_COUNT_MAX                   : natural           := C_CMD_QUEUE_COUNT_MAX;
    GC_CMD_QUEUE_COUNT_THRESHOLD             : natural           := C_CMD_QUEUE_COUNT_THRESHOLD;
    GC_CMD_QUEUE_COUNT_THRESHOLD_SEVERITY    : t_alert_level     := C_CMD_QUEUE_COUNT_THRESHOLD_SEVERITY;
    GC_RESULT_QUEUE_COUNT_MAX                : natural           := C_RESULT_QUEUE_COUNT_MAX;
    GC_RESULT_QUEUE_COUNT_THRESHOLD          : natural           := C_RESULT_QUEUE_COUNT_THRESHOLD;
    GC_RESULT_QUEUE_COUNT_THRESHOLD_SEVERITY : t_alert_level     := C_RESULT_QUEUE_COUNT_THRESHOLD_SEVERITY
  );
  port (
    data_in    : in  std_logic;  -- From the peer's Dout
    strobe_in  : in  std_logic;  -- From the peer's Sout
    data_out   : out std_logic;  -- To the peer's Din
    strobe_out : out std_logic   -- To the peer's Sin
  );
end entity spw_vvc;

architecture struct of spw_vvc is

  package link_instance is new work.spw_link_instance_pkg
    generic map (GC_INSTANCE_IDX => GC_INSTANCE_IDX);
  use link_instance.link;

  signal tx_data    : std_logic := '0';
  signal tx_strobe  : std_logic := '0';
  signal link_phase : t_spw_link_phase := SPW_LINK_DISABLED;  -- For the waveform viewer

begin

  data_out   <= tx_data;
  strobe_out <= tx_strobe;

  --==========================================================================================
  -- Link processes: run for the whole simulation
  --==========================================================================================
  p_link_tx : process
  begin
    link.start(GC_SPW_LINK_CONFIG);
    spw_link_tx(link, tx_data, tx_strobe);
    wait;
  end process;

  p_link_rx : process
  begin
    spw_link_rx(link, data_in, strobe_in);
    wait;
  end process;

  -- Publish the link status for spw_get_link_status / spw_await_link_phase
  p_link_status : process
  begin
    loop
      shared_spw_link_status(GC_INSTANCE_IDX) := link.status;
      link_phase <= link.status.phase;
      wait for link.get_config.poll_interval;
    end loop;
  end process;

  --==========================================================================================
  -- Leaf VVCs
  --==========================================================================================
  i1_spw_tx : entity work.spw_tx_vvc
    generic map (
      link_instance                            => link_instance,
      GC_INSTANCE_IDX                          => GC_INSTANCE_IDX,
      GC_SPW_LINK_CONFIG                       => GC_SPW_LINK_CONFIG,
      GC_CMD_QUEUE_COUNT_MAX                   => GC_CMD_QUEUE_COUNT_MAX,
      GC_CMD_QUEUE_COUNT_THRESHOLD             => GC_CMD_QUEUE_COUNT_THRESHOLD,
      GC_CMD_QUEUE_COUNT_THRESHOLD_SEVERITY    => GC_CMD_QUEUE_COUNT_THRESHOLD_SEVERITY,
      GC_RESULT_QUEUE_COUNT_MAX                => GC_RESULT_QUEUE_COUNT_MAX,
      GC_RESULT_QUEUE_COUNT_THRESHOLD          => GC_RESULT_QUEUE_COUNT_THRESHOLD,
      GC_RESULT_QUEUE_COUNT_THRESHOLD_SEVERITY => GC_RESULT_QUEUE_COUNT_THRESHOLD_SEVERITY
    );

  i1_spw_rx : entity work.spw_rx_vvc
    generic map (
      link_instance                            => link_instance,
      GC_INSTANCE_IDX                          => GC_INSTANCE_IDX,
      GC_SPW_LINK_CONFIG                       => GC_SPW_LINK_CONFIG,
      GC_CMD_QUEUE_COUNT_MAX                   => GC_CMD_QUEUE_COUNT_MAX,
      GC_CMD_QUEUE_COUNT_THRESHOLD             => GC_CMD_QUEUE_COUNT_THRESHOLD,
      GC_CMD_QUEUE_COUNT_THRESHOLD_SEVERITY    => GC_CMD_QUEUE_COUNT_THRESHOLD_SEVERITY,
      GC_RESULT_QUEUE_COUNT_MAX                => GC_RESULT_QUEUE_COUNT_MAX,
      GC_RESULT_QUEUE_COUNT_THRESHOLD          => GC_RESULT_QUEUE_COUNT_THRESHOLD,
      GC_RESULT_QUEUE_COUNT_THRESHOLD_SEVERITY => GC_RESULT_QUEUE_COUNT_THRESHOLD_SEVERITY
    );

end architecture struct;
