--==========================================================================================
-- Description: Procedures for the application FIFO interface of SpaceWire Light (spwstream).
--   Used by the test sequencer to give packets to the DUT and to check packets the DUT
--   has received. One FIFO entry is a flag and a byte: flag '0' is data, flag '1' with
--   x"00" is EOP and flag '1' with x"01" is EEP.
--==========================================================================================

library ieee;
use ieee.std_logic_1164.all;

library uvvm_util;
context uvvm_util.uvvm_util_context;

library vip_spw;
use vip_spw.spw_bfm_pkg.all;

package spw_dut_fifo_pkg is

  ------------------------------------------
  -- dut_write_packet
  ------------------------------------------
  -- - Write data bytes and the terminator to the DUT transmit FIFO.
  -- - Waits for txrdy before each entry; alerts if the FIFO stays full for timeout.
  procedure dut_write_packet(
    constant data_array  : in  t_spw_data_array;
    constant termination : in  t_spw_packet_termination;
    constant msg         : in  string;
    signal   clk         : in  std_logic;
    signal   txrdy       : in  std_logic;
    signal   txwrite     : out std_logic;
    signal   txflag      : out std_logic;
    signal   txdata      : out std_logic_vector(7 downto 0);
    constant timeout     : in  time;
    constant scope       : in  string
  );

  ------------------------------------------
  -- dut_expect_packet
  ------------------------------------------
  -- - Read one packet from the DUT receive FIFO and compare it with data_array and termination.
  procedure dut_expect_packet(
    constant data_array  : in  t_spw_data_array;
    constant termination : in  t_spw_packet_termination;
    constant msg         : in  string;
    signal   clk         : in  std_logic;
    signal   rxvalid     : in  std_logic;
    signal   rxflag      : in  std_logic;
    signal   rxdata      : in  std_logic_vector(7 downto 0);
    signal   rxread      : out std_logic;
    constant timeout     : in  time;
    constant scope       : in  string
  );

end package spw_dut_fifo_pkg;


package body spw_dut_fifo_pkg is

  function terminator_byte(termination : t_spw_packet_termination) return t_spw_data is
  begin
    if termination = SPW_EEP then
      return x"01";
    end if;
    return x"00";
  end function;

  procedure dut_write_packet(
    constant data_array  : in  t_spw_data_array;
    constant termination : in  t_spw_packet_termination;
    constant msg         : in  string;
    signal   clk         : in  std_logic;
    signal   txrdy       : in  std_logic;
    signal   txwrite     : out std_logic;
    signal   txflag      : out std_logic;
    signal   txdata      : out std_logic_vector(7 downto 0);
    constant timeout     : in  time;
    constant scope       : in  string
  ) is
    procedure write_entry(constant flag : std_logic; constant value : t_spw_data) is
    begin
      wait until falling_edge(clk);
      txflag  <= flag;
      txdata  <= value;
      txwrite <= '1';
      wait until rising_edge(clk) and txrdy = '1' for timeout;
      if not (rising_edge(clk) and txrdy = '1') then
        alert(ERROR, "dut_write_packet: DUT TX FIFO full for " & to_string(timeout, us) & ". " & msg, scope);
      end if;
      txwrite <= '0';
    end procedure;
  begin
    for i in data_array'range loop
      write_entry('0', data_array(i));
    end loop;
    write_entry('1', terminator_byte(termination));
    log(ID_SEQUENCER_SUB, "Wrote " & to_string(data_array'length) & " bytes + " &
        t_spw_packet_termination'image(termination) & " to DUT TX FIFO. " & msg, scope);
  end procedure;

  procedure dut_expect_packet(
    constant data_array  : in  t_spw_data_array;
    constant termination : in  t_spw_packet_termination;
    constant msg         : in  string;
    signal   clk         : in  std_logic;
    signal   rxvalid     : in  std_logic;
    signal   rxflag      : in  std_logic;
    signal   rxdata      : in  std_logic_vector(7 downto 0);
    signal   rxread      : out std_logic;
    constant timeout     : in  time;
    constant scope       : in  string
  ) is
    variable v_count  : natural := 0;
    variable v_errors : natural := 0;
  begin
    wait until falling_edge(clk);
    rxread <= '1';
    loop
      -- An entry is taken on a rising edge where both rxread and rxvalid are high.
      wait until rising_edge(clk) and rxvalid = '1' for timeout;
      if not (rising_edge(clk) and rxvalid = '1') then
        alert(ERROR, "dut_expect_packet: no data in DUT RX FIFO for " & to_string(timeout, us) &
              " after " & to_string(v_count) & " bytes. " & msg, scope);
        exit;
      end if;
      if v_count = data_array'length then
        check_value(rxflag, '1', ERROR, msg & ": terminator flag", scope, msg_id => ID_NEVER);
        check_value(rxdata, terminator_byte(termination), ERROR, msg & ": terminator", scope, msg_id => ID_NEVER);
        exit;
      end if;
      if rxflag /= '0' or rxdata /= data_array(data_array'left + v_count) then
        v_errors := v_errors + 1;
        alert(ERROR, msg & ": byte " & to_string(v_count) & " was flag " & to_string(rxflag) & " data x" &
              to_hstring(rxdata) & ", expected data x" & to_hstring(data_array(data_array'left + v_count)), scope);
      end if;
      v_count := v_count + 1;
    end loop;
    rxread <= '0';
    if v_errors = 0 then
      log(ID_POS_ACK, "DUT received " & to_string(data_array'length) & " bytes + " &
          t_spw_packet_termination'image(termination) & " as expected. " & msg, scope);
    end if;
  end procedure;

end package body spw_dut_fifo_pkg;
