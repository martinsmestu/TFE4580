--==========================================================================================
-- Description: Scoreboard for the SpaceWire VVC. One element is one whole packet
--   (data, length and terminator), so packet boundaries are checked as well as data.
--
--   Usage: spw_vvc_sb.add_expected(idx, to_spw_packet(data, SPW_EOP));
--          spw_receive(SPW_VVCT, idx, TO_SB, "msg");
--==========================================================================================

library bitvis_vip_scoreboard;

use work.transaction_pkg.all;

package vvc_sb_pkg is new bitvis_vip_scoreboard.generic_sb_pkg
  generic map (
    t_element         => t_spw_packet,
    element_match     => packet_match,
    to_string_element => to_string
  );
