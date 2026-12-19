--==========================================================================================
-- Description: The link object shared by one spw_vvc wrapper and its TX and RX leaf VVCs.
--   spw_vvc creates one instance of this package and passes it to both leaf VVCs as a
--   generic, so all three see the same 'link'. (VHDL-2008 requires a generic package to
--   have at least one generic; GC_INSTANCE_IDX is only used for that.)
--==========================================================================================

use work.spw_link_pkg.all;

package spw_link_instance_pkg is
  generic (
    GC_INSTANCE_IDX : natural
  );
  shared variable link : t_spw_link;
end package;
