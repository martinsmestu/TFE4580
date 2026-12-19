--==========================================================================================
-- Description: Everything a testbench needs to use the SpaceWire VVC.
--==========================================================================================

context vvc_context is
  library vip_spw;
  use vip_spw.spw_bfm_pkg.all;
  use vip_spw.spw_link_pkg.all;
  use vip_spw.transaction_pkg.all;
  use vip_spw.vvc_cmd_pkg.t_vvc_result;
  use vip_spw.vvc_methods_pkg.all;
  use vip_spw.vvc_sb_pkg.all;
  use vip_spw.td_vvc_framework_common_methods_pkg.all;
end context;
