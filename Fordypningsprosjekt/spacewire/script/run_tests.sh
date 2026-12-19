#!/usr/bin/env bash
# Compile and run the SpaceWire VIP testbenches with NVC.
#
# Usage: bash spacewire/script/run_tests.sh [-v] [test ...]
#   -v: also show the UVVM log in the terminal while the tests run
#   Tests: bfm  vvc  dut  fault   (default: all)
#     fault: interim link-layer fault regression (spw_link_fault_tb, one run per case)
#   Logs and waveforms are written to spacewire/sim/regression/.
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo_dir="$(cd "$script_dir/../.." && pwd)"
sim_dir="$repo_dir/spacewire/sim/regression"
verbose=false
if [[ "${1:-}" == "-v" ]]; then
  verbose=true
  shift
fi
tests=("$@")
[[ ${#tests[@]} -eq 0 ]] && tests=(bfm vvc dut fault)

command -v nvc >/dev/null || { echo "NVC must be installed and on PATH." >&2; exit 1; }
mkdir -p "$sim_dir"
cd "$sim_dir"
build_log="$sim_dir/build.log"
: > "$build_log"

nvc_() { nvc --std=2008 -L . "$@"; }

# Compile every file listed in a compile_order.txt into one library.
compile_library() {
  local compile_order="$1" library="$2" source
  shift 2
  while IFS= read -r source || [[ -n "$source" ]]; do
    [[ "$source" =~ ^[[:space:]]*(#|$) ]] && continue
    nvc_ --work="$library" -a "$@" "${compile_order%/*}/$source"
  done < "$compile_order"
}

echo "Compiling (log: $build_log)"
if ! {
  compile_library "$repo_dir/uvvm_util/script/compile_order.txt"             uvvm_util --relaxed &&
  compile_library "$repo_dir/uvvm_vvc_framework/script/compile_order.txt"    uvvm_vvc_framework --relaxed &&
  compile_library "$repo_dir/bitvis_vip_scoreboard/script/compile_order.txt" bitvis_vip_scoreboard --relaxed &&
  compile_library "$script_dir/compile_order.txt"                            vip_spw --relaxed &&
  compile_library "$script_dir/compile_order_spw_core.txt"                   spw_core &&
  nvc_ -a --relaxed "$repo_dir/spacewire/tb/spw_bfm_tb.vhd" \
                    "$repo_dir/spacewire/tb/spw_vvc_tb.vhd" \
                    "$repo_dir/spacewire/tb/spw_dut_fifo_pkg.vhd" \
                    "$repo_dir/spacewire/tb/spw_vvc_dut_th.vhd" \
                    "$repo_dir/spacewire/tb/spw_vvc_dut_tb.vhd" \
                    "$repo_dir/spacewire/tb/spw_link_fault_tb.vhd"
} >> "$build_log" 2>&1; then
  cat "$build_log" >&2
  exit 1
fi

# Write the simulator output to a transcript, and to the terminal with -v.
save_transcript() {
  if $verbose; then echo; tee "$1"; else cat > "$1"; fi
}

# run <testbench> [generics...]: elaborate and simulate; stop on ERROR or worse.
run() {
  local tb="$1"
  shift
  local name="$tb${*:+_${*//[^A-Za-z0-9]/_}}"   # e.g. spw_vvc_dut_tb__gGC_RUN_CLOCKS_4
  printf '=== %-45s ' "$tb $*"
  nvc_ -e "$@" "$tb" >> "$build_log" 2>&1 || { echo; cat "$build_log" >&2; return 1; }
  if nvc_ -r "$tb" --exit-severity=error --wave="$name.vcd" --format=vcd 2>&1 | save_transcript "$name.transcript" &&
     grep -q ">> Simulation SUCCESS" "$name.transcript"; then
    if $verbose; then printf '=== %-45s ' "$tb $*"; fi
    echo "PASS"
  else
    echo "FAIL (see $sim_dir/$name.transcript)"
    tail -40 "$name.transcript" >&2
    return 1
  fi
}

for t in "${tests[@]}"; do
  case "$t" in
    bfm) run spw_bfm_tb ;;
    vvc) run spw_vvc_tb ;;
    dut) run spw_vvc_dut_tb -gGC_RUN_CLOCKS=10
         run spw_vvc_dut_tb -gGC_RUN_CLOCKS=4 ;;
    fault) for c in startup unexpected parity escape escapeesc ds ds_delta disconnect txcredit rxcredit packet_timeout overflow broadcast; do
             run spw_link_fault_tb -gGC_CASE=$c
           done ;;
    *)   echo "Unknown test: $t (use bfm, vvc, dut or fault)" >&2; exit 2 ;;
  esac
done
