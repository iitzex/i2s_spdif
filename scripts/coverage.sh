#!/bin/sh
# scripts/coverage.sh: RTL line coverage over the full simulation suite.
#
# Builds every sim testbench with verilator --binary --coverage-line,
# runs them, merges the coverage databases, and reports per-module RTL
# line coverage.  Exits 1 if any RTL coverage point is uncovered.
#
# Scope: the RTL files listed in the TB table below (the audio path, the
# PEQ, the loader, the JTAGG debug/ILA).  Testbench files and the
# test-only helpers (bmc_check, i2s_to_spdif_golden) are excluded from
# the metric.  Unreachable-by-design lines are waived in the RTL with
# verilator coverage_off/coverage_on pragmas (see the waivers in
# rtl/spdif_rx_probe.v and rtl/ecp5_jtagg_ila.v).
#
# Usage:  sh scripts/coverage.sh [COV_DIR]
#         (COV_DIR defaults to out/coverage)
#
# Requires: verilator >= 5.0 (--binary --timing --coverage-line).

set -u

COV_DIR=${1:-out/coverage}
COV_DIR=$(cd "$COV_DIR" && pwd)   # absolute: the run dirs cd away
IVFLAGS="-g2012 -DSIM -I tb"
PEQ="rtl/peq_engine.v rtl/peq_stereo.v rtl/peq_coef_load.v"
CHAIN="rtl/spdif_tx.v rtl/i2s_rx.v rtl/fifo_async.v rtl/i2s_spdif_fifo.v rtl/fs_detect.v rtl/i2s_activity_led.v rtl/i2s_input_mon.v rtl/fifo_read_ctrl.v"

# name|top|files...  (mirrors the sim targets in the Makefile)
TB_TABLE="
board|tb_i2s_spdif_fifo|tb/tb_i2s_spdif_fifo.v $CHAIN $PEQ rtl/spdif_rx_probe.v
passthrough|tb_audio_passthrough|tb/tb_audio_passthrough.v $CHAIN $PEQ rtl/spdif_rx_probe.v
bitwidth|tb_bit_width|tb/tb_bit_width.v rtl/i2s_spdif_fifo.v $CHAIN $PEQ rtl/i2s_activity_led.v
peq_engine|tb_peq_engine|tb/tb_peq_engine.v rtl/peq_engine.v
peq_stereo|tb_peq_stereo|tb/tb_peq_stereo.v rtl/peq_stereo.v rtl/peq_engine.v rtl/peq_coef_load.v
peq_coef|tb_peq_coef_load|tb/tb_peq_coef_load.v rtl/peq_coef_load.v
dds|tb_dds_sweep|tb/tb_dds_sweep.v rtl/dds_sweep.v
dither|tb_dither|tb/tb_dither.v rtl/i2s_spdif_fifo.v $CHAIN $PEQ rtl/spdif_rx_probe.v
fs|tb_fs_detect|tb/tb_fs_detect.v rtl/fs_detect.v
input_mon|tb_i2s_input_mon|tb/tb_i2s_input_mon.v rtl/i2s_input_mon.v
read_ctrl|tb_fifo_read_ctrl|tb/tb_fifo_read_ctrl.v rtl/fifo_read_ctrl.v
cdc|tb_cdc_snapshot|tb/tb_cdc_snapshot.v rtl/cdc_snapshot.v
activity|tb_i2s_activity_led|tb/tb_i2s_activity_led.v rtl/i2s_activity_led.v
jitter|tb_jitter_mon|tb/tb_jitter_mon.v rtl/jitter_mon.v
jtagg_debug|tb_ecp5_jtagg_debug|tb/tb_ecp5_jtagg_debug.v rtl/ecp5_jtagg_debug.v
jtagg_ila|tb_ecp5_jtagg_ila|tb/tb_ecp5_jtagg_ila.v rtl/ecp5_jtagg_debug.v rtl/datapath_ila_bram.v rtl/ecp5_jtagg_ila.v rtl/peq_coef_load.v
jtagg_rand|tb_ecp5_jtagg_ila_rand|tb/tb_ecp5_jtagg_ila_rand.v rtl/ecp5_jtagg_debug.v rtl/datapath_ila_bram.v rtl/ecp5_jtagg_ila.v rtl/peq_coef_load.v
ila_bram|tb_datapath_ila_bram|tb/tb_datapath_ila_bram.v rtl/datapath_ila_bram.v
ila_params|tb_datapath_ila_bram_params|tb/tb_datapath_ila_bram_params.v rtl/datapath_ila_bram.v
ila_rand|tb_datapath_ila_bram_rand|tb/tb_datapath_ila_bram_rand.v rtl/datapath_ila_bram.v
i2srx|tb_i2s_rx|tb/tb_i2s_rx.v rtl/i2s_rx.v
spdifdbg|tb_spdif_debug|tb/tb_spdif_debug.v rtl/spdif_debug.v rtl/spdif_rx_probe.v rtl/cdc_snapshot.v rtl/jitter_mon.v $PEQ rtl/spdif_tx.v rtl/spdif_rx_probe.v
p3cap|tb_p3_24bit_capture|tb/tb_p3_24bit_capture.v $CHAIN $PEQ
crosscheck|tb_spdif_crosscheck|tb/tb_spdif_crosscheck.v tb/bmc_check.v tb/i2s_to_spdif_golden.v rtl/spdif_tx.v rtl/spdif_rx_probe.v
sptx|tb_spdif_tx|tb/tb_spdif_tx.v rtl/spdif_tx.v rtl/spdif_rx_probe.v
"

rm -rf "$COV_DIR"
mkdir -p "$COV_DIR"

echo "== compile + run (verilator --coverage-line) =="
compile_fail=0
echo "$TB_TABLE" | while IFS='|' read -r name top files; do
  [ -z "$name" ] && continue
  obj="$COV_DIR/obj_$name"
  # shellcheck disable=SC2086
  if ! verilator --binary --timing --coverage-line +define+SIM -Wno-fatal \
        -Itb --top-module "$top" --Mdir "$obj" $files > "$COV_DIR/$name.cerr" 2>&1; then
    echo "COMPILE FAIL $name:"
    grep -m2 '%Error' "$COV_DIR/$name.cerr"
    printf '%s\n' "$name" >> "$COV_DIR/compile_fails"
    continue
  fi
  mkdir -p "$COV_DIR/run/$name"
  (cd "$COV_DIR/run/$name" && "$obj/V$top" > run.log 2>&1) \
    || echo "RUN FAIL $name (see $COV_DIR/run/$name/run.log)"
  echo "ok    $name"
done
# the while loop runs in a subshell (piped); re-check via the artifacts
ls "$COV_DIR"/obj_*/V* > /dev/null 2>&1 || { echo "no binaries"; exit 1; }
n_bins=$(ls "$COV_DIR"/obj_*/V* | wc -l | tr -d ' ')
echo "binaries: $n_bins"

echo "== merge + annotate =="
verilator_coverage --write "$COV_DIR/merged.dat" "$COV_DIR"/run/*/coverage.dat
verilator_coverage --annotate "$COV_DIR/annotated" "$COV_DIR/merged.dat" > /dev/null

echo "== per-module RTL line coverage =="
awk '
/^\/Users.*annotated\// { file=$0; sub(/.*annotated\//, "", file) }
' /dev/null
python3 - "$COV_DIR/annotated" << 'PYEOF'
import re, sys
from pathlib import Path

d = Path(sys.argv[1])
EXCLUDE = ('bmc_check.v', 'i2s_to_spdif_golden.v')
rows = []
for f in sorted(list(d.glob('*.v')) + list(d.glob('*.svh'))):
    if f.name.startswith('tb_') or f.name in EXCLUDE:
        continue                     # TB / test-only helpers: not the metric
    tot = unc = 0
    for line in f.read_text().splitlines():
        m = re.match(r'^([~%])(\d{6})\s', line)
        if m:
            tot += 1
            if m.group(2) == '000000':
                unc += 1
    if tot:
        rows.append((tot - unc, tot, 100.0 * (tot - unc) / tot, f.name))

rows.sort(key=lambda r: r[1])
ta = tb = 0
gaps = []
for c, t, p, n in rows:
    flag = '' if t == c else '   <-- GAP'
    print("%-26s %6d %6d %6.1f%%%s" % (n, c, t, p, flag))
    if t != c:
        gaps.append((n, t - c))
    ta += c
    tb += t
print("%-26s %6d %6d %6.1f%%" % ("RTL TOTAL", ta, tb, 100.0 * ta / tb))
if gaps:
    print("UNCOVERED:")
    for n, u in gaps:
        print("  %s: %d points" % (n, u))
    sys.exit(1)
print("COVERAGE: 100%")
PYEOF
cov_rc=$?
if [ "$cov_rc" -ne 0 ]; then
  echo "coverage: FAIL (see the uncovered points above;"
  echo "  the annotated sources are in $COV_DIR/annotated)"
  exit 1
fi
echo "coverage: PASS (report: $COV_DIR/annotated)"
