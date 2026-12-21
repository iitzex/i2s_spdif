# I2S -> S/PDIF for Colorlight i5 (LFE5U-25F-6BG381C)
# Board design: external I2S pass-through + S/PDIF output on SPDIF_OUT.
#
# Layout: rtl/ board+IP RTL, tb/ testbenches, host/ JTAG python tools,
#         out/ all generated artifacts (removed by make clean).
#         (artifact dir must not be named "build/": that is the bitstream target)
#
# Usage:
#   make sim          - Board-path, I2S receiver, and CDC simulations
#   make sim_crosscheck - Golden reference vs shared spdif_tx encoder
#   make sim_debug    - Board debug block self-check (channel packing + CDC)
#   make sim_peq      - PEQ unit checks (biquad + stereo pairing)
#   make sim_path     - Board path helper checks (input monitor + read ctrl)
#   make replay       - Replay I2S frames + VCD (REPLAY_ARGS=+vectors=...)
#   make synth        - Alias for board-level synthesis
#   make build        - Build top_i2s_spdif.bit (synth -> place & route -> pack)
#   make jtag-check   - Detect FPGA over dirtyJtag and print its IDCODE
#   make jtag-fifo-watch - Continuously log FIFO/error telemetry over JTAG
#   make flash        - Build and write the bitstream to SPI flash (verify)
#   make sram         - Build and load the bitstream to SRAM only
#   make verify-peq   - Board-verify the PEQ cascade: flash MEASURE=1, load +
#                       sweep every host/presets/ preset, restore MEASURE=0
#   make clean        - Remove generated files (out/ + stray root artifacts)
#
# Old target names (test-synth / test-pnr / test-bit / test-flash / test-sram)
# are kept as aliases.

IVERILOG = iverilog
IVFLAGS  = -g2012 -DSIM -I tb
VVP      = vvp
YOSYS    = yosys
NEXTPNR  = nextpnr-ecp5
ECPPACK  = ecppack
ECPPACK_OPTS ?= --compress --freq 38.8
LOADER   ?= /opt/homebrew/bin/openFPGALoader
# dirtyjtag.py is vendored in host/; DIRTYJTAG_PATH only overrides it.
DIRTYJTAG_PATH ?= ../looptest
JTAG_WATCH_ARGS ?=

CHECK_SRC = tb/bmc_check.v                     # test-only decoder, never in board build

TOP      = top_i2s_spdif
LPF      = pins_i5.lpf
BOARD_SRC = rtl/spdif_tx.v rtl/datapath_ila_bram.v rtl/spdif_rx_probe.v rtl/$(TOP).v \
	rtl/ecp5_jtagg_debug.v rtl/ecp5_jtagg_ila.v \
	rtl/fifo_async.v rtl/i2s_rx.v rtl/i2s_spdif_fifo.v rtl/fs_detect.v rtl/i2s_input_mon.v \
	rtl/i2s_activity_led.v rtl/dds_sweep.v \
	rtl/fifo_read_ctrl.v rtl/peq_engine.v rtl/peq_stereo.v rtl/peq_coef_load.v \
	rtl/jitter_mon.v rtl/spdif_debug.v rtl/cdc_snapshot.v \
	rtl/ref_stability_mon.v

BUILD = out
JSON = $(BUILD)/$(TOP).json
CFG  = $(BUILD)/$(TOP)_out.config
BIT  = $(BUILD)/$(TOP).bit

# 6 MHz proved flaky over the Fresco hub chain (CRC/EXEC on bulk transfers);
# 2 MHz + direct root-port plug is the verified-stable combo (2026-12-11).
LOADER_FLAGS = -c dirtyJtag --freq=2000000

all: sim

$(BUILD):
	mkdir -p $(BUILD)

# ---- Board-path I2S receiver unit test ------------------------------------
I2S_RX_TB  = tb/tb_i2s_rx.v
I2S_RX_BIN = tb_i2s_rx

sim_i2s_rx: $(BUILD)/$(I2S_RX_BIN)
	$(VVP) $(BUILD)/$(I2S_RX_BIN)

$(BUILD)/$(I2S_RX_BIN): $(I2S_RX_TB) rtl/i2s_rx.v | $(BUILD)
	$(IVERILOG) $(IVFLAGS) -o $@ $^

# ---- Board-path simulation -------------------------------------------------
# sim_path (fifo_read_ctrl/input_mon unit TBs) and sim_debug are IN the suite:
# both caught real regressions that the rest of the suite missed.
sim: sim_i2s_rx sim_board sim_passthrough sim_path sim_debug sim_cdc sim_crosscheck sim_activity sim_jtag sim_tx_underrun
	@echo "ALL SIMS PASS (board path, I2S capture, passthrough contract, read ctrl, debug packing, CDC, encoder crosscheck, underrun repeat)"

# ---- spdif_tx underrun-repeat regression -----------------------------------
# Elastic repeat must alternate channels (no Y,Y,Y preamble repeat, C-bit
# keeps advancing) and the ILA channel flag must be the latched channel.
UNDERRUN_TB  = tb/tb_spdif_tx_underrun.v
UNDERRUN_BIN = tb_spdif_tx_underrun

sim_tx_underrun: $(BUILD)/$(UNDERRUN_BIN)
	$(VVP) $(BUILD)/$(UNDERRUN_BIN)

$(BUILD)/$(UNDERRUN_BIN): $(UNDERRUN_TB) rtl/spdif_tx.v | $(BUILD)
	$(IVERILOG) $(IVFLAGS) -o $@ $(UNDERRUN_TB) rtl/spdif_tx.v

# ---- End-to-end audio passthrough contract ---------------------------------
# Guards the "valid but silent S/PDIF" bug class: x/z sentinels on the
# critical control nets, FIFO read-pointer progress, and payload liveness.
PASS_TB  = tb/tb_audio_passthrough.v
PASS_BIN = tb_audio_passthrough

sim_passthrough: $(BUILD)/$(PASS_BIN)
	$(VVP) $(BUILD)/$(PASS_BIN)

$(BUILD)/$(PASS_BIN): $(PASS_TB) rtl/spdif_tx.v rtl/i2s_rx.v rtl/fifo_async.v \
	rtl/i2s_spdif_fifo.v rtl/fs_detect.v rtl/i2s_activity_led.v rtl/i2s_input_mon.v rtl/fifo_read_ctrl.v \
	rtl/peq_engine.v rtl/peq_stereo.v rtl/peq_coef_load.v rtl/spdif_rx_probe.v | $(BUILD)
	$(IVERILOG) $(IVFLAGS) -o $@ $^

# ---- Encoder cross-check: original golden vs spdif_tx ---------------------
CROSS_BINS = tbcross16 tbcross24 tbcross16d tbcross24d

CROSS_DEFS_16  = -DAUDIO_WIDTH=16 -DI2S_DELAY=0
CROSS_DEFS_24  = -DAUDIO_WIDTH=24 -DI2S_DELAY=0
CROSS_DEFS_16d = -DAUDIO_WIDTH=16 -DI2S_DELAY=1
CROSS_DEFS_24d = -DAUDIO_WIDTH=24 -DI2S_DELAY=1

CROSS_TB = tb/tb_spdif_crosscheck.v
CROSS_SRC = $(CROSS_TB) $(CHECK_SRC) tb/i2s_to_spdif_golden.v rtl/spdif_tx.v

sim_crosscheck: cross16 cross24 cross16d cross24d
	@echo "ALL CROSSCHECKS PASS (16/24-bit, delay=0 and delay=1)"

cross16 cross24 cross16d cross24d: cross%: $(BUILD)/tbcross%
	$(VVP) $(BUILD)/tbcross$*

$(addprefix $(BUILD)/,$(CROSS_BINS)): $(BUILD)/tbcross%: $(CROSS_SRC) | $(BUILD)
	$(IVERILOG) -g2012 -DNUM_FRAMES=100 $(CROSS_DEFS_$*) -o $@ $(CROSS_SRC)

# ---- board debug block self-check ------------------------------------------
DEBUG_TB  = tb/tb_spdif_debug.v
DEBUG_BIN = tb_spdif_debug

sim_debug: $(BUILD)/$(DEBUG_BIN)
	$(VVP) $(BUILD)/$(DEBUG_BIN)

$(BUILD)/$(DEBUG_BIN): $(DEBUG_TB) rtl/spdif_debug.v \
	rtl/spdif_rx_probe.v rtl/jitter_mon.v rtl/spdif_tx.v rtl/cdc_snapshot.v | $(BUILD)
	$(IVERILOG) $(IVFLAGS) -o $@ $(DEBUG_TB) rtl/spdif_debug.v \
		rtl/cdc_snapshot.v rtl/spdif_rx_probe.v rtl/jitter_mon.v rtl/spdif_tx.v

# ---- JTAGG debug + BRAM ILA (ecp5-JTAGG) -----------------------------------
# (rules defined below, after ILA section)
# ---- ILA sample interface + BRAM ILA (ecp5-JTAGG) --------------------------
ILA_TX_TB  = tb/tb_spdif_tx_ila.v
ILA_TX_BIN = tb_spdif_tx_ila

sim_ila: $(BUILD)/$(ILA_TX_BIN) sim_ila_bram
	$(VVP) $(BUILD)/$(ILA_TX_BIN)

ILA_BRAM_TB  = tb/tb_datapath_ila_bram.v
ILA_BRAM_BIN = tb_datapath_ila_bram

sim_ila_bram: $(BUILD)/$(ILA_BRAM_BIN) $(BUILD)/tb_datapath_ila_bram_params \
		$(BUILD)/tb_datapath_ila_bram_rand
	$(VVP) $(BUILD)/$(ILA_BRAM_BIN)
	$(VVP) $(BUILD)/tb_datapath_ila_bram_params
	$(VVP) $(BUILD)/tb_datapath_ila_bram_rand +SEED=1 +ROUNDS=100
	$(VVP) $(BUILD)/tb_datapath_ila_bram_rand +SEED=987654 +ROUNDS=100
	$(IVERILOG) $(IVFLAGS) -DCFG_DEPTH=8 -DCFG_POST=7 -DCFG_PRE=8 -o $(BUILD)/tb_ila_rand_small tb/tb_datapath_ila_bram_rand.v rtl/datapath_ila_bram.v
	$(VVP) $(BUILD)/tb_ila_rand_small +SEED=4242 +ROUNDS=100
	$(IVERILOG) $(IVFLAGS) -DCFG_DEPTH=64 -DCFG_POST=1 -DCFG_PRE=0 -o $(BUILD)/tb_ila_rand_wide tb/tb_datapath_ila_bram_rand.v rtl/datapath_ila_bram.v
	$(VVP) $(BUILD)/tb_ila_rand_wide +SEED=777 +ROUNDS=100
	$(IVERILOG) $(IVFLAGS) -DCFG_DEPTH=2 -DCFG_POST=1 -DCFG_PRE=1 -o $(BUILD)/tb_ila_rand_min tb/tb_datapath_ila_bram_rand.v rtl/datapath_ila_bram.v
	$(VVP) $(BUILD)/tb_ila_rand_min +SEED=99 +ROUNDS=100
	@for bad in BAD_DEPTH BAD_DEPTH1 BAD_POST BAD_POST_NEG BAD_PRE_MIN BAD_PRE_NEG; do \
		$(IVERILOG) $(IVFLAGS) -D$$bad -o $(BUILD)/tb_ila_guard \
			tb/tb_datapath_ila_bram_guard.v rtl/datapath_ila_bram.v || \
			{ echo "FAIL guard $$bad compile error"; exit 1; }; \
		if $(VVP) $(BUILD)/tb_ila_guard > $(BUILD)/guard.log 2>&1; then \
			echo "FAIL guard $$bad did not fire"; cat $(BUILD)/guard.log; exit 1; \
		else \
			echo "PASS guard $$bad: $$(grep -o 'datapath_ila_bram:.*' $(BUILD)/guard.log | head -1)"; \
		fi; \
	done

$(BUILD)/$(ILA_BRAM_BIN): $(ILA_BRAM_TB) rtl/datapath_ila_bram.v | $(BUILD)
	$(IVERILOG) $(IVFLAGS) -o $@ $(ILA_BRAM_TB) rtl/datapath_ila_bram.v

$(BUILD)/tb_datapath_ila_bram_params: tb/tb_datapath_ila_bram_params.v rtl/datapath_ila_bram.v | $(BUILD)
	$(IVERILOG) $(IVFLAGS) -o $@ tb/tb_datapath_ila_bram_params.v rtl/datapath_ila_bram.v

$(BUILD)/tb_datapath_ila_bram_rand: tb/tb_datapath_ila_bram_rand.v rtl/datapath_ila_bram.v | $(BUILD)
	$(IVERILOG) $(IVFLAGS) -o $@ tb/tb_datapath_ila_bram_rand.v rtl/datapath_ila_bram.v

$(BUILD)/$(ILA_TX_BIN): $(ILA_TX_TB) rtl/spdif_tx.v | $(BUILD)
	$(IVERILOG) $(IVFLAGS) -o $@ $(ILA_TX_TB) rtl/spdif_tx.v


# ---- PEQ biquad unit self-check --------------------------------------------
PEQ_TB  = tb/tb_peq_engine.v
PEQ_BIN = tb_peq_engine
PEQ_STEREO_TB  = tb/tb_peq_stereo.v
PEQ_STEREO_BIN = tb_peq_stereo

sim_peq: $(BUILD)/$(PEQ_BIN) $(BUILD)/$(PEQ_STEREO_BIN)
	$(VVP) $(BUILD)/$(PEQ_BIN)
	$(VVP) $(BUILD)/$(PEQ_STEREO_BIN)

$(BUILD)/$(PEQ_BIN): $(PEQ_TB) rtl/peq_engine.v | $(BUILD)
	$(IVERILOG) $(IVFLAGS) -o $@ $(PEQ_TB) rtl/peq_engine.v

$(BUILD)/$(PEQ_STEREO_BIN): $(PEQ_STEREO_TB) rtl/peq_stereo.v rtl/peq_engine.v rtl/peq_coef_load.v | $(BUILD)
	$(IVERILOG) $(IVFLAGS) -o $@ $(PEQ_STEREO_TB) rtl/peq_stereo.v rtl/peq_engine.v rtl/peq_coef_load.v

# ---- board path helper unit checks -----------------------------------------
INPUT_MON_BIN = tb_i2s_input_mon
READ_CTRL_BIN = tb_fifo_read_ctrl

sim_path: $(BUILD)/$(INPUT_MON_BIN) $(BUILD)/$(READ_CTRL_BIN)
	$(VVP) $(BUILD)/$(INPUT_MON_BIN)
	$(VVP) $(BUILD)/$(READ_CTRL_BIN)

ACTIVITY_TB  = tb/tb_i2s_activity_led.v
ACTIVITY_BIN = tb_i2s_activity_led

sim_activity: $(BUILD)/$(ACTIVITY_BIN)
	$(VVP) $(BUILD)/$(ACTIVITY_BIN)

$(BUILD)/$(ACTIVITY_BIN): $(ACTIVITY_TB) rtl/i2s_activity_led.v | $(BUILD)
	$(IVERILOG) $(IVFLAGS) -o $@ $^

# ---- JTAGG debug port (incl. auto-rotate scan) -----------------------------
JTAG_TB  = tb/tb_ecp5_jtagg_debug.v
JTAG_BIN = tb_ecp5_jtagg_debug

sim_jtag: $(BUILD)/$(JTAG_BIN) $(BUILD)/tb_ecp5_jtagg_ila $(BUILD)/tb_ecp5_jtagg_ila_rand
	$(VVP) $(BUILD)/$(JTAG_BIN)
	$(VVP) $(BUILD)/tb_ecp5_jtagg_ila
	$(VVP) $(BUILD)/tb_ecp5_jtagg_ila_rand +SEED=1 +ROUNDS=12
	$(VVP) $(BUILD)/tb_ecp5_jtagg_ila_rand +SEED=271828 +ROUNDS=12
	$(IVERILOG) $(IVFLAGS) -DCFG_DEPTH=32 -DCFG_POST=6 -DCFG_PRE=6 \
		-DCFG_CHANNELS=3 -o $(BUILD)/tb_jtagg_ila_rand_cfg \
		tb/tb_ecp5_jtagg_ila_rand.v rtl/ecp5_jtagg_debug.v rtl/datapath_ila_bram.v rtl/ecp5_jtagg_ila.v rtl/peq_coef_load.v
	$(VVP) $(BUILD)/tb_jtagg_ila_rand_cfg +SEED=424242 +ROUNDS=8
	$(IVERILOG) $(IVFLAGS) -DCFG_DEPTH=16 -DCFG_POST=0 -DCFG_PRE=1 \
		-o $(BUILD)/tb_jtagg_ila_rand_w1 \
		tb/tb_ecp5_jtagg_ila_rand.v rtl/ecp5_jtagg_debug.v rtl/datapath_ila_bram.v rtl/ecp5_jtagg_ila.v rtl/peq_coef_load.v
	$(VVP) $(BUILD)/tb_jtagg_ila_rand_w1 +SEED=606 +ROUNDS=8
	$(VVP) $(BUILD)/tb_jtagg_ila_rand_w1 +SEED=77 +ROUNDS=8
	$(IVERILOG) $(IVFLAGS) -DCFG_DEPTH=512 -DCFG_POST=64 -DCFG_PRE=128 \
		-o $(BUILD)/tb_jtagg_ila_rand_deep \
		tb/tb_ecp5_jtagg_ila_rand.v rtl/ecp5_jtagg_debug.v rtl/datapath_ila_bram.v rtl/ecp5_jtagg_ila.v rtl/peq_coef_load.v
	$(VVP) $(BUILD)/tb_jtagg_ila_rand_deep +SEED=512512 +ROUNDS=2
	$(IVERILOG) $(IVFLAGS) -DCFG_DEPTH=64 -DCFG_POST=1 -DCFG_PRE=0 \
		-DCFG_CHANNELS=2 -o $(BUILD)/tb_jtagg_ila_rand_pre0 \
		tb/tb_ecp5_jtagg_ila_rand.v rtl/ecp5_jtagg_debug.v rtl/datapath_ila_bram.v rtl/ecp5_jtagg_ila.v rtl/peq_coef_load.v
	$(VVP) $(BUILD)/tb_jtagg_ila_rand_pre0 +SEED=7919 +ROUNDS=12
	$(VVP) $(BUILD)/tb_jtagg_ila_rand_pre0 +SEED=31337 +ROUNDS=12
	$(IVERILOG) $(IVFLAGS) -DCFG_DEPTH=512 -DCFG_POST=128 -DCFG_PRE=128 \
		-DCFG_CHANNELS=14 -o $(BUILD)/tb_jtagg_ila_rand_board \
		tb/tb_ecp5_jtagg_ila_rand.v rtl/ecp5_jtagg_debug.v rtl/datapath_ila_bram.v rtl/ecp5_jtagg_ila.v rtl/peq_coef_load.v
	$(VVP) $(BUILD)/tb_jtagg_ila_rand_board +SEED=20261220 +ROUNDS=3
	$(IVERILOG) $(IVFLAGS) -DCFG_DEPTH=16 -DCFG_POST=4 -DCFG_PRE=12 \
		-DCFG_CHANNELS=2 -o $(BUILD)/tb_jtagg_ila_rand_satpre \
		tb/tb_ecp5_jtagg_ila_rand.v rtl/ecp5_jtagg_debug.v rtl/datapath_ila_bram.v rtl/ecp5_jtagg_ila.v rtl/peq_coef_load.v
	$(VVP) $(BUILD)/tb_jtagg_ila_rand_satpre +SEED=1212 +ROUNDS=12

# tb/jtag_tap_model.vh is included by the TB -- a dependency, or edits to it
# leave stale binaries (bit us once)
$(BUILD)/$(JTAG_BIN): $(JTAG_TB) tb/jtag_tap_model.vh rtl/ecp5_jtagg_debug.v | $(BUILD)
	$(IVERILOG) $(IVFLAGS) -o $@ $(JTAG_TB) rtl/ecp5_jtagg_debug.v

$(BUILD)/tb_ecp5_jtagg_ila: tb/tb_ecp5_jtagg_ila.v tb/jtag_tap_model.vh \
		rtl/ecp5_jtagg_debug.v rtl/peq_coef_load.v \
		rtl/datapath_ila_bram.v rtl/ecp5_jtagg_ila.v | $(BUILD)
	$(IVERILOG) $(IVFLAGS) -o $@ tb/tb_ecp5_jtagg_ila.v rtl/ecp5_jtagg_debug.v rtl/datapath_ila_bram.v rtl/ecp5_jtagg_ila.v rtl/peq_coef_load.v

$(BUILD)/tb_ecp5_jtagg_ila_rand: tb/tb_ecp5_jtagg_ila_rand.v tb/jtag_tap_model.vh \
		rtl/ecp5_jtagg_debug.v rtl/peq_coef_load.v \
		rtl/datapath_ila_bram.v rtl/ecp5_jtagg_ila.v | $(BUILD)
	$(IVERILOG) $(IVFLAGS) -o $@ tb/tb_ecp5_jtagg_ila_rand.v rtl/ecp5_jtagg_debug.v rtl/datapath_ila_bram.v rtl/ecp5_jtagg_ila.v rtl/peq_coef_load.v

$(BUILD)/$(INPUT_MON_BIN): tb/tb_i2s_input_mon.v rtl/i2s_input_mon.v | $(BUILD)
	$(IVERILOG) $(IVFLAGS) -o $@ $^

$(BUILD)/$(READ_CTRL_BIN): tb/tb_fifo_read_ctrl.v rtl/fifo_read_ctrl.v | $(BUILD)
	$(IVERILOG) $(IVFLAGS) -o $@ $^

# ---- board-path integration self-check -------------------------------------
BOARD_TB  = tb/tb_i2s_spdif_fifo.v
BOARD_BIN = tb_i2s_spdif_fifo

sim_board: $(BUILD)/$(BOARD_BIN)
	$(VVP) $(BUILD)/$(BOARD_BIN)

$(BUILD)/$(BOARD_BIN): $(BOARD_TB) $(CHECK_SRC) rtl/spdif_tx.v rtl/i2s_rx.v rtl/fifo_async.v \
	rtl/i2s_spdif_fifo.v rtl/fs_detect.v rtl/i2s_activity_led.v rtl/i2s_input_mon.v rtl/fifo_read_ctrl.v \
	rtl/peq_engine.v rtl/peq_stereo.v rtl/peq_coef_load.v rtl/spdif_rx_probe.v | $(BUILD)
	$(IVERILOG) $(IVFLAGS) -o $@ $^

# ---- Verilator lint (P2/P3 hygiene; non-fail, baseline is current count) ---
# verilator --lint-only -Wall -DSIM over the board RTL.  Warnings are reported
# but do NOT fail the build; fix them incrementally and lower the count.
LINT_SRC = $(BOARD_SRC)

lint:
	verilator --lint-only -Wall -DSIM -Wfuture-PROCASSINIT --Wno-fatal --top-module $(TOP) $(LINT_SRC) || true
	@verilator --lint-only -Wall -DSIM -Wfuture-PROCASSINIT --Wno-fatal --top-module $(TOP) $(LINT_SRC) 2>&1 | grep -c '%Warning' | xargs -I{} echo "lint warnings: {}"

test: lint sim sim_ila sim_peq sim_coef sim_clkmon sim_jitter sim_fs sim_dds sim_dither sim_bitwidth test_host check-vendor

# ---- 24-bit capture bit-width verification (AUDIO_WIDTH=24) ----------------
BITWIDTH_TB  = tb/tb_bit_width.v
BITWIDTH_BIN = tb_bit_width

sim_bitwidth: $(BUILD)/$(BITWIDTH_BIN)
	$(VVP) $(BUILD)/$(BITWIDTH_BIN)

$(BUILD)/$(BITWIDTH_BIN): $(BITWIDTH_TB) rtl/i2s_rx.v rtl/fifo_async.v \
	rtl/fs_detect.v rtl/i2s_input_mon.v rtl/fifo_read_ctrl.v \
	rtl/peq_engine.v rtl/peq_stereo.v rtl/peq_coef_load.v rtl/spdif_tx.v \
	rtl/i2s_activity_led.v rtl/i2s_spdif_fifo.v | $(BUILD)
	$(IVERILOG) $(IVFLAGS) -o $@ $^

# ---- host-side model goldens (no JTAG / bitstream needed) ------------------
# Catches the unsigned-DDS-LUT bug that silently added a constant -6 dB
# offset to peq_response.py, plus cascade-model drift.
test_host:
	PYTHONPATH=host python3 host/peq_response.py --selfcheck

# ---- PEQ cascade board verification (needs the board + JTAG) ---------------
# One command: flash MEASURE=1, load + sweep every repo preset against the
# cascade model, then restore the normal MEASURE=0 audio build.  Board
# left on compiled defaults (reload a preset afterwards if wanted).
verify-peq:
	$(MAKE) -B flash MEASURE=1
	PYTHONPATH=host python3 host/peq_verify.py
	$(MAKE) -B flash MEASURE=0
	PYTHONPATH=host python3 host/peq_load.py --clear-state
	PYTHONPATH=host python3 host/jtag_er2_check.py --loader

# ---- P3-2 (A) 24-bit capture -> top16 + PEQ + out16 + gain224 --------------
P32_TB  = tb/tb_p3_24bit_capture.v
P32_BIN = tb_p3_24bit_capture

sim_p3_2a: $(BUILD)/$(P32_BIN)
	$(VVP) $(BUILD)/$(P32_BIN)

$(BUILD)/$(P32_BIN): $(P32_TB) rtl/spdif_tx.v rtl/i2s_rx.v rtl/fifo_async.v \
	rtl/i2s_spdif_fifo.v rtl/fs_detect.v rtl/i2s_activity_led.v rtl/i2s_input_mon.v rtl/fifo_read_ctrl.v \
	rtl/peq_engine.v rtl/peq_stereo.v rtl/peq_coef_load.v | $(BUILD)
	$(IVERILOG) $(IVFLAGS) -o $@ $^

# ---- P3-1 Fs detection (44.1/48 kHz bank select) ---------------------------
FS_TB  = tb/tb_fs_detect.v
FS_BIN = tb_fs_detect

sim_fs: $(BUILD)/$(FS_BIN)
	$(VVP) $(BUILD)/$(FS_BIN)

$(BUILD)/$(FS_BIN): $(FS_TB) rtl/fs_detect.v | $(BUILD)
	$(IVERILOG) -g2012 -o $@ $^

# ---- test-tone sweep DDS (MEASURE builds, peq_response.py) ----------------
DDS_TB  = tb/tb_dds_sweep.v
DDS_BIN = tb_dds_sweep

sim_dds: $(BUILD)/$(DDS_BIN)
	$(VVP) $(BUILD)/$(DDS_BIN)

# ---- TPDF dither at the 24 -> 16 truncation (P1) ---------------------------
DITHER_TB  = tb/tb_dither.v
DITHER_BIN = tb_dither

sim_dither: $(BUILD)/$(DITHER_BIN)
	$(VVP) $(BUILD)/$(DITHER_BIN)

# ---- runtime PEQ coefficient loader (P5.2) ---------------------------------
COEF_TB  = tb/tb_peq_coef_load.v
COEF_BIN = tb_peq_coef_load

sim_coef: $(BUILD)/$(COEF_BIN)
	$(VVP) $(BUILD)/$(COEF_BIN)
	PYTHONPATH=host python3 host/peq_load.py --selfcheck

$(BUILD)/$(COEF_BIN): $(COEF_TB) rtl/peq_coef_load.v | $(BUILD)
	$(IVERILOG) -g2012 -o $@ $(COEF_TB) rtl/peq_coef_load.v

$(BUILD)/$(DITHER_BIN): $(DITHER_TB) rtl/i2s_spdif_fifo.v rtl/spdif_tx.v \
	rtl/i2s_rx.v rtl/fifo_async.v rtl/fs_detect.v rtl/i2s_activity_led.v \
	rtl/i2s_input_mon.v rtl/fifo_read_ctrl.v rtl/peq_engine.v rtl/peq_stereo.v rtl/peq_coef_load.v \
	rtl/spdif_rx_probe.v | $(BUILD)
	$(IVERILOG) -g2012 -o $@ $(DITHER_TB) rtl/i2s_spdif_fifo.v rtl/spdif_tx.v \
		rtl/i2s_rx.v rtl/fifo_async.v rtl/fs_detect.v rtl/i2s_activity_led.v \
		rtl/i2s_input_mon.v rtl/fifo_read_ctrl.v rtl/peq_engine.v rtl/peq_stereo.v rtl/peq_coef_load.v \
		rtl/spdif_rx_probe.v

$(BUILD)/$(DDS_BIN): $(DDS_TB) rtl/dds_sweep.v rtl/dds_lut_1024x16.hex | $(BUILD)
	$(IVERILOG) -g2012 -o $@ $(DDS_TB) rtl/dds_sweep.v

# ---- P2-1 CDC snapshot self-check ------------------------------------------
CDC_TB  = tb/tb_cdc_snapshot.v
CDC_BIN = tb_cdc_snapshot

sim_cdc: $(BUILD)/$(CDC_BIN)
	$(VVP) $(BUILD)/$(CDC_BIN)

$(BUILD)/$(CDC_BIN): $(CDC_TB) rtl/cdc_snapshot.v | $(BUILD)
	$(IVERILOG) $(IVFLAGS) -o $@ $^

# ---- jitter monitor self-check (board-only observation logic) ---------------
JITTER_TB  = tb/tb_jitter_mon.v
JITTER_BIN = tb_jitter_mon

sim_jitter: $(BUILD)/$(JITTER_BIN)
	$(VVP) $(BUILD)/$(JITTER_BIN)

$(BUILD)/$(JITTER_BIN): $(JITTER_TB) rtl/jitter_mon.v | $(BUILD)
	$(IVERILOG) $(IVFLAGS) -o $@ $(JITTER_TB) rtl/jitter_mon.v

# ---- 25 MHz reference frequency/stability monitor self-check ---------------
CLKMON_TB  = tb/tb_ref_stability_mon.v
CLKMON_BIN = tb_ref_stability_mon

sim_clkmon: $(BUILD)/$(CLKMON_BIN)
	$(VVP) $(BUILD)/$(CLKMON_BIN)

$(BUILD)/$(CLKMON_BIN): $(CLKMON_TB) rtl/ref_stability_mon.v rtl/cdc_snapshot.v | $(BUILD)
	$(IVERILOG) $(IVFLAGS) -o $@ $(CLKMON_TB) rtl/ref_stability_mon.v rtl/cdc_snapshot.v

# ---- Replay + VCD debug harness -------------------------------------------
# Examples:
#   make replay
#   make replay REPLAY_ARGS='+vectors=audio.hex +frames=200 +trigger=frame +trigger_frame=42'
REPLAY_TB  = tb/replay_tb.v
REPLAY_BIN = replay_tb
REPLAY_DEF = -DNUM_FRAMES=200

replay: $(BUILD)/$(REPLAY_BIN)
	$(VVP) $(BUILD)/$(REPLAY_BIN) +vcd=$(BUILD)/replay.vcd $(REPLAY_ARGS)

$(BUILD)/$(REPLAY_BIN): $(REPLAY_TB) $(CHECK_SRC) rtl/spdif_tx.v rtl/i2s_rx.v \
	rtl/fifo_async.v rtl/i2s_spdif_fifo.v rtl/fs_detect.v rtl/i2s_activity_led.v rtl/i2s_input_mon.v rtl/fifo_read_ctrl.v \
	rtl/peq_engine.v rtl/peq_stereo.v rtl/peq_coef_load.v | $(BUILD)
	$(IVERILOG) $(IVFLAGS) $(REPLAY_DEF) -o $@ $^

synth: synth-board

# ---- Board bitstream --------------------------------------------------------

# MEASURE=1: replace the I2S stream at the PEQ input with the auto-sweeping
# test tone (dds_sweep) and expose freq_idx/peak on JTAG ch13 -- for
# host/peq_response.py frequency-response measurement.  Flash it, measure,
# then flash the normal build back.
MEASURE  ?= 0
# chparam must come AFTER read_verilog (the module must exist to be parameterized)
YOSYS_PRE = $(if $(filter 1,$(MEASURE)),; chparam -set TEST_TONE 1 $(TOP),)

synth-board: $(JSON)

$(JSON): $(BOARD_SRC) | $(BUILD)
	$(YOSYS) -p "read_verilog $(BOARD_SRC)$(YOSYS_PRE); synth_ecp5 -top $(TOP) -json $@"

pnr: $(CFG)

$(CFG): $(JSON) $(LPF)
	$(NEXTPNR) --25k --package CABGA381 --speed 6 --json $(JSON) \
		--textcfg $@ --lpf $(LPF)

build: $(BIT)

$(BIT): $(CFG)
	$(ECPPACK) $(ECPPACK_OPTS) $(CFG) $@

# Read-only cable/FPGA connectivity check; does not program SRAM or flash.
jtag-check:
	$(LOADER) $(LOADER_FLAGS) --detect

# soft reset: JTAG LSC_REFRESH (IR 0x79), reconfigures fabric from flash.
# Survives cables where bulk SRAM/flash transfers fail (few IR/DR bits only).
jtag-reset:
	DIRTYJTAG_PATH="$(DIRTYJTAG_PATH)" PYTHONPATH=host \
		python3 host/jtag_reset.py $(JTAG_RESET_ARGS)

jtag-fifo-watch:
	DIRTYJTAG_PATH="$(DIRTYJTAG_PATH)" PYTHONPATH=host \
		python3 host/jtag_fifo_watch.py $(JTAG_WATCH_ARGS)

flash: build
	$(LOADER) $(LOADER_FLAGS) -f --verify $(BIT)

sram: build
	$(LOADER) $(LOADER_FLAGS) $(BIT)

# ---- Backward-compatible aliases -------------------------------------------

program: flash
test-synth: synth-board
test-pnr: pnr
test-bit: build
test-flash: flash

# reset = reliable full reconfiguration. Uses the flash+verify+Refresh path:
# a bare SRAM load (sram) proved unreliable on this cable (CRC/EXEC errors,
# and it can leave the device blank while still printing "Done"), whereas
# -f --verify + Refresh demonstrably reconfigures the fabric every time.
reset: flash
	@echo "Board reset: bitstream verified and device reconfigured from flash."

test-sram: sram


clean:
	rm -rf $(BUILD) __pycache__
	rm -f $(UNIT_BINS) *.vcd replay_trigger.txt

.PHONY: all sim sim_i2s_rx sim_passthrough sim_crosscheck cross16 cross24 cross16d cross24d sim_debug sim_ila sim_jitter sim_clkmon sim_peq sim_path sim_activity replay synth synth-board pnr build jtag-check jtag-fifo-watch flash sram \
	program test test_host verify-peq test-synth test-pnr test-bit test-flash test-sram clean sim_unit

# ---- vendored ecp5-JTAGG files ----------------------------------------------
# rtl/ecp5_jtagg_*.v, rtl/datapath_ila_bram.v, the tb_ecp5_jtagg_* /
# tb_datapath_ila_bram_* testbenches, tb/jtag_tap_model.vh and
# host/{dirtyjtag,jtag_common,ila_read}.py are vendored from the ecp5-JTAGG
# repo (source of truth). Edit there first, then copy here; this target
# verifies the copies match when the sibling checkout is present.
#
# VENDOR_LOCAL lists files that are INTENTIONAL app-specific overrides of the
# upstream copy (see AGENTS.md). check-vendor reports them as LOCAL and does
# not fail on them -- but any diff OUTSIDE this list is drift and fails.
VENDOR_SRC ?= ../ecp5-JTAGG
VENDOR_FILES = rtl/ecp5_jtagg_debug.v rtl/ecp5_jtagg_ila.v \
	rtl/datapath_ila_bram.v tb/tb_ecp5_jtagg_debug.v tb/tb_ecp5_jtagg_ila.v tb/tb_ecp5_jtagg_ila_rand.v \
	tb/tb_ecp5_jtagg_ila_rand.v \
	tb/tb_datapath_ila_bram.v tb/tb_datapath_ila_bram_guard.v \
	tb/tb_datapath_ila_bram_params.v tb/tb_datapath_ila_bram_rand.v \
	tb/jtag_tap_model.vh host/dirtyjtag.py host/jtag_common.py host/ila_read.py

.PHONY: check-vendor
check-vendor:
	@if [ ! -d "$(VENDOR_SRC)" ]; then \
		echo "check-vendor: $(VENDOR_SRC) not present, skipped"; exit 0; fi; \
	fail=0; local_cnt=0; for f in $(VENDOR_FILES); do \
		if echo " $(VENDOR_LOCAL) " | grep -q " $$f "; then \
			cmp -s "$$f" "$(VENDOR_SRC)/$$f" || \
				{ echo "LOCAL $$f (app-specific override, expected)"; local_cnt=$$((local_cnt+1)); }; \
		elif cmp -s "$$f" "$(VENDOR_SRC)/$$f"; then :; \
		else echo "DIFF $$f"; fail=1; fi; \
	done; \
	if [ $$fail -eq 0 ]; then \
		echo "check-vendor: OK ($(VENDOR_SRC); $$local_cnt app-specific override(s))"; \
	else echo "check-vendor: vendored files differ (see above)"; exit 1; fi
