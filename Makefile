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
#   make clean        - Remove generated files (out/ + stray root artifacts)
#
# Old target names (test-synth / test-pnr / test-bit / test-flash / test-sram)
# are kept as aliases.

IVERILOG = iverilog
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
BOARD_SRC = rtl/spdif_tx.v rtl/datapath_ila.v rtl/spdif_rx_probe.v rtl/$(TOP).v rtl/jtag_debug.v \
	rtl/fifo_async.v rtl/i2s_rx.v rtl/i2s_spdif_fifo.v rtl/fs_detect.v rtl/i2s_input_mon.v \
	rtl/i2s_activity_led.v rtl/dds_sweep.v \
	rtl/fifo_read_ctrl.v rtl/peq_biquad.v rtl/peq_stereo.v \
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
	$(IVERILOG) -g2012 -DSIM -o $@ $^

# ---- Board-path simulation -------------------------------------------------
# sim_path (fifo_read_ctrl/input_mon unit TBs) and sim_debug are IN the suite:
# both caught real regressions that the rest of the suite missed.
sim: sim_i2s_rx sim_board sim_passthrough sim_path sim_debug sim_cdc sim_crosscheck sim_activity sim_jtag
	@echo "ALL SIMS PASS (board path, I2S capture, passthrough contract, read ctrl, debug packing, CDC, encoder crosscheck)"

# ---- End-to-end audio passthrough contract ---------------------------------
# Guards the "valid but silent S/PDIF" bug class: x/z sentinels on the
# critical control nets, FIFO read-pointer progress, and payload liveness.
PASS_TB  = tb/tb_audio_passthrough.v
PASS_BIN = tb_audio_passthrough

sim_passthrough: $(BUILD)/$(PASS_BIN)
	$(VVP) $(BUILD)/$(PASS_BIN)

$(BUILD)/$(PASS_BIN): $(PASS_TB) rtl/spdif_tx.v rtl/datapath_ila.v rtl/i2s_rx.v rtl/fifo_async.v \
	rtl/i2s_spdif_fifo.v rtl/fs_detect.v rtl/i2s_activity_led.v rtl/i2s_input_mon.v rtl/fifo_read_ctrl.v \
	rtl/peq_biquad.v rtl/peq_stereo.v rtl/spdif_rx_probe.v | $(BUILD)
	$(IVERILOG) -g2012 -DSIM -o $@ $^

# ---- Encoder cross-check: original golden vs spdif_tx ---------------------
CROSS_BINS = tbcross16 tbcross24 tbcross16d tbcross24d

CROSS_DEFS_16  = -DAUDIO_WIDTH=16 -DI2S_DELAY=0
CROSS_DEFS_24  = -DAUDIO_WIDTH=24 -DI2S_DELAY=0
CROSS_DEFS_16d = -DAUDIO_WIDTH=16 -DI2S_DELAY=1
CROSS_DEFS_24d = -DAUDIO_WIDTH=24 -DI2S_DELAY=1

CROSS_TB = tb/tb_spdif_crosscheck.v
CROSS_SRC = $(CROSS_TB) $(CHECK_SRC) tb/i2s_to_spdif_golden.v rtl/spdif_tx.v rtl/datapath_ila.v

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

# ---- observation-only datapath ILA ----------------------------------------
ILA_TB  = tb/tb_datapath_ila.v
ILA_BIN = tb_datapath_ila

ILA_TX_TB  = tb/tb_spdif_tx_ila.v
ILA_TX_BIN = tb_spdif_tx_ila

sim_ila: $(BUILD)/$(ILA_BIN) $(BUILD)/$(ILA_TX_BIN)
	$(VVP) $(BUILD)/$(ILA_BIN)
	$(VVP) $(BUILD)/$(ILA_TX_BIN)

$(BUILD)/$(ILA_BIN): $(ILA_TB) rtl/datapath_ila.v | $(BUILD)
	$(IVERILOG) -g2012 -DSIM -o $@ $(ILA_TB) rtl/datapath_ila.v

$(BUILD)/$(ILA_TX_BIN): $(ILA_TX_TB) rtl/spdif_tx.v rtl/datapath_ila.v | $(BUILD)
	$(IVERILOG) -g2012 -DSIM -o $@ $(ILA_TX_TB) rtl/spdif_tx.v rtl/datapath_ila.v

$(BUILD)/$(DEBUG_BIN): $(DEBUG_TB) rtl/spdif_debug.v \
	rtl/spdif_rx_probe.v rtl/jitter_mon.v rtl/spdif_tx.v rtl/datapath_ila.v rtl/cdc_snapshot.v | $(BUILD)
	$(IVERILOG) -g2012 -DSIM -o $@ $(DEBUG_TB) rtl/spdif_debug.v \
		rtl/cdc_snapshot.v rtl/spdif_rx_probe.v rtl/jitter_mon.v rtl/spdif_tx.v rtl/datapath_ila.v

# ---- PEQ biquad unit self-check --------------------------------------------
PEQ_TB  = tb/tb_peq_biquad.v
PEQ_BIN = tb_peq_biquad
PEQ_STEREO_TB  = tb/tb_peq_stereo.v
PEQ_STEREO_BIN = tb_peq_stereo

sim_peq: $(BUILD)/$(PEQ_BIN) $(BUILD)/$(PEQ_STEREO_BIN)
	$(VVP) $(BUILD)/$(PEQ_BIN)
	$(VVP) $(BUILD)/$(PEQ_STEREO_BIN)

$(BUILD)/$(PEQ_BIN): $(PEQ_TB) rtl/peq_biquad.v | $(BUILD)
	$(IVERILOG) -g2012 -DSIM -o $@ $(PEQ_TB) rtl/peq_biquad.v

$(BUILD)/$(PEQ_STEREO_BIN): $(PEQ_STEREO_TB) rtl/peq_stereo.v rtl/peq_biquad.v | $(BUILD)
	$(IVERILOG) -g2012 -DSIM -o $@ $(PEQ_STEREO_TB) rtl/peq_stereo.v rtl/peq_biquad.v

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
	$(IVERILOG) -g2012 -DSIM -o $@ $^

# ---- JTAGG debug port (incl. auto-rotate scan) -----------------------------
JTAG_TB  = tb/tb_jtag_debug.v
JTAG_BIN = tb_jtag_debug

sim_jtag: $(BUILD)/$(JTAG_BIN)
	$(VVP) $(BUILD)/$(JTAG_BIN)

$(BUILD)/$(JTAG_BIN): $(JTAG_TB) rtl/jtag_debug.v | $(BUILD)
	$(IVERILOG) -g2012 -DSIM -o $@ $^

$(BUILD)/$(INPUT_MON_BIN): tb/tb_i2s_input_mon.v rtl/i2s_input_mon.v | $(BUILD)
	$(IVERILOG) -g2012 -DSIM -o $@ $^

$(BUILD)/$(READ_CTRL_BIN): tb/tb_fifo_read_ctrl.v rtl/fifo_read_ctrl.v | $(BUILD)
	$(IVERILOG) -g2012 -DSIM -o $@ $^

# ---- board-path integration self-check -------------------------------------
BOARD_TB  = tb/tb_i2s_spdif_fifo.v
BOARD_BIN = tb_i2s_spdif_fifo

sim_board: $(BUILD)/$(BOARD_BIN)
	$(VVP) $(BUILD)/$(BOARD_BIN)

$(BUILD)/$(BOARD_BIN): $(BOARD_TB) $(CHECK_SRC) rtl/spdif_tx.v rtl/datapath_ila.v rtl/i2s_rx.v rtl/fifo_async.v \
	rtl/i2s_spdif_fifo.v rtl/fs_detect.v rtl/i2s_activity_led.v rtl/i2s_input_mon.v rtl/fifo_read_ctrl.v \
	rtl/peq_biquad.v rtl/peq_stereo.v rtl/spdif_rx_probe.v | $(BUILD)
	$(IVERILOG) -g2012 -DSIM -o $@ $^

# ---- Verilator lint (P2/P3 hygiene; non-fail, baseline is current count) ---
# verilator --lint-only -Wall -DSIM over the board RTL.  Warnings are reported
# but do NOT fail the build; fix them incrementally and lower the count.
LINT_SRC = $(BOARD_SRC)

lint:
	verilator --lint-only -Wall -DSIM --Wno-fatal --top-module $(TOP) $(LINT_SRC) || true
	@verilator --lint-only -Wall -DSIM --Wno-fatal --top-module $(TOP) $(LINT_SRC) 2>&1 | grep -c '%Warning' | xargs -I{} echo "lint warnings: {}"

test: lint sim sim_ila sim_peq sim_clkmon sim_jitter sim_fs sim_dds

# ---- P3-2 (A) 24-bit capture -> top16 + PEQ + out16 + gain224 --------------
P32_TB  = tb/tb_p3_24bit_capture.v
P32_BIN = tb_p3_24bit_capture

sim_p3_2a: $(BUILD)/$(P32_BIN)
	$(VVP) $(BUILD)/$(P32_BIN)

$(BUILD)/$(P32_BIN): $(P32_TB) rtl/spdif_tx.v rtl/datapath_ila.v rtl/i2s_rx.v rtl/fifo_async.v \
	rtl/i2s_spdif_fifo.v rtl/fs_detect.v rtl/i2s_activity_led.v rtl/i2s_input_mon.v rtl/fifo_read_ctrl.v \
	rtl/peq_biquad.v rtl/peq_stereo.v rtl/fs_detect.v | $(BUILD)
	$(IVERILOG) -g2012 -DSIM -o $@ $^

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

$(BUILD)/$(DDS_BIN): $(DDS_TB) rtl/dds_sweep.v rtl/dds_lut_1024x16.hex | $(BUILD)
	$(IVERILOG) -g2012 -o $@ $(DDS_TB) rtl/dds_sweep.v

# ---- P2-1 CDC snapshot self-check ------------------------------------------
CDC_TB  = tb/tb_cdc_snapshot.v
CDC_BIN = tb_cdc_snapshot

sim_cdc: $(BUILD)/$(CDC_BIN)
	$(VVP) $(BUILD)/$(CDC_BIN)

$(BUILD)/$(CDC_BIN): $(CDC_TB) rtl/cdc_snapshot.v | $(BUILD)
	$(IVERILOG) -g2012 -DSIM -o $@ $^

# ---- jitter monitor self-check (board-only observation logic) ---------------
JITTER_TB  = tb/tb_jitter_mon.v
JITTER_BIN = tb_jitter_mon

sim_jitter: $(BUILD)/$(JITTER_BIN)
	$(VVP) $(BUILD)/$(JITTER_BIN)

$(BUILD)/$(JITTER_BIN): $(JITTER_TB) rtl/jitter_mon.v | $(BUILD)
	$(IVERILOG) -g2012 -DSIM -o $@ $(JITTER_TB) rtl/jitter_mon.v

# ---- 25 MHz reference frequency/stability monitor self-check ---------------
CLKMON_TB  = tb/tb_ref_stability_mon.v
CLKMON_BIN = tb_ref_stability_mon

sim_clkmon: $(BUILD)/$(CLKMON_BIN)
	$(VVP) $(BUILD)/$(CLKMON_BIN)

$(BUILD)/$(CLKMON_BIN): $(CLKMON_TB) rtl/ref_stability_mon.v rtl/cdc_snapshot.v | $(BUILD)
	$(IVERILOG) -g2012 -DSIM -o $@ $(CLKMON_TB) rtl/ref_stability_mon.v rtl/cdc_snapshot.v

# ---- Replay + VCD debug harness -------------------------------------------
# Examples:
#   make replay
#   make replay REPLAY_ARGS='+vectors=audio.hex +frames=200 +trigger=frame +trigger_frame=42'
REPLAY_TB  = tb/replay_tb.v
REPLAY_BIN = replay_tb
REPLAY_DEF = -DNUM_FRAMES=200

replay: $(BUILD)/$(REPLAY_BIN)
	$(VVP) $(BUILD)/$(REPLAY_BIN) +vcd=$(BUILD)/replay.vcd $(REPLAY_ARGS)

$(BUILD)/$(REPLAY_BIN): $(REPLAY_TB) $(CHECK_SRC) rtl/spdif_tx.v rtl/datapath_ila.v rtl/i2s_rx.v \
	rtl/fifo_async.v rtl/i2s_spdif_fifo.v rtl/fs_detect.v rtl/i2s_activity_led.v rtl/i2s_input_mon.v rtl/fifo_read_ctrl.v \
	rtl/peq_biquad.v rtl/peq_stereo.v | $(BUILD)
	$(IVERILOG) -g2012 -DSIM $(REPLAY_DEF) -o $@ $^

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
	program test-synth test-pnr test-bit test-flash test-sram clean sim_unit
