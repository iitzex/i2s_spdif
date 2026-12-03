# I2S -> S/PDIF for Colorlight i5 (LFE5U-25F-6BG381C)
# Board design: external I2S pass-through + S/PDIF output on d20.
#
# Layout: rtl/ board+IP RTL, tb/ testbenches, host/ JTAG python tools,
#         out/ all generated artifacts (removed by make clean).
#         (artifact dir must not be named "build/": that is the bitstream target)
#
# Usage:
#   make sim          - Core self-checking simulation (16-bit + 24-bit)
#   make sim_crosscheck - Golden i2s_to_spdif vs shared spdif_tx encoder
#   make sim_debug    - Board debug block self-check (channel packing + CDC)
#   make sim_peq      - PEQ unit checks (biquad + stereo pairing)
#   make sim_path     - Board path helper checks (input monitor + read ctrl)
#   make replay       - Replay I2S frames + VCD (REPLAY_ARGS=+vectors=...)
#   make synth        - Yosys synthesizability check of the IP core
#   make build        - Build top_i2s_spdif.bit (synth -> place & route -> pack)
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
LOADER   = openFPGALoader

RTL_CORE = rtl/i2s_to_spdif.v rtl/spdif_tx.v   # wrapper + single shared BMC encoder
TB       = tb/tb.v
CHECK_SRC = tb/bmc_check.v                     # test-only decoder, never in board build

TOP      = top_i2s_spdif
LPF      = pins_i5.lpf
BOARD_SRC = $(RTL_CORE) rtl/spdif_rx_probe.v rtl/$(TOP).v rtl/jtag_debug.v \
	rtl/fifo_async.v rtl/i2s_rx.v rtl/i2s_spdif_fifo.v rtl/i2s_input_mon.v \
	rtl/fifo_read_ctrl.v rtl/peq_biquad.v rtl/peq_stereo.v \
	rtl/jitter_mon.v rtl/sync_2ff.v rtl/spdif_debug.v rtl/cdc_snapshot.v

BUILD = out
JSON = $(BUILD)/$(TOP).json
CFG  = $(BUILD)/$(TOP)_out.config
BIT  = $(BUILD)/$(TOP).bit

LOADER_FLAGS = -c dirtyJtag --freq=6000000

all: sim

$(BUILD):
	mkdir -p $(BUILD)

# ---- IP core simulation / synthesis ----------------------------------------
# One compile rule per family; width/delay defines live in the variables below.
SIM_BINS = tb16 tb24 tb16d tb24d
CROSS_BINS = tbcross16 tbcross24 tbcross16d tbcross24d

DEFS_16  = -DAUDIO_WIDTH=16
DEFS_24  = -DAUDIO_WIDTH=24
DEFS_16d = -DAUDIO_WIDTH=16 -DI2S_DELAY=1
DEFS_24d = -DAUDIO_WIDTH=24 -DI2S_DELAY=1

CROSS_DEFS_16  = -DAUDIO_WIDTH=16 -DI2S_DELAY=0
CROSS_DEFS_24  = -DAUDIO_WIDTH=24 -DI2S_DELAY=0
CROSS_DEFS_16d = -DAUDIO_WIDTH=16 -DI2S_DELAY=1
CROSS_DEFS_24d = -DAUDIO_WIDTH=24 -DI2S_DELAY=1

sim: sim16 sim24 sim16d sim24d sim_board sim_cdc
	@echo "ALL SIMS PASS (16/24-bit, delay=0 and delay=1, board-path)"

sim16 sim24 sim16d sim24d: sim%: $(BUILD)/tb%
	$(VVP) $(BUILD)/tb$*

$(addprefix $(BUILD)/,$(SIM_BINS)): $(BUILD)/tb%: $(TB) $(RTL_CORE) $(CHECK_SRC) | $(BUILD)
	$(IVERILOG) -g2012 -DSIM -DNUM_FRAMES=200 $(DEFS_$*) -o $@ $(TB) $(RTL_CORE) $(CHECK_SRC)

# ---- encoder cross-check: original golden vs spdif_tx -----------------------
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

$(BUILD)/$(DEBUG_BIN): $(DEBUG_TB) rtl/spdif_debug.v rtl/sync_2ff.v \
	rtl/spdif_rx_probe.v rtl/jitter_mon.v rtl/spdif_tx.v | $(BUILD)
	$(IVERILOG) -g2012 -DSIM -o $@ $(DEBUG_TB) rtl/spdif_debug.v \
		rtl/sync_2ff.v rtl/cdc_snapshot.v rtl/spdif_rx_probe.v rtl/jitter_mon.v rtl/spdif_tx.v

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

$(BUILD)/$(INPUT_MON_BIN): tb/tb_i2s_input_mon.v rtl/i2s_input_mon.v | $(BUILD)
	$(IVERILOG) -g2012 -DSIM -o $@ $^

$(BUILD)/$(READ_CTRL_BIN): tb/tb_fifo_read_ctrl.v rtl/fifo_read_ctrl.v | $(BUILD)
	$(IVERILOG) -g2012 -DSIM -o $@ $^

# ---- board-path integration self-check -------------------------------------
BOARD_TB  = tb/tb_i2s_spdif_fifo.v
BOARD_BIN = tb_i2s_spdif_fifo

sim_board: $(BUILD)/$(BOARD_BIN)
	$(VVP) $(BUILD)/$(BOARD_BIN)

$(BUILD)/$(BOARD_BIN): $(BOARD_TB) $(RTL_CORE) rtl/i2s_rx.v rtl/fifo_async.v \
	rtl/i2s_spdif_fifo.v rtl/i2s_input_mon.v rtl/fifo_read_ctrl.v \
	rtl/peq_biquad.v rtl/peq_stereo.v rtl/spdif_rx_probe.v | $(BUILD)
	$(IVERILOG) -g2012 -DSIM -o $@ $^

# ---- Verilator lint (P2/P3 hygiene; non-fail, baseline is current count) ---
# verilator --lint-only -Wall -DSIM over the board RTL.  Warnings are reported
# but do NOT fail the build; fix them incrementally and lower the count.
LINT_SRC = $(BOARD_SRC)

lint:
	verilator --lint-only -Wall -DSIM --Wno-fatal --top-module $(TOP) $(LINT_SRC) || true
	@verilator --lint-only -Wall -DSIM --Wno-fatal --top-module $(TOP) $(LINT_SRC) 2>&1 | grep -c '%Warning' | xargs -I{} echo "lint warnings: {}"

# ---- P3-2 (A) 24-bit capture -> top16 + PEQ + out16 + gain224 --------------
P32_TB  = tb/tb_p3_24bit_capture.v
P32_BIN = tb_p3_24bit_capture

sim_p3_2a: $(BUILD)/$(P32_BIN)
	$(VVP) $(BUILD)/$(P32_BIN)

$(BUILD)/$(P32_BIN): $(P32_TB) $(RTL_CORE) rtl/i2s_rx.v rtl/fifo_async.v \
	rtl/i2s_spdif_fifo.v rtl/i2s_input_mon.v rtl/fifo_read_ctrl.v \
	rtl/peq_biquad.v rtl/peq_stereo.v | $(BUILD)
	$(IVERILOG) -g2012 -DSIM -o $@ $^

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

# ---- Replay + VCD debug harness -------------------------------------------
# Examples:
#   make replay
#   make replay REPLAY_ARGS='+vectors=audio.hex +frames=200 +trigger=frame +trigger_frame=42'
REPLAY_TB  = tb/replay_tb.v
REPLAY_BIN = replay_tb
REPLAY_DEF = -DAUDIO_WIDTH=16 -DI2S_DELAY=1 -DNUM_FRAMES=200

replay: $(BUILD)/$(REPLAY_BIN)
	$(VVP) $(BUILD)/$(REPLAY_BIN) +vcd=$(BUILD)/replay.vcd $(REPLAY_ARGS)

$(BUILD)/$(REPLAY_BIN): $(REPLAY_TB) $(RTL_CORE) $(CHECK_SRC) | $(BUILD)
	$(IVERILOG) -g2012 -DSIM $(REPLAY_DEF) -o $@ $(REPLAY_TB) $(RTL_CORE) $(CHECK_SRC)

synth:
	$(YOSYS) -p "read_verilog $(RTL_CORE); hierarchy -top i2s_to_spdif; synth -top i2s_to_spdif"

# ---- Board bitstream --------------------------------------------------------

synth-board: $(JSON)

$(JSON): $(BOARD_SRC) | $(BUILD)
	$(YOSYS) -p "read_verilog $(BOARD_SRC); synth_ecp5 -top $(TOP) -json $@"

pnr: $(CFG)

$(CFG): $(JSON) $(LPF)
	$(NEXTPNR) --25k --package CABGA381 --speed 6 --json $(JSON) \
		--textcfg $@ --lpf $(LPF)

build: $(BIT)

$(BIT): $(CFG)
	$(ECPPACK) --compress $(CFG) $@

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
test-sram: sram

# Compiled unit-testbench binaries (build commands live in the unit TB scripts)
# Note: do NOT list "tb" here - tb/ is now the testbench source directory.
UNIT_BINS = tb_spdif_tx tb_i2s_rx tb_fifo_async

clean:
	rm -rf $(BUILD) __pycache__
	rm -f $(UNIT_BINS) *.vcd replay_trigger.txt

sim_unit:
	@echo "Unit testbenches: $(UNIT_BINS), sim_unit_rx_probe_tb, sim_unit_sine_tb"
.PHONY: all sim sim16 sim24 sim16d sim24d sim_crosscheck cross16 cross24 cross16d cross24d sim_debug sim_jitter sim_peq sim_path replay synth synth-board pnr build flash sram \
	program test-synth test-pnr test-bit test-flash test-sram clean sim_unit
