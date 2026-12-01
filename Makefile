# I2S -> S/PDIF for Colorlight i5 (LFE5U-25F-6BG381C)
# Board design: external I2S pass-through + S/PDIF output on d20.
#
# Usage:
#   make sim          - Core self-checking simulation (16-bit + 24-bit)
#   make sim_crosscheck - Golden i2s_to_spdif vs shared spdif_tx encoder
#   make sim_debug    - Board debug block self-check (channel packing + CDC)
#   make replay       - Replay I2S frames + VCD (REPLAY_ARGS=+vectors=...)
#   make synth        - Yosys synthesizability check of the IP core
#   make build        - Build top_i2s_spdif.bit (synth -> place & route -> pack)
#   make flash        - Build and write the bitstream to SPI flash (verify)
#   make sram         - Build and load the bitstream to SRAM only
#   make clean        - Remove generated files
#
# Old target names (test-synth / test-pnr / test-bit / test-flash / test-sram)
# are kept as aliases.

IVERILOG = iverilog
VVP      = vvp
YOSYS    = yosys
NEXTPNR  = nextpnr-ecp5
ECPPACK  = ecppack
LOADER   = openFPGALoader

RTL_CORE = i2s_to_spdif.v spdif_tx.v   # wrapper + single shared BMC encoder
TB       = tb.v

TOP      = top_i2s_spdif
LPF      = pins_i5.lpf
BOARD_SRC = $(RTL_CORE) spdif_rx_probe.v $(TOP).v jtag_debug.v \
	fifo_async.v i2s_rx.v i2s_spdif_fifo.v jitter_mon.v \
	sync_2ff.v spdif_debug.v

JSON = $(TOP).json
CFG  = $(TOP)_out.config
BIT  = $(TOP).bit

LOADER_FLAGS = -c dirtyJtag --freq=6000000

all: sim

# ---- IP core simulation / synthesis ----------------------------------------

sim: sim16 sim24 sim16d sim24d
	@echo "ALL SIMS PASS (16/24-bit, delay=0 and delay=1)"

sim16: tb16
	$(VVP) ./tb16

sim24: tb24
	$(VVP) ./tb24

sim16d: tb16d
	$(VVP) ./tb16d

sim24d: tb24d
	$(VVP) ./tb24d

# ---- encoder cross-check: i2s_to_spdif (golden) vs spdif_tx -----------------
CROSS_TB = tb_spdif_crosscheck.v

sim_crosscheck: cross16 cross24 cross16d cross24d
	@echo "ALL CROSSCHECKS PASS (16/24-bit, delay=0 and delay=1)"

cross16: tbcross16
	$(VVP) ./tbcross16

cross24: tbcross24
	$(VVP) ./tbcross24

cross16d: tbcross16d
	$(VVP) ./tbcross16d

cross24d: tbcross24d
	$(VVP) ./tbcross24d

tbcross16: $(CROSS_TB) i2s_to_spdif_golden.v spdif_tx.v
	$(IVERILOG) -g2012 -DAUDIO_WIDTH=16 -DNUM_FRAMES=100 -DI2S_DELAY=0 \
		-o $@ $(CROSS_TB) i2s_to_spdif_golden.v spdif_tx.v

tbcross24: $(CROSS_TB) i2s_to_spdif_golden.v spdif_tx.v
	$(IVERILOG) -g2012 -DAUDIO_WIDTH=24 -DNUM_FRAMES=100 -DI2S_DELAY=0 \
		-o $@ $(CROSS_TB) i2s_to_spdif_golden.v spdif_tx.v

tbcross16d: $(CROSS_TB) i2s_to_spdif_golden.v spdif_tx.v
	$(IVERILOG) -g2012 -DAUDIO_WIDTH=16 -DNUM_FRAMES=100 -DI2S_DELAY=1 \
		-o $@ $(CROSS_TB) i2s_to_spdif_golden.v spdif_tx.v

tbcross24d: $(CROSS_TB) i2s_to_spdif_golden.v spdif_tx.v
	$(IVERILOG) -g2012 -DAUDIO_WIDTH=24 -DNUM_FRAMES=100 -DI2S_DELAY=1 \
		-o $@ $(CROSS_TB) i2s_to_spdif_golden.v spdif_tx.v

# ---- board debug block self-check ------------------------------------------
DEBUG_TB  = tb_spdif_debug.v
DEBUG_BIN = tb_spdif_debug

sim_debug: $(DEBUG_BIN)
	$(VVP) ./$(DEBUG_BIN)

$(DEBUG_BIN): $(DEBUG_TB) spdif_debug.v sync_2ff.v spdif_rx_probe.v \
	jitter_mon.v spdif_tx.v
	$(IVERILOG) -g2012 -DSIM -o $@ $(DEBUG_TB) spdif_debug.v sync_2ff.v \
		spdif_rx_probe.v jitter_mon.v spdif_tx.v

# ---- jitter monitor self-check (board-only observation logic) ---------------
JITTER_TB  = tb_jitter_mon.v
JITTER_BIN = tb_jitter_mon

sim_jitter: $(JITTER_BIN)
	$(VVP) ./$(JITTER_BIN)

$(JITTER_BIN): $(JITTER_TB) jitter_mon.v
	$(IVERILOG) -g2012 -DSIM -o $@ $(JITTER_TB) jitter_mon.v

tb16: $(TB) $(RTL_CORE)
	$(IVERILOG) -g2012 -DAUDIO_WIDTH=16 -DNUM_FRAMES=200 -DSIM -o $@ $(TB) $(RTL_CORE)

tb24: $(TB) $(RTL_CORE)
	$(IVERILOG) -g2012 -DAUDIO_WIDTH=24 -DNUM_FRAMES=200 -DSIM -o $@ $(TB) $(RTL_CORE)

tb16d: $(TB) $(RTL_CORE)
	$(IVERILOG) -g2012 -DAUDIO_WIDTH=16 -DI2S_DELAY=1 -DNUM_FRAMES=200 -DSIM -o $@ $(TB) $(RTL_CORE)

tb24d: $(TB) $(RTL_CORE)
	$(IVERILOG) -g2012 -DAUDIO_WIDTH=24 -DI2S_DELAY=1 -DNUM_FRAMES=200 -DSIM -o $@ $(TB) $(RTL_CORE)

# ---- Replay + VCD debug harness -------------------------------------------
# Examples:
#   make replay
#   make replay REPLAY_ARGS='+vectors=audio.hex +frames=200 +trigger=frame +trigger_frame=42'
REPLAY_TB  = replay_tb.v
REPLAY_BIN = replay_tb
REPLAY_DEF = -DAUDIO_WIDTH=16 -DI2S_DELAY=1 -DNUM_FRAMES=200

replay: $(REPLAY_BIN)
	$(VVP) ./$(REPLAY_BIN) $(REPLAY_ARGS)

$(REPLAY_BIN): $(REPLAY_TB) $(RTL_CORE)
	$(IVERILOG) -g2012 -DSIM $(REPLAY_DEF) -o $@ $(REPLAY_TB) $(RTL_CORE)

synth:
	$(YOSYS) -p "read_verilog $(RTL_CORE); hierarchy -top i2s_to_spdif; synth -top i2s_to_spdif"

# ---- Board bitstream --------------------------------------------------------

synth-board: $(JSON)

$(JSON): $(BOARD_SRC)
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

clean:
	rm -f tb16 tb24 tb16d tb24d tbcross16 tbcross24 tbcross16d tbcross24d \
		$(JITTER_BIN) $(DEBUG_BIN) $(REPLAY_BIN) *.vcd replay_trigger.txt
	rm -f $(JSON) $(CFG) $(BIT)

.PHONY: all sim sim16 sim24 sim16d sim24d sim_crosscheck cross16 cross24 cross16d cross24d sim_debug sim_jitter replay synth synth-board pnr build flash sram \
	program test-synth test-pnr test-bit test-flash test-sram clean
