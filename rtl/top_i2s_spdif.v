// I2S external-signal pass-through + S/PDIF output for Colorlight i5
// (LFE5U-25F-6BG381C)
// ----------------------------------------------------------------------------
// All four I2S signals come from external pins and are driven straight out:
//
//   mclk  : input mclk  -> output n18  (22.4 MHz = 512*Fs)
//   bclk  : input b1  -> output k20  (2.9 MHz = 64*Fs)
//   fsclk : input d2  -> output g20  (44.1 kHz = Fs)
//   data  : input a3  -> output l20
//
// The same external I2S signals also feed the audio path:
//   b1 = bclk (64*Fs), d2 = lrck, a3 = i2s_data
//   Standard I2S: the MSB appears one BCLK after the LRCK edge (I2S_DELAY=1).
//   mclk (mclk) is 512*Fs (22.4 MHz), divided by 4 for core_clk = 128*Fs.
//   spdif_out -> d20 (BMC encoded S/PDIF), retimed in the PIO output register.
//
// Observation logic is isolated in spdif_debug.v. debug logic isolated.
// ----------------------------------------------------------------------------
`timescale 1ns / 1ps

module top_i2s_spdif #(
    parameter CORE_CLK_DIV = 4      // MCLK/Fs: 1=128, 2=256, 4=512
) (
    input  wire MCLK,  // external MCLK  (22.4 MHz)
    input  wire BCLK,  // external bclk  (2.9 MHz)
    input  wire LRCK,  // external fsclk / LRCK (44.1 kHz)
    input  wire DOUT,  // external data

    output wire g20,   // fsclk
    output wire k20,   // bclk
    output wire l20,   // data
    output wire n18,   // mclk
    output wire d20,   // spdif_out
    output wire led_n  // Colorlight i5 user LED on U16, active low
);

    localparam FIFO_ADDR_W = 11;
    localparam FIFO_MIDPOINT = (1 << (FIFO_ADDR_W - 1));

    // ---- direct pass-through ----------------------------------------------
    assign n18 = MCLK;   // MCLK  pass-through
    assign g20 = LRCK;   // fsclk pass-through
    assign k20 = BCLK;   // bclk  pass-through
    assign l20 = DOUT;   // data  pass-through

    // ---- core clock: MCLK / CORE_CLK_DIV -> 128*Fs ------------------------
    /* verilator lint_off PROCASSINIT */
    reg [1:0] div_cnt = 2'd0;   // POR counters: init IS the reset (no rst branch)
    /* verilator lint_on PROCASSINIT */
    always @(posedge MCLK)
        div_cnt <= div_cnt + 2'd1;
    wire core_clk = (CORE_CLK_DIV == 1) ? MCLK :
                    (CORE_CLK_DIV == 2) ? div_cnt[0] : div_cnt[1];

    // ---- power-on resets: one per clock domain -----------------------------
    /* verilator lint_off PROCASSINIT */
    reg [7:0] por = 8'd0;       // POR counter: init IS the reset
    /* verilator lint_on PROCASSINIT */
    always @(posedge core_clk) begin
        if (!(&por))
            por <= por + 8'd1;
    end
    wire reset_n = &por;        // core_clk domain (audio path)

    /* verilator lint_off PROCASSINIT */
    reg [7:0] por_e2 = 8'd0;    // POR counter: init IS the reset
    /* verilator lint_on PROCASSINIT */
    always @(posedge MCLK) begin
        if (!(&por_e2))
            por_e2 <= por_e2 + 8'd1;
    end
    // reset_e2_n is a synchronous POR-derived reset (glitch-free: &por_e2
    // deasserts exactly once).  It is used as async reset in jitter_mon and
    // sync elsewhere by design; mixed usage is intentional.
    /* verilator lint_off SYNCASYNCNET */
    wire reset_e2_n = &por_e2;  // mclk domain (observation only)
    /* verilator lint_on SYNCASYNCNET */

    // ---- audio path: I2S -> async BRAM FIFO -> S/PDIF ----------------------
    // unused_* outputs from u_spdif_fifo are verilator-exempt
    wire        unused_fifo_full;
    wire        unused_fifo_empty;
    wire        unused_fifo_rd_valid;
    wire spdif_out;
    wire [31:0] dbg_bclk;
    wire [7:0]  dbg_core;
    wire [15:0] dbg_packed_sample;
    wire [3:0]  dbg_peq_clip;
    wire [FIFO_ADDR_W:0] dbg_fifo_level;
    wire [FIFO_ADDR_W:0] dbg_fifo_min;
    wire [FIFO_ADDR_W:0] dbg_fifo_max;

    i2s_spdif_fifo #(
        .AUDIO_WIDTH(16),   // external I2S source is 16-bit
        .I2S_DELAY(1),      // standard I2S: MSB one BCLK after LRCK edge
        .FIFO_ADDR_W(FIFO_ADDR_W),   // 2048-sample async FIFO
        .VOLUME_GAIN_Q8(224), // 224/256=0.875 (3-bit, ~87.5%)
        .FIFO_PREFILL_WORDS(FIFO_MIDPOINT),
        .FIFO_UNDERFILL_WORDS(0)
    ) u_spdif_fifo (
        .core_clk(core_clk),
        .core_reset_n(reset_n),
        .bclk(BCLK),
        .lrck(LRCK),
        .i2s_data(DOUT),
        .spdif_out(spdif_out),
        // not observed at top level; unused_* names are verilator-exempt
        .fifo_full(unused_fifo_full),
        .fifo_empty(unused_fifo_empty),
        .fifo_rd_valid(unused_fifo_rd_valid),
        .dbg_bclk(dbg_bclk),
        .dbg_core(dbg_core),
        .dbg_packed_sample(dbg_packed_sample),
        .dbg_peq_clip(dbg_peq_clip),
        .dbg_fifo_level(dbg_fifo_level),
        .dbg_fifo_min(dbg_fifo_min),
        .dbg_fifo_max(dbg_fifo_max),
        .led_n(led_n)
    );

    // Retimes d20 in the PIO output register. This adds exactly one core_clk
    // of latency to the already registered BMC stream; it does not change the
    // encoded sequence. syn_useioff is only a hint: the build log must confirm
    // that nextpnr really packed it into IOLOGIC.
    (* syn_useioff = 1 *)
    /* verilator lint_off PROCASSINIT */
    reg d20_ioff = 1'b0;        // keeps d20 low through POR; no rst branch
    /* verilator lint_on PROCASSINIT */
    always @(posedge core_clk)
        d20_ioff <= spdif_out;

    assign d20 = d20_ioff;

    // ---- observation + JTAG debug -----------------------------------------
    // spdif_debug observes the net BEFORE the IOFF: an IOFF Q may not also
    // feed fabric logic, or nextpnr fails to pack d20_ioff into IOLOGIC.
    wire [10*32-1:0] dbg_probes;

    spdif_debug u_spdif_debug (
        .mclk(MCLK),
        .reset_e2_n(reset_e2_n),
        .sig_d20(spdif_out),
        .sig_b1(BCLK),
        .core_clk(core_clk),
        .dbg_packed_sample(dbg_packed_sample),
        .dbg_bclk(dbg_bclk),
        .dbg_core(dbg_core),
        .dbg_peq_clip(dbg_peq_clip),
        .dbg_fifo_level(dbg_fifo_level),
        .dbg_fifo_min(dbg_fifo_min),
        .dbg_fifo_max(dbg_fifo_max),
        .probes(dbg_probes)
    );

    jtag_debug #(.CHANNELS(10)) u_jtag_debug (
        .probes(dbg_probes)
    );

endmodule
