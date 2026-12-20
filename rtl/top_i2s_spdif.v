// I2S external-signal pass-through + S/PDIF output for Colorlight i5
// (LFE5U-25F-6BG381C)
// ----------------------------------------------------------------------------
// All four I2S signals come from external pins and are driven straight out:
//
//   mclk  : input MCLK  -> output MCLK_P  (22.4 MHz = 512*Fs)
//   bclk  : input BCLK  -> output BCLK_P  (2.9 MHz = 64*Fs)
//   fsclk : input LRCK  -> output LRCK_P  (44.1 kHz = Fs)
//   data  : input DATA  -> output DIN_P
//
// The same external I2S signals also feed the audio path:
//   b1 = bclk (64*Fs), d2 = lrck, a3 = i2s_data
//   Standard I2S: the MSB appears one BCLK after the LRCK edge (I2S_DELAY=1).
//   mclk (mclk) is 512*Fs (22.4 MHz), divided by 4 for core_clk = 128*Fs.
//   spdif_out -> SPDIF_OUT pad D20 (BMC encoded S/PDIF), retimed in the PIO
//   output register.
//
// Observation logic is isolated in spdif_debug.v. debug logic isolated.
// ----------------------------------------------------------------------------
`timescale 1ns / 1ps

module top_i2s_spdif #(
    parameter CORE_CLK_DIV = 4,     // MCLK/Fs: 1=128, 2=256, 4=512
    // MEASURE builds: `make build MEASURE=1` sets TEST_TONE=1 (yosys chparam)
    // and replaces the I2S stream at the PEQ input with the auto-sweeping
    // test tone.  Normal builds: 0, DDS logic folds away.
    parameter TEST_TONE = 0
) (
    input  wire MCLK,  // external MCLK  (22.4 MHz)
    input  wire BCLK,  // external bclk  (2.9 MHz)
    input  wire LRCK,  // external fsclk / LRCK (44.1 kHz)
    input  wire DATA,  // external data
    input  wire CLK25, // board 25 MHz oscillator (Fs-detection reference)

    output wire LRCK_P,   // fsclk passthrough
    output wire BCLK_P,   // bclk passthrough
    output wire DIN_P,    // data passthrough
    output wire MCLK_P,   // mclk passthrough
    output wire SPDIF_OUT,   // spdif_out (pad D20)
    output wire led_n  // Colorlight i5 user LED on U16, active low
);

    localparam FIFO_ADDR_W = 11;
    localparam FIFO_MIDPOINT = (1 << (FIFO_ADDR_W - 1));

    // ---- direct pass-through ----------------------------------------------
    assign MCLK_P = MCLK;   // MCLK  pass-through
    assign LRCK_P = LRCK;   // fsclk pass-through
    assign BCLK_P = BCLK;   // bclk  pass-through
    assign DIN_P  = DATA;   // data  pass-through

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
    wire [31:0] dbg_gap;
    wire [7:0]  dbg_core;
    wire [15:0] dbg_packed_sample;
    wire [3:0]  dbg_peq_clip;
    wire [23:0] dbg_peq_clip_cnt;
    wire [FIFO_ADDR_W:0] dbg_fifo_level;
    wire [FIFO_ADDR_W:0] dbg_fifo_min;
    wire [FIFO_ADDR_W:0] dbg_fifo_max;

    i2s_spdif_fifo #(
        .AUDIO_WIDTH(24),   // external I2S source is 24-bit in a 32-BCLK slot
        .I2S_DELAY(1),      // standard I2S: MSB one BCLK after LRCK edge
        .FIFO_ADDR_W(FIFO_ADDR_W),   // 2048-sample async FIFO
        .VOLUME_GAIN_Q8(240), // 240/256=0.9375; zero-clip bound: 0.65*1.527*0.9375=0.930
        .FIFO_PREFILL_WORDS(FIFO_MIDPOINT),
        // 512 (was 0=sticky): a source Fs switch can transiently drain the
        // FIFO; with sticky prefill the level then never recovers (balanced
        // rates) and the pipeline runs with a 1-word buffer (zero jitter
        // margin, rd_und clicks).  Disarm below 512, re-arm at 1024.
        .FIFO_UNDERFILL_WORDS(512),
        .TEST_TONE(TEST_TONE)
    ) u_spdif_fifo (
        .core_clk(core_clk),
        .core_reset_n(reset_n),
        .clk25(CLK25),
        .bclk(BCLK),
        .lrck(LRCK),
        .i2s_data(DATA),
        // debug bypass inputs must be tied explicitly: an unconnected input
        // is z, and the z would poison fifo_read_ctrl.ready (no port-default
        // semantics in Verilog).
        .fifo_bypass(1'b0),
        .peq_bypass(1'b0),
        .spdif_out(spdif_out),
        // not observed at top level; unused_* names are verilator-exempt
        .fifo_full(unused_fifo_full),
        .fifo_empty(unused_fifo_empty),
        .fifo_rd_valid(unused_fifo_rd_valid),
        .dbg_bclk(dbg_bclk),
        .dbg_core(dbg_core),
        .dbg_packed_sample(dbg_packed_sample),
        .dbg_peq_clip(dbg_peq_clip),
        .dbg_peq_clip_cnt(dbg_peq_clip_cnt),
        .dbg_gap(dbg_gap),
        .dbg_fifo_level(dbg_fifo_level),
        .dbg_fifo_min(dbg_fifo_min),
        .dbg_fifo_max(dbg_fifo_max),
        .dbg_fs(dbg_fs),
        .dbg_tone(dbg_tone),
        .ila_sample_valid(ila_sample_valid),
        .ila_sample_data(ila_sample_data),
        .ila_trigger(ila_trigger),
        .peq_clip_ev(peq_clip_ev),
        .busy(peq_busy),
        .coef_defaults(peq_coef_defaults),
        .coef_active(peq_coef_active),
        .coef_clr(peq_coef_clr),
        .led_n(led_n)
    );

    // Retimes SPDIF_OUT in the PIO output register. This adds exactly one core_clk
    // of latency to the already registered BMC stream; it does not change the
    // encoded sequence. syn_useioff is only a hint: the build log must confirm
    // that nextpnr really packed it into IOLOGIC.
    (* syn_useioff = 1 *)
    /* verilator lint_off PROCASSINIT */
    reg spdif_out_ioff = 1'b0;        // keeps SPDIF_OUT low through POR; no rst branch
    /* verilator lint_on PROCASSINIT */

    always @(posedge core_clk)
        spdif_out_ioff <= spdif_out;

    assign SPDIF_OUT = spdif_out_ioff;

    // ---- observation + JTAG debug -----------------------------------------
    // spdif_debug observes the net BEFORE the IOFF: an IOFF Q may not also
    // feed fabric logic, or nextpnr fails to pack spdif_out_ioff into IOLOGIC.
    wire [14*32-1:0] dbg_probes;   // spdif_debug produces 14 channels; all
                                   // reachable via JTAGG ER2 (7-bit index)
    wire [21:0] dbg_fs;            // clk25 domain: {detected, bank, period}
    wire [31:0] dbg_tone;          // core_clk: {2'b00, freq_idx, peak[23:0]}
    // (dbg_tone is undriven in normal builds; ch13 carries the loader dbg)
    wire        ila_sample_valid;
    wire [31:0] ila_sample_data;
    wire        ila_trigger;
    wire        peq_clip_ev;
    wire        peq_busy;
    wire [479:0] peq_coef_defaults;
    wire [479:0] peq_coef_active;
    wire        peq_coef_clr;
    wire [31:0] peq_coef_dbg;
    wire        peq_wr_toggle;   // ER2 handoff from the ILA (jtck shim)
    wire [6:0]  peq_wr_data;

    spdif_debug u_spdif_debug (
        .mclk(MCLK),
        .reset_e2_n(reset_e2_n),
        .sig_spdif(spdif_out),
        .sig_b1(BCLK),
        .core_clk(core_clk),
        .clk25(CLK25),
        .dbg_packed_sample(dbg_packed_sample),
        .dbg_bclk(dbg_bclk),
        .dbg_gap(dbg_gap),
        .dbg_core(dbg_core),
        .dbg_peq_clip(dbg_peq_clip),
        .dbg_peq_clip_cnt(dbg_peq_clip_cnt),
        .dbg_fifo_level(dbg_fifo_level),
        .dbg_fifo_min(dbg_fifo_min),
        .dbg_fifo_max(dbg_fifo_max),
        .dbg_fs(dbg_fs),
        .dbg_tone(TEST_TONE ? dbg_tone : peq_coef_dbg),  // TEMP: ch13 = sweep (MEASURE) or loader dbg
        .probes(dbg_probes)
    );

    // ecp5-JTAGG: single JTAGG instance, 14 probe channels plus
    // ILA_STATUS / ILA_DATA burst / ILA_STATUS2.  Channel probe map includes
    // Fs (ch12) and MEASURE tone peak (ch13).
    // BRAM ILA captures {flags, sf_data_tx} per subframe.  Trigger source is
    // software-selectable via an ER2 control write (see ecp5_jtagg_ila):
    // default 0 = underrun, 1 = PEQ clip event, 2 = immediate, 3 = full
    // window (capture_len = DEPTH).
    /* verilator lint_off PINCONNECTEMPTY */
    ecp5_jtagg_ila #(
        .CHANNELS(14), .DEPTH(512), .POST_LEN(128), .PRE_MIN(128)
    ) u_jtagg_ila (
        .probes(dbg_probes),
        .clk(core_clk),
        .reset_n(reset_n),
        .arm(1'b0),
        .capture_en(1'b1),
        .sample_valid(ila_sample_valid),
        .sample_data(ila_sample_data),
        .trigger(ila_trigger),
        .trig_alt(peq_clip_ev),
        .ila_triggered(),
        .ila_frozen(),
        .er2_wr_toggle_o(peq_wr_toggle),
        .er2_wdata_o(peq_wr_data)
    );
    /* verilator lint_on PINCONNECTEMPTY */

    // ---- runtime PEQ coefficient loader (P5.2) -----------------------------
    // ALL state lives in the core_clk domain; the jtck side is only the
    // toggle shim inside ecp5_jtagg_debug.  The loader sits at the top
    // level (placement-independent since the 2026-12-19 core_clk redesign)
    // and consumes the ER2 handoff exported by the ILA wrapper.
    /* verilator lint_off PINCONNECTEMPTY */
    peq_coef_load #(
        .N_BITS(480)
    ) u_peq_coef_load (
        .wr_toggle(peq_wr_toggle),
        .wr_data(peq_wr_data),
        .clk(core_clk),
        .reset_n(reset_n),
        .engine_busy(peq_busy),
        .sample_valid(ila_sample_valid),
        .defaults(peq_coef_defaults),
        .active(peq_coef_active),
        .clr_sticky(peq_coef_clr),
        .dbg(peq_coef_dbg)
    );
    /* verilator lint_on PINCONNECTEMPTY */

endmodule
