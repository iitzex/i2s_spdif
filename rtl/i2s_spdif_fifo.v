`default_nettype none
// Independent-clock I2S -> async BRAM FIFO -> parametric EQ -> S/PDIF.
// Output subframe rate is core_clk/64 (= 2*Fs, L and R interleave).
// Source Fs and output Fs must match
// on average for FIFO level not to drift; this is not sample-rate conversion.
//
// This module is wiring only: i2s_rx captures, fifo_async buffers, peq_stereo
// filters each channel, fifo_read_ctrl gates the start, and spdif_tx encodes.
// The diagnostic counters live in i2s_input_mon (bclk) and fifo_read_ctrl
// (core_clk) so both stay in a single clock domain.
`timescale 1ns / 1ps

module i2s_spdif_fifo #(
    parameter AUDIO_WIDTH = 16,
    parameter I2S_DELAY   = 1,
    parameter FIFO_ADDR_W = 15,
    parameter VOLUME_GAIN_Q8 = 230,
    parameter FIFO_PREFILL_WORDS = 32,
    parameter FIFO_UNDERFILL_WORDS = 8,
    parameter FIFO_BYPASS = 0,
    parameter PEQ_BYPASS = 0,
    // MEASURE builds only: replace the I2S sample stream at the PEQ input
    // with the auto-sweeping test tone (dds_sweep).  Normal builds leave
    // this 0 -- the DDS logic is inside a generate block and folds away.
    parameter TEST_TONE = 0,
    // TPDF dither at the final 24 -> 16 bit truncation (default on): two
    // independent uniform white sources summed give the triangular ±1 LSB16
    // distribution, decorrelating the quantization error of the last stage
    // (the PEQ's EF only covers its own 24-bit quantizer, not this one).
    parameter TPDF_DITHER = 1
)(
    input  wire core_clk,
    input  wire core_reset_n,
    input  wire clk25,        // board 25 MHz reference (Fs detection)
    input  wire bclk,
    input  wire lrck,
    input  wire i2s_data,
    // staged debug bypass; not full FIFO removal, not CDC bypass
    input  wire fifo_bypass,
    input  wire peq_bypass,
    output wire spdif_out,
    output wire fifo_full,
    output wire fifo_empty,
    output wire fifo_rd_valid,
    // temporary JTAG diagnostics, grouped by their source clock domain
    output wire [31:0] dbg_bclk,          // bclk: {tag, peak, clip, drop, jump}
    output wire [7:0]  dbg_core,          // core_clk: {out_clip, rd_und}
    output wire [15:0] dbg_packed_sample, // core_clk: packed payload observation
    output wire [3:0]  dbg_peq_clip,      // core_clk: PEQ saturation count (max ch)
    output wire [23:0] dbg_peq_clip_cnt,  // core_clk: free-running PEQ clip events
    output wire [21:0] dbg_fs,            // clk25 domain: {detected, bank, period[19:0]}
    output wire [31:0] dbg_tone,          // core_clk: {2'b00, freq_idx[5:0], peak[23:0]}
    // bclk: {tag, gap_sat, gap_max}; did the source stop feeding words?
    output wire [31:0] dbg_gap,
    // P2-2 FIFO level telemetry (core_clk)
    output wire [FIFO_ADDR_W:0] dbg_fifo_level,
    output wire [FIFO_ADDR_W:0] dbg_fifo_min,
    output wire [FIFO_ADDR_W:0] dbg_fifo_max,
    // ILA sample interface from spdif_tx (core_clk), for ecp5_jtagg_ila
    output wire ila_sample_valid,
    output wire [31:0] ila_sample_data,
    output wire ila_trigger,
    // one-cycle pulse per PEQ saturation event (ILA alt trigger source)
    output wire peq_clip_ev,
    // runtime PEQ coefficients: busy OUT (engine handoff), defaults OUT
    // (compiled constants), active/clr IN (the committed image)
    output wire               busy,
    output wire [479:0]       coef_defaults,
    // default = all bands transparent bypass (b0=1.0): JTAG-less
    // instantiations (tests) run unfiltered
    // (no SV port defaults: .v must parse as Verilog-2005 for verilator;
    //  instantiations tie coef_active={4{120'h008000}}, coef_clr=1'b0 for bypass)
    input  wire [479:0]       coef_active,
    input  wire               coef_clr,
    output wire led_n
);

    // BCLK-domain reset for independent input clock.
    /* verilator lint_off PROCASSINIT */
    reg [7:0] wpor = 8'd0;   // POR counter: no reset branch, init IS the reset
    /* verilator lint_on PROCASSINIT */

    always @(posedge bclk) begin
        if (!(&wpor))
            wpor <= wpor + 8'd1;
    end
    wire wrst_n = &wpor;

    wire wr_en;
    wire [AUDIO_WIDTH-1:0] wr_data;
    wire wr_channel;

    // ---- Fs detection (P3-1) ------------------------------------------------
    // Classify the source sample rate against the independent 25 MHz board
    // oscillator and bank-select the PEQ coefficients.  Keep-last-bank on
    // detection loss; PEQ state is cleared inside peq_stereo on a bank change.
    /* verilator lint_off PROCASSINIT */
    reg [7:0] por25 = 8'd0;   // clk25-domain POR: init IS the reset
    /* verilator lint_on PROCASSINIT */
    always @(posedge clk25) begin
        if (!(&por25))
            por25 <= por25 + 8'd1;
    end
    wire rst25_n = &por25;

    wire        fs_bank, fs_detected;
    wire [19:0] fs_raw;
    fs_detect u_fs_detect (
        .clk25(clk25),
        .reset_n(rst25_n),
        .lrck(lrck),
        .bank(fs_bank),
        .detected(fs_detected),
        .fs_raw(fs_raw)
    );
    assign dbg_fs = {fs_detected, fs_bank, fs_raw};

    // bank into the core_clk domain: rare-changing single bit, 2FF is enough.
    /* verilator lint_off PROCASSINIT */
    reg bank_meta = 1'b0, bank_sync = 1'b0;
    /* verilator lint_on PROCASSINIT */
    always @(posedge core_clk) begin
        bank_meta <= fs_bank;
        bank_sync <= bank_meta;
    end

    i2s_rx #(
        .AUDIO_WIDTH(AUDIO_WIDTH),
        .I2S_DELAY(I2S_DELAY)
    ) u_rx (
        .bclk(bclk),
        .wrst_n(wrst_n),
        .lrck(lrck),
        .i2s_data(i2s_data),
        .wr_en(wr_en),
        .wr_data(wr_data),
        .wr_channel(wr_channel)
    );

    // FIFO carries the real per-word channel alongside the 24-bit MSB-aligned
    // sample: 25-bit {wr_channel, sample24}.  i2s_rx already produces
    // wr_channel (0=left, 1=right); it is no longer discarded, so channel is
    // not inferred from strobe parity.
    //
    // P3-2B: the PEQ always runs 24-bit.  A 16-bit capture is MSB-aligned
    // into 24 bits ({data, 8'b0}), so for 16-bit sources the low padding bits
    // are zeros and the 16->24 alignment is lossless; the 24->16 truncation
    // happens only AFTER the PEQ (see sample_tx16 below). Board depth is
    // 2048x25 (three ECP5 DP16KD blocks).
    wire [23:0] sample24;
    generate
        if (AUDIO_WIDTH == 24) begin : g_w24
            assign sample24 = wr_data;
        end else begin : g_w16
            assign sample24 = {wr_data[15:0], 8'b0};
        end
    endgenerate
    // monitor view (peak/clip/jump stats): top-16 of the captured sample,
    // identical semantics to the pre-P3-2B 16-bit path.
    wire [15:0] fifo_wr16 = sample24[23:8];
    wire [24:0] fifo_rd_data;
    wire sample_pop;
    wire [23:0] fifo_rd24 = fifo_rd_data[23:0];
    wire        fifo_rd_ch = fifo_rd_data[24];
    wire [FIFO_ADDR_W:0] fifo_rd_level;


    fifo_async #(
        .WIDTH(25),
        .ADDR_W(FIFO_ADDR_W)
    ) u_fifo (
        .wclk(bclk),
        .wrst_n(wrst_n),
        .wr_en(wr_en && !fifo_full),
        .wr_data({wr_channel, sample24}),
        .full(fifo_full),
        .rclk(core_clk),
        .rrst_n(core_reset_n),
        .rd_en(sample_pop),
        .rd_data(fifo_rd_data),
        .rd_valid(fifo_rd_valid),
        .empty(fifo_empty),
        .rd_level(fifo_rd_level)
    );
    // spdif_tx generates the subframe pacing strobe on its sample_pop output;
    // it is the FIFO read enable AND the per-word valid for every core_clk
    // sink, so sample_ch_out stays aligned with the word on sample_out.
    // (A registered copy here would deskew the channel bit from the sample.)

    // ---- BCLK-domain input statistics --------------------------------------
    wire [15:0] in_peak_pos;
    wire [3:0]  in_clip_sat;
    wire [3:0]  wr_drop_sat;
    wire [3:0]  in_jump_sat;
    wire [7:0]  wr_gap_sat;
    wire [15:0] wr_gap_max;

    i2s_input_mon u_input_mon (
        .bclk(bclk),
        .reset_n(wrst_n),
        .wr_en(wr_en),
        .sample(fifo_wr16),
        .fifo_full(fifo_full),
        .peak_pos(in_peak_pos),
        .clip_sat(in_clip_sat),
        .drop_sat(wr_drop_sat),
        .jump_sat(in_jump_sat),
        .gap_sat(wr_gap_sat),
        .gap_max(wr_gap_max)
    );

    i2s_activity_led u_activity_led (
        .core_clk(core_clk),
        .reset_n(core_reset_n),
        .sample_clk(bclk),
        .sample_reset_n(wrst_n),
        .sample_valid(wr_en),
        .sample(fifo_wr16),
        .led_n(led_n)
    );

    // PEQ output (declared BEFORE g_tone: the peak detector inside g_tone
    // references it, and generate-scope forward references bind wrongly).
    wire signed [23:0] sample_peq_out;
    wire               sample_peq_ch;

    // ---- PEQ input mux (MEASURE builds): test tone replaces I2S stream ----
    // The tone sweeps 100 Hz..12 kHz; peak/freq_idx go out on dbg_tone.  In
    // normal builds TEST_TONE=0 folds this away entirely.
    wire signed [23:0] peq_sample_in;
    generate
        if (TEST_TONE != 0) begin : g_tone
            wire signed [23:0] dds_sample;
            wire [5:0]  dds_idx;
            wire        dds_tick;
            dds_sweep u_dds (
                .clk(core_clk),
                .reset_n(core_reset_n),
                .sample_valid(sample_pop),
                .bank(bank_sync),
                .sample_out(dds_sample),
                .done_idx(dds_idx),
                .window_tick(dds_tick)
            );
            assign peq_sample_in = dds_sample;

            // Peak detector on the PEQ OUTPUT (not the DDS output -- that
            // would just report the constant input amplitude).  One 24-bit
            // window per frequency; the first TONE_SETTLE samples after each
            // window_tick are skipped (biquad transient at the step
            // boundary).  (done_idx, peak_pub) is a completed pair, stable
            // for a whole window -- unambiguous for a slow JTAG reader.
            localparam integer TONE_SETTLE = 256;
            reg [23:0] peak_acc, peak_pub;
            reg [10:0] settle_cnt;
            wire signed [23:0] peq_mag = sample_peq_out[23] ? -sample_peq_out
                                                            : sample_peq_out;
            wire [23:0] acc_next = (peq_mag > peak_acc) ? peq_mag : peak_acc;
            // NOTE: window_tick pulses one cycle AFTER the window's final
            // sample_pop (it is registered in dds_sweep), and sample_pop is a
            // 1-cycle strobe -- so the tick cycle itself has sample_pop=0 and
            // the tick MUST be handled outside the sample_pop branch.
            always @(posedge core_clk) begin
                if (!core_reset_n) begin
                    peak_acc   <= 24'd0;
                    peak_pub   <= 24'd0;
                    settle_cnt <= 11'd0;
                end else if (dds_tick) begin
                    // sample_peq_out still holds the window's final output
                    peak_pub   <= acc_next;
                    peak_acc   <= 24'd0;
                    settle_cnt <= 11'd0;
                end else if (sample_pop) begin
                    if (settle_cnt >= TONE_SETTLE)
                        peak_acc <= acc_next;
                    if (settle_cnt <= TONE_SETTLE)
                        settle_cnt <= settle_cnt + 11'd1;
                end
            end
            // after each tick, (dds_idx, peak_pub) is the completed window's
            // pair and stays stable for the whole next window
            assign dbg_tone = {2'b00, dds_idx, peak_pub};
        end else begin : g_no_tone
            assign peq_sample_in = fifo_rd24;
            assign dbg_tone = 32'd0;
        end
    endgenerate

    // ---- parametric EQ between the async FIFO and the S/PDIF encoder ------
    // sample_pop fires once per subframe, so the FIFO stream is interleaved
    // stereo: each channel is 44.1 kHz, but the strobe is 88.2 kHz.  A single
    // shared biquad advanced on every strobe would tune as if Fs were doubled
    // (the +3 dB point moves to 2 kHz), so use one state per channel.  The
    // output is registered and stable for the whole subframe slot that
    // spdif_tx latches at start_tx.
    wire [3:0]         peq_clip;
    // peq_clip_ev is an output port (declared above); it drives peq_clip_cnt
    // below and the top-level ILA alt-trigger source.

    peq_stereo u_peq (
        .clk(core_clk),
        .reset_n(core_reset_n),
        .sample_valid(sample_pop),
        .sample_ch(fifo_rd_ch),
        .peq_bypass(peq_bypass || (PEQ_BYPASS != 0)),
        .bank(bank_sync),
        .busy(busy),
        .coef_defaults(coef_defaults),
        .coef_active(coef_active),
        .coef_clr(coef_clr),
        .sample_in(peq_sample_in),
        .sample_out(sample_peq_out),
        .sample_ch_out(sample_peq_ch),
        .dbg_peq_clip(peq_clip),
        .clip_ev(peq_clip_ev)
    );

    // Free-running PEQ clip-event counter (JTAG ch11). Unlike the 4-bit
    // saturating dbg_peq_clip, this keeps counting past 15 events.
    /* verilator lint_off PROCASSINIT */
    reg [23:0] peq_clip_cnt = 24'd0;
    /* verilator lint_on PROCASSINIT */

    always @(posedge core_clk) begin
        if (core_reset_n && peq_clip_ev)
            peq_clip_cnt <= peq_clip_cnt + 24'd1;
    end
    assign dbg_peq_clip_cnt = peq_clip_cnt;

    // ---- core-domain bootstrap gate and read statistics --------------------
    // Read/write rates are nearly equal, so at POR the FIFO is empty and
    // spdif_tx holds its line at the first subframe boundary. Hold transmit
    // until the configured startup waterline is reached.
    wire fifo_ready;
    wire [3:0] rd_und_sat;
    wire       tx_underrun;
    wire [FIFO_ADDR_W:0] level_min;
    wire [FIFO_ADDR_W:0] level_max;

    fifo_read_ctrl #(
        .ADDR_W(FIFO_ADDR_W),
        .PREFILL_WORDS(FIFO_PREFILL_WORDS),
        .UNDERFILL_WORDS(FIFO_UNDERFILL_WORDS)
    ) u_read_ctrl (
        .clk(core_clk),
        .reset_n(core_reset_n),
        .rd_valid(fifo_rd_valid),
        .tx_underrun(tx_underrun),
        .rd_level(fifo_rd_level),
        .bypass(fifo_bypass || (FIFO_BYPASS != 0)),
        .ready(fifo_ready),
        .underrun_sat(rd_und_sat),
        .level_min(level_min),
        .level_max(level_max)
    );

    /* verilator lint_off UNUSEDSIGNAL */
    wire [31:0] dbg_out_clip;   // only [3:0] carried to dbg_core; rest is diagnostic headroom
    /* verilator lint_on UNUSEDSIGNAL */

    // 24 -> 16 bit AFTER the PEQ (P3-2B): round-to-nearest with saturation.
    // The 25-bit intermediate absorbs the +128 rounding add at +full scale,
    // so the wrap seen at 24-bit overflow cannot happen.  This keeps the
    // PEQ's EF DC accuracy (a plain truncation would add a -0.5 LSB bias).
    //
    // TPDF_DITHER: two 16-bit maximal LFSRs (distinct seeds, so independent
    // sequences) contribute one uniform [0, 1) LSB16 each; the sum minus
    // 1 LSB16 is the triangular +-1 LSB16 dither, added before the rounding
    // add.  Peak |dither| = 255 in 24-bit LSB units, and the existing 25-bit
    // intermediate absorbs it at full scale (8388607 + 128 + 255 < 2^24).
    /* verilator lint_off PROCASSINIT */
    reg [15:0] dith_lfsr0 = 16'hACE1;
    reg [15:0] dith_lfsr1 = 16'h1D87;
    /* verilator lint_on PROCASSINIT */
    wire dith_fb0 = dith_lfsr0[15] ^ dith_lfsr0[13] ^ dith_lfsr0[12] ^ dith_lfsr0[10];
    wire dith_fb1 = dith_lfsr1[15] ^ dith_lfsr1[13] ^ dith_lfsr1[12] ^ dith_lfsr1[10];
    always @(posedge core_clk) begin
        if (core_reset_n) begin
            dith_lfsr0 <= {dith_lfsr0[14:0], dith_fb0};
            dith_lfsr1 <= {dith_lfsr1[14:0], dith_fb1};
        end
    end
    wire [8:0]  dith_u  = {1'b0, dith_lfsr0[7:0]} + {1'b0, dith_lfsr1[7:0]};
    wire signed [24:0] dith = (TPDF_DITHER != 0)
        ? $signed({16'b0, dith_u}) - 25'sd255  // [-255, +255] (24-bit LSB units)
        : 25'sd0;

    // ---- volume gain in the 24-bit domain (Fix A, 2026-12-20) -------------
    // The gain is applied BEFORE the 24->16 truncation so the S/PDIF boundary
    // is the SINGLE dithered quantizer.  The previous order (truncate to 16,
    // then scale by VOLUME_GAIN_Q8 in spdif_tx's g16 stage) had an UNDITHERED
    // second quantizer: the gain product's truncation error was correlated
    // with the signal (harmonics) instead of noise -- measurable at low
    // levels.  The gain product is kept at 32-bit precision here; the only
    // quantizers are (a) this 24-bit rounding (~-144 dBFS, negligible) and
    // (b) the dithered 24->16 truncation below.
    wire signed [47:0] peq_gain_shift =
        ($signed(sample_peq_out) * VOLUME_GAIN_Q8 + 48'sd128) >>> 8;
    // saturate to 24-bit (only reachable with VOLUME_GAIN_Q8 > 256)
    wire signed [23:0] peq_gained =
        (peq_gain_shift > 48'sd8388607)  ? 24'sd8388607 :
        (peq_gain_shift < -48'sd8388608) ? -24'sd8388608 :
                                           peq_gain_shift[23:0];

    wire signed [24:0] peq_round = $signed({peq_gained[23], peq_gained})
                                 + 25'sd128 + dith;
    /* verilator lint_off UNUSEDSIGNAL */
    wire signed [24:0] peq_shift_wide = peq_round >>> 8;
    /* verilator lint_on UNUSEDSIGNAL */
    wire signed [16:0] peq_shift = peq_shift_wide[16:0];
    wire signed [15:0] sample_tx16 =
        (peq_shift > 17'sd32767)  ? 16'sd32767 :
        (peq_shift < -17'sd32768) ? -16'sd32768 :
                                    peq_shift[15:0];

    spdif_tx #(
        .VOLUME_GAIN_Q8(256),
        .CHANNEL_FROM_SAMPLE(1)
    ) u_tx (
        .clk(core_clk),
        .reset_n(core_reset_n),
        .sample_valid(fifo_ready),
        .sample_in(sample_tx16),
        .sample_ch(sample_peq_ch),
        .sample_pop(sample_pop),
        .spdif_out(spdif_out),

        .underrun(tx_underrun),
        .dbg_out_clip(dbg_out_clip),
        .dbg_packed_sample(dbg_packed_sample),
        .ila_sample_valid(ila_sample_valid),
        .ila_sample_data(ila_sample_data),
        .ila_trigger(ila_trigger)
    );

    // Keep each diagnostic bus in a single clock domain; spdif_debug syncs
    // them into mclk before packing a JTAG channel.  Exactly 32 bits: the
    // 4-bit tag is 4'h1 (the old 8'hB1 tag kept only its low nibble when the
    // 36-bit expression was truncated into this 32-bit port, so behavior is
    // unchanged); spdif_debug uses [27:12] peak, [11:8] clip, [7:4] drop and
    // [3:0] jump.
    assign dbg_bclk = {4'h1, in_peak_pos[15:0],
                       in_clip_sat[3:0],
                       wr_drop_sat[3:0],
                       in_jump_sat[3:0]};
    assign dbg_core = {dbg_out_clip[3:0], rd_und_sat[3:0]};
    assign dbg_peq_clip = peq_clip;
    assign dbg_gap = {8'hF3, wr_gap_sat, wr_gap_max};
    assign dbg_fifo_level = fifo_rd_level;
    assign dbg_fifo_min   = level_min;
    assign dbg_fifo_max   = level_max;

endmodule
