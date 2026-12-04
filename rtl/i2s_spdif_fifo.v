// Independent-clock I2S -> async BRAM FIFO -> parametric EQ -> S/PDIF.
// Output subframe rate is core_clk/64 (= 2*Fs, L and R interleave).
// Source Fs and output Fs must match
// on average for FIFO level not to drift; this is not sample-rate conversion.
//
// This module is wiring only: i2s_rx captures, fifo_async buffers, peq_stereo
// filters each channel, fifo_read_ctrl gates the start, and spdif_tx encodes.
// The diagnostic counters live in i2s_input_mon (bclk) and fifo_read_ctrl
// (core_clk) so both stay in a single clock domain.
module i2s_spdif_fifo #(
    parameter AUDIO_WIDTH = 16,
    parameter I2S_DELAY   = 1,
    parameter FIFO_ADDR_W = 15,
    parameter VOLUME_GAIN_Q8 = 230,
    parameter FIFO_PREFILL_WORDS = 32,
    parameter FIFO_UNDERFILL_WORDS = 8
)(
    input  wire core_clk,
    input  wire core_reset_n,
    input  wire bclk,
    input  wire lrck,
    input  wire i2s_data,
    output wire spdif_out,
    output wire fifo_full,
    output wire fifo_empty,
    output wire fifo_rd_valid,
    // temporary JTAG diagnostics, grouped by their source clock domain
    output wire [31:0] dbg_bclk,          // bclk: {tag, peak, clip, drop, jump}
    output wire [7:0]  dbg_core,          // core_clk: {out_clip, rd_und}
    output wire [15:0] dbg_packed_sample, // core_clk: packed payload observation
    output wire [3:0]  dbg_peq_clip,      // core_clk: PEQ saturation count (max ch)
    // P2-2 FIFO level telemetry (core_clk)
    output wire [FIFO_ADDR_W:0] dbg_fifo_level,
    output wire [FIFO_ADDR_W:0] dbg_fifo_min,
    output wire [FIFO_ADDR_W:0] dbg_fifo_max,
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

    // FIFO carries the real per-word channel alongside the sample: 17-bit
    // {wr_channel, sample16}.  i2s_rx already produces wr_channel (0=left,
    // 1=right); it is no longer discarded, so channel is not inferred from
    // strobe parity. Board depth is 2048x17 (two ECP5 DP16KD blocks).
    wire [16:0] fifo_rd_data;
    wire sample_pop;
    wire [15:0] fifo_wr16 = (AUDIO_WIDTH == 16) ? wr_data[15:0] : wr_data[AUDIO_WIDTH-1:AUDIO_WIDTH-16];
    wire [15:0] fifo_rd16 = fifo_rd_data[15:0];
    wire        fifo_rd_ch = fifo_rd_data[16];
    wire [FIFO_ADDR_W:0] fifo_rd_level;


    fifo_async #(
        .WIDTH(17),
        .ADDR_W(FIFO_ADDR_W)
    ) u_fifo (
        .wclk(bclk),
        .wrst_n(wrst_n),
        .wr_en(wr_en && !fifo_full),
        .wr_data({wr_channel, fifo_wr16}),
        .full(fifo_full),
        .rclk(core_clk),
        .rrst_n(core_reset_n),
        .rd_en(sample_pop),
        .rd_data(fifo_rd_data),
        .rd_valid(fifo_rd_valid),
        .empty(fifo_empty),
        .rd_level(fifo_rd_level)
    );

    // ---- BCLK-domain input statistics --------------------------------------
    wire [15:0] in_peak_pos;
    wire [3:0]  in_clip_sat;
    wire [3:0]  wr_drop_sat;
    wire [3:0]  in_jump_sat;

    i2s_input_mon u_input_mon (
        .bclk(bclk),
        .reset_n(wrst_n),
        .wr_en(wr_en),
        .sample(fifo_wr16),
        .fifo_full(fifo_full),
        .peak_pos(in_peak_pos),
        .clip_sat(in_clip_sat),
        .drop_sat(wr_drop_sat),
        .jump_sat(in_jump_sat)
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

    // ---- parametric EQ between the async FIFO and the S/PDIF encoder ------
    // sample_pop fires once per subframe, so the FIFO stream is interleaved
    // stereo: each channel is 44.1 kHz, but the strobe is 88.2 kHz.  A single
    // shared biquad advanced on every strobe would tune as if Fs were doubled
    // (the +3 dB point moves to 2 kHz), so use one state per channel.  The
    // output is registered and stable for the whole subframe slot that
    // spdif_tx latches at start_tx.
    wire signed [15:0] sample_peq_out;
    wire               sample_peq_ch;
    wire [3:0]         peq_clip;

    peq_stereo u_peq (
        .clk(core_clk),
        .reset_n(core_reset_n),
        .sample_valid(sample_pop),
        .sample_ch(fifo_rd_ch),
        .sample_in(fifo_rd16),
        .sample_out(sample_peq_out),
        .sample_ch_out(sample_peq_ch),
        .dbg_peq_clip(peq_clip)
    );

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
        .ready(fifo_ready),
        .underrun_sat(rd_und_sat),
        .level_min(level_min),
        .level_max(level_max)
    );

    /* verilator lint_off UNUSEDSIGNAL */
    wire [31:0] dbg_out_clip;   // only [3:0] carried to dbg_core; rest is diagnostic headroom
    /* verilator lint_on UNUSEDSIGNAL */

    spdif_tx #(
        .VOLUME_GAIN_Q8(VOLUME_GAIN_Q8),
        .CHANNEL_FROM_SAMPLE(1)
    ) u_tx (
        .clk(core_clk),
        .reset_n(core_reset_n),
        .sample_valid(fifo_ready),
        .sample_in(sample_peq_out),
        .sample_ch(sample_peq_ch),
        .sample_pop(sample_pop),
        .spdif_out(spdif_out),
        .underrun(tx_underrun),
        .dbg_out_clip(dbg_out_clip),
        .dbg_packed_sample(dbg_packed_sample)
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
    assign dbg_fifo_level = fifo_rd_level;
    assign dbg_fifo_min   = level_min;
    assign dbg_fifo_max   = level_max;

endmodule
