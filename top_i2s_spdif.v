// I2S external-signal pass-through + S/PDIF output for Colorlight i5
// (LFE5U-25F-6BG381C)
// ----------------------------------------------------------------------------
// All four I2S signals come from external pins and are driven straight out:
//
//   mclk  : input e2  -> output n18  (22.4 MHz = 512*Fs)
//   bclk  : input b1  -> output k20  (2.9 MHz = 64*Fs)
//   fsclk : input d2  -> output g20  (44.1 kHz = Fs)
//   data  : input a3  -> output l20
//
// The same external I2S signals also feed the i2s_to_spdif core:
//   b1 = bclk (64*Fs), d2 = lrck, a3 = i2s_data
//   Standard I2S: the MSB appears one BCLK after the LRCK edge (I2S_DELAY=1).
//   The first 16 bits of each channel slot become the audio payload.
//   e2 (mclk) is 512*Fs (22.4 MHz @ 44.1 kHz), so it is divided by 4 to give
//   the core clock of 128*Fs (~5.6 MHz).  CORE_CLK_DIV can be 1 / 2 / 4.
//   spdif_out -> d20 (BMC encoded S/PDIF)
//
// Debug input:
//   k18 : external SPDIF used as a reference only.  An independent BMC
//         receiver decodes k18 and reports lock, sample and continuity via
//         JTAGG ER1.
// ----------------------------------------------------------------------------
`timescale 1ns / 1ps

module top_i2s_spdif #(
    parameter CORE_CLK_DIV = 4      // MCLK/Fs: 1=128, 2=256, 4=512
) (
    input  wire e2,    // external mclk  (22.4 MHz)
    input  wire b1,    // external bclk  (2.9 MHz)
    input  wire d2,    // external fsclk / LRCK (44.1 kHz)
    input  wire a3,    // external data
    input  wire k18,   // external reference SPDIF (debug)
    output wire g20,   // fsclk
    output wire k20,   // bclk
    output wire l20,   // data
    output wire n18,   // mclk
    output wire d20    // spdif_out
);

    // ---- direct pass-through ----------------------------------------------
    assign n18 = e2;   // mclk  pass-through
    assign g20 = d2;   // fsclk pass-through
    assign k20 = b1;   // bclk  pass-through
    assign l20 = a3;   // data  pass-through

    // ---- core clock: MCLK / CORE_CLK_DIV -> 128*Fs ------------------------
    reg [1:0] div_cnt = 2'd0;
    always @(posedge e2)
        div_cnt <= div_cnt + 2'd1;
    wire core_clk = (CORE_CLK_DIV == 1) ? e2 :
                    (CORE_CLK_DIV == 2) ? div_cnt[0] : div_cnt[1];

    // ---- power-on reset, clocked by core clock ----------------------------
    reg [7:0] por = 8'd0;
    always @(posedge core_clk) begin
        if (!(&por))
            por <= por + 8'd1;
    end
    wire reset_n = &por;

    // ---- I2S -> async BRAM FIFO -> S/PDIF ---------------------------------
    wire spdif_out;
    wire fifo_full, fifo_empty, fifo_rd_valid;
    wire [31:0] dbg_status;
    wire [15:0] dbg_peak_pos;

    i2s_spdif_fifo #(
        .AUDIO_WIDTH(16),   // external I2S source is 16-bit
        .I2S_DELAY(1),      // standard I2S: MSB one BCLK after LRCK edge
        .FIFO_ADDR_W(10),   // 1024-sample async FIFO
        .VOLUME_GAIN_Q8(230) // ~0.9; no-clip attenuation, not proprietary LEEDH
    ) u_spdif_fifo (
        .core_clk(core_clk),
        .core_reset_n(reset_n),
        .bclk(b1),
        .lrck(d2),
        .i2s_data(a3),
        .spdif_out(spdif_out),
        .fifo_full(fifo_full),
        .fifo_empty(fifo_empty),
        .fifo_rd_valid(fifo_rd_valid),
        .dbg_status(dbg_status),
        .dbg_peak_pos(dbg_peak_pos)
    );

    assign d20 = spdif_out;

    // ---- independent BMC decoder for k18 (reference only) ------------------
    wire [23:0] k_sample;
    wire        k_valid;
    wire [2:0]  k_pre;
    wire        k_lock;

    spdif_rx_probe u_rx_k (
        .clk(e2), .reset_n(reset_n), .din(k18),
        .sample(k_sample), .valid(k_valid), .pre(k_pre), .lock(k_lock)
    );

    // ---- K18 continuity / timing diagnostics -------------------------------
    reg [23:0] k_prev = 24'd0;
    wire [24:0] k_delta = (k_sample >= k_prev) ?
                         (k_sample - k_prev) : (k_prev - k_sample);

    reg [15:0] k_gap_cnt = 16'd0;   // e2 cycles between subframes (~256)
    reg [15:0] k_gap = 16'd0;
    reg [15:0] k_total = 16'd0;     // decoded subframes
    reg [15:0] k_jumps = 16'd0;     // |delta| > 4096
    reg [15:0] k_delta_max = 16'd0; // max |delta|, capped at 65535

    always @(posedge e2) begin
        if (!reset_n) begin
            k_prev <= 24'd0;
            k_gap <= 16'd0; k_gap_cnt <= 16'd0;
            k_total <= 16'd0; k_jumps <= 16'd0; k_delta_max <= 16'd0;
        end else if (k_valid) begin
            k_prev <= k_sample;
            k_gap <= k_gap_cnt;
            k_gap_cnt <= 16'd0;
            k_total <= k_total + 16'd1;
            if (k_delta > 25'd4096)
                k_jumps <= k_jumps + 16'd1;
            if (k_delta[15:0] > k_delta_max)
                k_delta_max <= k_delta[15:0];
        end else if (k_gap_cnt < 16'hFFFF) begin
            k_gap_cnt <= k_gap_cnt + 16'd1;
        end
    end

    // ---- JTAG debug channels ----------------------------------------------
    // ch0 = {k_lock, k_pre[1:0], 5'b0, k_sample[23:0]}   -- K18 decoded sample
    // ch2 = inputs, ch3 = outputs
    // ch4 = {k_jumps[15:0], k_delta_max[15:0]}            -- continuity
    // ch5 = {k_total[15:0], k_gap[15:0]}                  -- timing
    // ch6, ch7 = signature
    // temporary diagnostics with signatures so ER2 channel mis-selection is detectable
    wire [31:0] probe_ch0 = dbg_status;
    wire [31:0] probe_ch1 = {8'h5A, 8'd0, dbg_peak_pos[15:0]};
    wire [31:0] probe_ch2 = {28'd0, e2, b1, d2, a3};
    wire [31:0] probe_ch3 = {28'd0, n18, g20, k20, l20};
    wire [31:0] probe_ch4 = {k_jumps, k_delta_max};
    wire [31:0] probe_ch5 = {k_total, k_gap};
    wire [31:0] probe_ch6 = 32'h5A5A5A5A;
    wire [31:0] probe_ch7 = 32'hA5A5A5A5;

    jtag_debug #(.CHANNELS(8)) u_jtag_debug (
        .probes({
            probe_ch7, probe_ch6, probe_ch5, probe_ch4,
            probe_ch3, probe_ch2, probe_ch1, probe_ch0
        })
    );

endmodule
