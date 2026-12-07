`default_nettype none
// Observation-only edge-interval monitor for Colorlight i5.
// ---------------------------------------------------------------------------
// ref_clk = mclk (22.4 MHz), so one ref_clk cycle = 44.6 ns.
//
// spdif_out is BMC-encoded S/PDIF retimed by core_clk = mclk/4 (5.6 MHz).
// spdif_tx emits one output value per half-cell and uses 128 clks per
// subframe (64 half-cells), so one half-cell = 1 core_clk = 4 ref_clk
// cycles. Legal both-edge intervals of spdif_out are 4 (data=1), 8 (data=0),
// and 12 (the 3-half-cell run in a Z/X/Y preamble).
//
// b1 is the external BCLK = mclk/8 (2.8 MHz), so its rising-edge interval
// is 8 ref_clk cycles.
//
// Sampling is on the NEGEDGE of mclk: core_clk is derived from mclk posedges,
// so spdif_out changes at mclk posedges and a negedge sample is half a cycle away
// from that transition (avoids metastability in the sync chain).
//
// LIMITATION: this is NOT a ps-level jitter meter. Its resolution is one
// mclk cycle (44.6 ns). It detects gross anomalies (glitches, wrong retime,
// external clock instability) and latches them into saturating counters so
// a slow JTAG poll (~1 Hz) can still observe one-shot events. If the
// anomaly counters stay at 0 but audible clicks remain, the cause is
// analog/electrical and must be measured with an oscilloscope.
// ---------------------------------------------------------------------------

`timescale 1ns / 1ps

module jitter_mon (
    input  wire       ref_clk,    // mclk, 22.4 MHz
    input  wire       ref_rst_n,  // system POR
    input  wire       sig_spdif,
    input  wire       sig_b1,
    output wire [31:0] spdif_stat,  // {8'hC2, min[3:0], max[3:0], anomaly[15:0]}
    output wire [31:0] b1_stat,   // {8'hC3, min[3:0], max[3:0], anomaly[15:0]}
    output wire [31:0] bad_stat   // {8'hC4, spdif_last[7:0], b1_last[7:0],
                                  //  spdif_bad_cnt[3:0], b1_bad_cnt[3:0]}
);

    // ---- spdif_out: both-edge interval ------------------------------------------
    // Expected 4 (data=1), 8 (data=0), or 12 (preamble) ref_clk cycles.
    reg spdif_meta, spdif_sync, spdif_prev;
    reg spdif_seen;
    reg [7:0]  spdif_cnt;
    reg [3:0]  spdif_min;           // 0 means "not yet captured"
    reg [3:0]  spdif_max;
    reg [15:0] spdif_other;
    reg [7:0]  spdif_last_bad;
    reg [7:0]  spdif_bad_cnt;

    // On the edge cycle cnt is also incremented, so the elapsed interval
    // is the pre-increment count plus one.
    wire [7:0] spdif_iv = spdif_cnt + 8'd1;

    always @(negedge ref_clk or negedge ref_rst_n) begin
        if (!ref_rst_n) begin
            spdif_meta <= 1'b0;
            spdif_sync <= 1'b0;
            spdif_prev <= 1'b0;
            spdif_seen <= 1'b0;
            spdif_cnt  <= 8'd0;
            spdif_min  <= 4'd0;
            spdif_max  <= 4'd0;
            spdif_other <= 16'd0;
            spdif_last_bad <= 8'd0;
            spdif_bad_cnt  <= 8'd0;
        end else begin
            spdif_meta <= sig_spdif;
            spdif_sync <= spdif_meta;
            spdif_prev <= spdif_sync;

            if (spdif_cnt != 8'hFF)
                spdif_cnt <= spdif_cnt + 8'd1;

            if (spdif_sync != spdif_prev) begin
                // The first edge after reset includes POR time: ignore it.
                if (!spdif_seen) begin
                    spdif_seen <= 1'b1;
                end else begin
                    if ((spdif_iv != 8'd4) && (spdif_iv != 8'd8) &&
                        (spdif_iv != 8'd12)) begin
                        if (spdif_other != 16'hFFFF)
                            spdif_other <= spdif_other + 16'd1;
                        spdif_last_bad <= spdif_iv;
                        if (spdif_bad_cnt != 8'hFF)
                            spdif_bad_cnt <= spdif_bad_cnt + 8'd1;
                    end
                    if ((spdif_min == 4'd0) || (spdif_iv[3:0] < spdif_min))
                        spdif_min <= spdif_iv[3:0];
                    if (spdif_iv[3:0] > spdif_max)
                        spdif_max <= spdif_iv[3:0];
                end
                spdif_cnt <= 8'd0;
            end
        end
    end

    // ---- b1: rising-edge interval -----------------------------------------
    // Expected 8 ref_clk cycles for a 50% duty BCLK.
    reg b1_meta, b1_sync, b1_prev;
    reg b1_seen;
    reg [7:0]  b1_cnt;
    reg [3:0]  b1_min;
    reg [3:0]  b1_max;
    reg [15:0] b1_dev;
    reg [7:0]  b1_last_bad;
    reg [7:0]  b1_bad_cnt;

    wire [7:0] b1_iv = b1_cnt + 8'd1;

    always @(negedge ref_clk or negedge ref_rst_n) begin
        if (!ref_rst_n) begin
            b1_meta <= 1'b0;
            b1_sync <= 1'b0;
            b1_prev <= 1'b0;
            b1_seen <= 1'b0;
            b1_cnt  <= 8'd0;
            b1_min  <= 4'd0;
            b1_max  <= 4'd0;
            b1_dev  <= 16'd0;
            b1_last_bad <= 8'd0;
            b1_bad_cnt  <= 8'd0;
        end else begin
            b1_meta <= sig_b1;
            b1_sync <= b1_meta;
            b1_prev <= b1_sync;

            if (b1_cnt != 8'hFF)
                b1_cnt <= b1_cnt + 8'd1;

            if (b1_sync && !b1_prev) begin
                if (!b1_seen) begin
                    b1_seen <= 1'b1;
                end else begin
                    if (b1_iv != 8'd8) begin
                        if (b1_dev != 16'hFFFF)
                            b1_dev <= b1_dev + 16'd1;
                        b1_last_bad <= b1_iv;
                        if (b1_bad_cnt != 8'hFF)
                            b1_bad_cnt <= b1_bad_cnt + 8'd1;
                    end
                    if ((b1_min == 4'd0) || (b1_iv[3:0] < b1_min))
                        b1_min <= b1_iv[3:0];
                    if (b1_iv[3:0] > b1_max)
                        b1_max <= b1_iv[3:0];
                end
                b1_cnt <= 8'd0;
            end
        end
    end

    assign spdif_stat = {8'hC2, spdif_min, spdif_max, spdif_other[15:0]};
    assign b1_stat  = {8'hC3, b1_min,  b1_max,  b1_dev[15:0]};
    assign bad_stat = {8'hC4, spdif_last_bad[7:0], b1_last_bad[7:0],
                       spdif_bad_cnt[3:0], b1_bad_cnt[3:0]};

endmodule
