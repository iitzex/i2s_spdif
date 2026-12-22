// Focused testbench for the TPDF dither at the final 24 -> 16 truncation.
//
// Two i2s_spdif_fifo instances run the same constant I2S input, with the PEQ
// output forced to a rounding-boundary value (0x008080 = 32896; /256 = 128.5):
//   TPDF_DITHER=1: the decoded 16-bit stream must alternate inside {128, 129}
//                  (triangular +-1 LSB16), and both values must occur.
//   TPDF_DITHER=0: the stream must be the constant round-to-nearest 129.
// The decoded words come from an independent spdif_rx_probe on each TX line.
`timescale 1ns/1ps
`default_nettype none

module tb_dither;
    reg core_clk = 1'b0;
    reg bclk     = 1'b0;
    reg clk25    = 1'b0;
    reg lrck     = 1'b1;
    reg i2s_data = 1'b0;
    reg reset_n  = 1'b0;

    always #8  core_clk = ~core_clk;
    always #16 bclk = ~bclk;
    always #20 clk25 = ~clk25;

    wire spdif_d, spdif_n, led_d, led_n;
    wire fifo_full_d, fifo_empty_d, fifo_rd_valid_d, fifo_full_n, fifo_empty_n, fifo_rd_valid_n;
    wire [15:0] fifo_level_d, fifo_level_n;
    wire [7:0]  dbg_core_d, dbg_core_n;
    wire [31:0] dbg_bclk_d, dbg_bclk_n, dbg_gap_d, dbg_gap_n;
    wire [3:0]  dbg_peq_clip_d, dbg_peq_clip_n;
    wire [23:0] dbg_peq_clip_cnt_d, dbg_peq_clip_cnt_n;
    wire [15:0] dbg_fifo_level_d, dbg_fifo_min_d, dbg_fifo_max_d;
    wire [15:0] dbg_fifo_level_n, dbg_fifo_min_n, dbg_fifo_max_n;
    wire [15:0] dbg_packed_d, dbg_packed_n;
    wire [21:0] dbg_fs_d, dbg_fs_n;
    wire [31:0] dbg_tone_d, dbg_tone_n;
    wire ila_sv_d, ila_trig_d, ila_sv_n, ila_trig_n;
    wire [31:0] ila_sd_d, ila_sd_n;

    i2s_spdif_fifo #(.TPDF_DITHER(1), .VOLUME_GAIN_Q8(256)) dut_d (
        .core_clk(core_clk), .coef_active({4{120'h008000}}), .coef_clr(1'b0),  .core_reset_n(reset_n), .clk25(clk25),
        .bclk(bclk), .lrck(lrck), .i2s_data(i2s_data),
        .fifo_bypass(1'b0), .peq_bypass(1'b0),
        .spdif_out(spdif_d),
        .fifo_full(fifo_full_d), .fifo_empty(fifo_empty_d),
        .fifo_rd_valid(fifo_rd_valid_d),
        .dbg_bclk(dbg_bclk_d), .dbg_core(dbg_core_d),
        .dbg_packed_sample(dbg_packed_d), .dbg_peq_clip(dbg_peq_clip_d),
        .dbg_peq_clip_cnt(dbg_peq_clip_cnt_d),
        .dbg_gap(dbg_gap_d),
        .dbg_fifo_level(dbg_fifo_level_d), .dbg_fifo_min(dbg_fifo_min_d),
        .dbg_fifo_max(dbg_fifo_max_d),
        .dbg_fs(dbg_fs_d), .dbg_tone(dbg_tone_d),
        .ila_sample_valid(ila_sv_d), .ila_sample_data(ila_sd_d),
        .ila_trigger(ila_trig_d), .led_n(led_d)
    );

    i2s_spdif_fifo #(.TPDF_DITHER(0), .VOLUME_GAIN_Q8(256)) dut_n (
        .core_clk(core_clk), .coef_active({4{120'h008000}}), .coef_clr(1'b0),  .core_reset_n(reset_n), .clk25(clk25),
        .bclk(bclk), .lrck(lrck), .i2s_data(i2s_data),
        .fifo_bypass(1'b0), .peq_bypass(1'b0),
        .spdif_out(spdif_n),
        .fifo_full(fifo_full_n), .fifo_empty(fifo_empty_n),
        .fifo_rd_valid(fifo_rd_valid_n),
        .dbg_bclk(dbg_bclk_n), .dbg_core(dbg_core_n),
        .dbg_packed_sample(dbg_packed_n), .dbg_peq_clip(dbg_peq_clip_n),
        .dbg_peq_clip_cnt(dbg_peq_clip_cnt_n),
        .dbg_gap(dbg_gap_n),
        .dbg_fifo_level(dbg_fifo_level_n), .dbg_fifo_min(dbg_fifo_min_n),
        .dbg_fifo_max(dbg_fifo_max_n),
        .dbg_fs(dbg_fs_n), .dbg_tone(dbg_tone_n),
        .ila_sample_valid(ila_sv_n), .ila_sample_data(ila_sd_n),
        .ila_trigger(ila_trig_n), .led_n(led_n)
    );

    // independent S/PDIF receivers (4x oversample)
    reg rx_clk = 1'b0;
    always #2 rx_clk = ~rx_clk;

    wire [23:0] rx_sample_d, rx_sample_n;
    wire        rx_valid_d, rx_valid_n, rx_lock_d, rx_lock_n;
    wire [2:0]  rx_pre_d, rx_pre_n;

    spdif_rx_probe rx_d (.clk(rx_clk), .reset_n(reset_n), .din(spdif_d),
                         .sample(rx_sample_d), .valid(rx_valid_d),
                         .pre(rx_pre_d), .lock(rx_lock_d));
    spdif_rx_probe rx_n (.clk(rx_clk), .reset_n(reset_n), .din(spdif_n),
                         .sample(rx_sample_n), .valid(rx_valid_n),
                         .pre(rx_pre_n), .lock(rx_lock_n));

    integer bit_idx, pad_idx;
    task send_slot(input ch, input [15:0] pat);
        begin
            @(negedge bclk);
            lrck = ch;
            i2s_data = 1'b0;
            for (bit_idx = 15; bit_idx >= 0; bit_idx = bit_idx - 1) begin
                @(negedge bclk);
                i2s_data = pat[bit_idx];
            end
            for (pad_idx = 17; pad_idx < 32; pad_idx = pad_idx + 1) begin
                @(negedge bclk);
                i2s_data = 1'b0;
            end
        end
    endtask

    // decoded 16-bit payload = rx_sample[23:8]
    integer cnt128 = 0, cnt129 = 0, cnt_other = 0, n_d = 0;
    integer n_const129 = 0, n_n = 0, n_nother = 0;
    reg [15:0] v;

    always @(posedge rx_clk) begin
        if (rx_valid_d && rx_lock_d) begin
            v = rx_sample_d[23:8];
            if (v == 16'd128)       cnt128 = cnt128 + 1;
            else if (v == 16'd129)  cnt129 = cnt129 + 1;
            else                    cnt_other = cnt_other + 1;
            n_d = n_d + 1;
        end
        if (rx_valid_n && rx_lock_n) begin
            if (rx_sample_n[23:8] == 16'd129) n_const129 = n_const129 + 1;
            else n_nother = n_nother + 1;
            n_n = n_n + 1;
        end
    end

    integer i;
    initial begin
        // park the PEQ output on a rounding boundary in BOTH instances:
        // 0x008080 = 32896 -> /256 = 128.5 (undithered rounds to 129)
        force dut_d.sample_peq_out = 24'sh008080;
        force dut_n.sample_peq_out = 24'sh008080;

        repeat (4) @(posedge core_clk);
        reset_n = 1'b1;
        // constant input; FIFO prefill needs ~1024 words
        for (i = 0; i < 3000; i = i + 1) begin
            send_slot(1'b0, 16'h0123);
            send_slot(1'b1, 16'h0123);
        end
        repeat (200) @(posedge core_clk);

        $display("dither=1: n=%0d 128:%0d 129:%0d other:%0d",
                 n_d, cnt128, cnt129, cnt_other);
        $display("dither=0: n=%0d const129:%0d other:%0d",
                 n_n, n_const129, n_nother);

        if (n_d < 500) begin
            $display("ERROR too few decoded samples (dither path): %0d", n_d);
            $display("RESULT: FAIL dither");
            $fatal(1, "tb_dither failed");
        end
        if (cnt_other != 0) begin
            $display("ERROR dithered output left {128,129}: %0d outliers", cnt_other);
            $display("RESULT: FAIL dither");
            $fatal(1, "tb_dither failed");
        end
        if (cnt128 == 0 || cnt129 == 0) begin
            $display("ERROR dither inactive: 128:%0d 129:%0d (expected both)", cnt128, cnt129);
            $display("RESULT: FAIL dither");
            $fatal(1, "tb_dither failed");
        end
        if (n_n < 500 || n_nother != 0) begin
            $display("ERROR undithered path not constant 129: n=%0d other=%0d",
                     n_n, n_nother);
            $display("RESULT: FAIL dither");
            $fatal(1, "tb_dither failed");
        end
        $display("RESULT: PASS dither");
        $finish;
    end

    initial begin
        #60000000;
        $display("RESULT: FAIL dither (timeout n_d=%0d n_n=%0d)", n_d, n_n);
        $fatal(1, "tb_dither failed");
    end

endmodule
