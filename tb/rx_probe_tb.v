// Temporary self-checking TB for spdif_rx_probe.
`timescale 1ns/1ps
module rx_probe_tb;

    localparam integer WIDTH = 24;
    localparam real E2_HALF_NS = (1.0 / (2.0 * 512.0 * 48000.0)) * 1e9;

    reg mclk = 1'b0;
    always #(E2_HALF_NS) mclk = ~mclk;

    reg [1:0] div = 2'd0;
    always @(posedge mclk) div <= div + 2'd1;
    wire core_clk = div[1];

    reg [7:0] por = 8'd0;
    always @(posedge core_clk) if (!(&por)) por <= por + 8'd1;
    wire reset_n = &por;

    reg bclk = 1'b0;
    always @(posedge core_clk) if (reset_n) bclk <= ~bclk;

    reg lrck = 1'b0;
    reg i2s_data = 1'b0;
    reg [31:0] bcnt = 32'd0;
    reg [15:0] gen_frame = 16'd0;
    reg gen_lr = 1'b0;
    reg [23:0] cur_sample;

    function [23:0] sample_for(input [15:0] fr, input ch);
        reg [23:0] a, b;
        begin
            a = ({8'd0, fr} * 24'd7) + 24'h001234;
            b = ~({8'd0, fr} * 24'd11) + 24'h000555;
            sample_for = ch ? b : a;
        end
    endfunction

    initial begin
        cur_sample = sample_for(16'd0, 1'b0);
        i2s_data = cur_sample[WIDTH-1];
        repeat (16) @(posedge mclk);
    end

    always @(posedge bclk) if (reset_n) bcnt <= bcnt + 1;

    always @(negedge bclk) begin
        integer idx;
        reg new_lr;
        reg [15:0] new_frame;
        reg [23:0] next_sample;
        if (reset_n) begin
            if (bcnt != 0 && bcnt[4:0] == 5'd0) begin
                new_lr = ~gen_lr;
                new_frame = gen_lr ? (gen_frame + 1) : gen_frame;
                gen_lr <= new_lr; lrck <= new_lr; gen_frame <= new_frame;
                next_sample = sample_for(new_frame, new_lr);
                cur_sample <= next_sample;
                i2s_data <= next_sample[WIDTH-1];
            end else begin
                idx = bcnt[4:0];
                i2s_data <= (idx < WIDTH) ? cur_sample[WIDTH-1-idx] : 1'b0;
            end
        end
    end

    wire spdif_out;
    i2s_to_spdif #(.AUDIO_WIDTH(WIDTH)) u_tx (
        .clk(core_clk), .reset_n(reset_n), .bclk(bclk), .lrck(lrck),
        .i2s_data(i2s_data), .spdif_out(spdif_out)
    );

    wire [23:0] rx_sample;
    wire        rx_valid;
    wire [2:0]  rx_pre;
    wire        rx_lock;
    spdif_rx_probe u_rx (
        .clk(mclk), .reset_n(reset_n), .din(spdif_out),
        .sample(rx_sample), .valid(rx_valid), .pre(rx_pre), .lock(rx_lock)
    );

    // Expected sample queue (generated slots).  TX + RX latency is ~2 slots;
    // searching 16 entries makes the check insensitive to the exact offset.
    reg [23:0] exp_q [0:15];
    reg [2:0]  exp_pre [0:15];
    integer qi;
    initial for (qi = 0; qi < 16; qi = qi + 1) begin
        exp_q[qi] = 24'd0; exp_pre[qi] = 3'd0;
    end

    reg prev_lr = 1'b0;
    always @(posedge mclk) if (reset_n) begin
        prev_lr <= lrck;
        if (lrck ^ prev_lr) begin
            for (qi = 15; qi > 0; qi = qi - 1) begin
                exp_q[qi] <= exp_q[qi-1];
                exp_pre[qi] <= exp_pre[qi-1];
            end
            exp_q[0] <= sample_for(gen_frame, gen_lr);
            exp_pre[0] <= (~gen_lr && gen_frame == 16'd0) ? 3'd0 :
                          (~gen_lr ? 3'd1 : 3'd2);
        end
    end

    integer valids = 0;
    integer errors = 0;
    integer k;
    reg found;
    reg [2:0] found_pre;
    always @(posedge mclk) if (reset_n && rx_valid) begin
        valids = valids + 1;
        if (valids <= 3) begin
            if (valids <= 2)
                $display("INFO warmup #%0d sample=%h pre=%0d", valids, rx_sample, rx_pre);
        end else begin
        found = 1'b0; found_pre = 3'd0;
        for (k = 0; k < 16; k = k + 1)
            if (exp_q[k] === rx_sample) begin
                found = 1'b1; found_pre = exp_pre[k];
            end
        if (!found) begin
            $display("FAIL sample #%0d: got %h, not in expected queue", valids, rx_sample);
            errors = errors + 1;
        end else if (rx_pre !== found_pre) begin
            $display("FAIL pre #%0d: got %0d expected %0d", valids, rx_pre, found_pre);
            errors = errors + 1;
        end
        if (valids <= 6 || valids == 100)
            $display("INFO #%0d sample=%h pre=%0d lock=%b sf=%h par=%b vuc=%b good=%0d",
                     valids, rx_sample, rx_pre, rx_lock, u_rx.dec_sf,
                     ^u_rx.dec_sf, u_rx.dec_sf[26:24], u_rx.good_cnt);
        if (valids >= 200) begin
            if (errors == 0)
                $display("RESULT: PASS valids=%0d lock=%b", valids, rx_lock);
            else
                $display("RESULT: FAIL errors=%0d / valids=%0d", errors, valids);
            $finish;
        end
        end
    end

    initial begin
        #12_000_000;
        $display("RESULT: TIMEOUT valids=%0d errors=%0d", valids, errors);
        $finish;
    end
endmodule
