// Cross-check: i2s_to_spdif.v (golden) vs spdif_tx.v (candidate).
// Both receive the same I2S stimulus; two independent BMC monitors decode the
// full 28-bit subframe (parity, C/U/V, audio, AUX) and preamble, then compare
// them subframe by subframe. Built for 16/24-bit x I2S_DELAY=0/1.
`timescale 1ns / 1ps

`ifndef AUDIO_WIDTH
`define AUDIO_WIDTH 16
`endif
`ifndef I2S_DELAY
`define I2S_DELAY 0
`endif
`ifndef NUM_FRAMES
`define NUM_FRAMES 100
`endif

module tb_spdif_crosscheck;

    localparam integer WIDTH = `AUDIO_WIDTH;
    localparam integer DELAY = `I2S_DELAY;
    localparam integer FRAMES = `NUM_FRAMES;
    localparam integer SKIP = 8;                 // startup/preamble settling
    localparam integer CHECK = FRAMES * 2 - SKIP;

    localparam real CLK_HALF_NS = (1.0 / (2.0 * 128.0 * 48000.0)) * 1e9;

    reg clk = 1'b0;
    always #(CLK_HALF_NS) clk = ~clk;
    reg rx_clk = 1'b0;
    always #(CLK_HALF_NS / 4.0) rx_clk = ~rx_clk;   // 4x the half-cell clock

    reg reset_n = 1'b0;
    reg bclk = 1'b0;
    reg lrck = 1'b0;
    reg i2s_data = 1'b0;

    reg [23:0] cur_sample;
    reg [15:0] gen_frame;
    reg gen_lr;
    reg [31:0] bcnt;

    function [23:0] sample_for(input [15:0] fr, input ch);
        reg [23:0] a;
        reg [23:0] b;
        begin
            a = ({8'd0, fr} * 24'd7) + 24'h001234;
            b = ~({8'd0, fr} * 24'd11) + 24'h000555;
            sample_for = ch ? b : a;
        end
    endfunction

    initial begin
        bcnt = 32'd0;
        gen_frame = 16'd0;
        gen_lr = 1'b0;
        cur_sample = sample_for(16'd0, 1'b0);
        i2s_data = cur_sample[WIDTH-1];
        repeat (4) @(posedge clk);
        reset_n = 1'b1;
    end

    always @(posedge clk)
        bclk <= reset_n ? ~bclk : 1'b0;

    always @(posedge bclk)
        if (reset_n) bcnt <= bcnt + 32'd1;

    always @(negedge bclk) begin
        integer idx;
        reg new_lr;
        reg [15:0] new_frame;
        reg [23:0] next_sample;
        if (reset_n) begin
            if (bcnt != 32'd0 && bcnt[4:0] == 5'd0) begin
                new_lr = ~gen_lr;
                new_frame = gen_lr ? (gen_frame + 16'd1) : gen_frame;
                gen_lr <= new_lr;
                lrck <= new_lr;
                gen_frame <= new_frame;
                next_sample = sample_for(new_frame, new_lr);
                cur_sample <= next_sample;
                if (DELAY == 0)
                    i2s_data <= next_sample[WIDTH-1];
                else
                    i2s_data <= 1'b0;
            end else begin
                idx = bcnt[4:0];
                if (idx >= DELAY && idx < (DELAY + WIDTH))
                    i2s_data <= cur_sample[WIDTH-1-(idx-DELAY)];
                else
                    i2s_data <= 1'b0;
            end
        end
    end

    // ---- golden: original stand-alone encoder (test-only reference) --------
    wire gold_out;
    i2s_to_spdif_golden #(.AUDIO_WIDTH(WIDTH), .I2S_DELAY(DELAY)) u_gold (
        .clk(clk), .reset_n(reset_n), .bclk(bclk), .lrck(lrck),
        .i2s_data(i2s_data), .spdif_out(gold_out)
    );

    // ---- candidate: shared encoder fed by a TB-owned capture handoff -------
    // This test isolates the encoder: both modules get the exact same parallel
    // sample at the same LRCK edge, so any difference is in the encoder itself
    // (BMC / preamble / parity / C bit), not in I2S bit capture.
    //
    // The handoff contract is reproduced here instead of borrowed from golden's
    // internals: latch the last audio bit at the b_rise where chan_bit reaches
    // AUDIO_WIDTH-1, then hold valid through the following LRCK edge. Golden is
    // only an output reference -- no u_gold.<internal> paths are used.
    reg tb_prev_bclk = 1'b0;
    reg tb_prev_lrck = 1'b0;
    reg [4:0] tb_chan_bit = 5'd0;
    reg tb_skip_first = DELAY[0];
    reg [WIDTH-1:0] tb_sample = {WIDTH{1'b0}};

    wire tb_b_rise  =  bclk & ~tb_prev_bclk;
    wire tb_lr_edge =  lrck ^ tb_prev_lrck;
    wire [WIDTH-1:0] tb_sample_next =
        (tb_chan_bit < WIDTH[4:0]) ? {tb_sample[WIDTH-2:0], i2s_data} : tb_sample;

    // Mirrors golden's I2S capture counter so both encoders see the same sample
    // in the same slot. Synchronous reset, same as golden.
    always @(posedge clk) begin
        if (!reset_n) begin
            tb_prev_bclk  <= 1'b0;
            tb_prev_lrck  <= 1'b0;
            tb_chan_bit   <= 5'd0;
            tb_skip_first <= DELAY[0];
            tb_sample     <= {WIDTH{1'b0}};
        end else begin
            tb_prev_bclk <= bclk;
            tb_prev_lrck <= lrck;
            if (tb_lr_edge) begin
                tb_chan_bit   <= 5'd0;
                tb_skip_first <= DELAY[0];
            end else if (tb_b_rise) begin
                if (tb_skip_first) begin
                    tb_skip_first <= 1'b0;
                end else begin
                    if (tb_chan_bit < WIDTH[4:0])
                        tb_sample <= {tb_sample[WIDTH-2:0], i2s_data};
                    if (tb_chan_bit == 5'd31)
                        tb_chan_bit <= 5'd0;
                    else
                        tb_chan_bit <= tb_chan_bit + 5'd1;
                end
            end
        end
    end

    reg [WIDTH-1:0] cand_sample = {WIDTH{1'b0}};
    reg cand_valid_hold = 1'b0;
    always @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            cand_sample <= {WIDTH{1'b0}};
            cand_valid_hold <= 1'b0;
        end else if (tb_b_rise && (tb_chan_bit == WIDTH[4:0] - 5'd1)) begin
            cand_sample <= tb_sample_next;
            cand_valid_hold <= 1'b1;
        end else if (tb_lr_edge) begin
            // Cleared after the edge; spdif_tx still sees the old high value.
            cand_valid_hold <= 1'b0;
        end
    end

    wire cand_out;
    wire cand_pop;
    spdif_tx #(
        .AUDIO_WIDTH(WIDTH),
        .VOLUME_GAIN_Q8(256),         // bit-transparent for 16-bit, bypassed for 24
        .C_FRAME_MODE(1)              // match golden's one-slot-earlier right C bit
    ) u_cand (
        .clk(clk), .reset_n(reset_n),
        .sample_valid(cand_valid_hold), .sample_in(cand_sample),
        .sample_pop(cand_pop), .spdif_out(cand_out),
        .dbg_out_clip(), .dbg_packed_sample()
    );

    // ---- independent full-subframe decoders -------------------------------
    wire [27:0] gold_sf, cand_sf;
    wire [2:0]  gold_pre, cand_pre;
    wire        gold_valid, cand_valid_sub;

    bmc_mon u_mon_gold (
        .clk(rx_clk), .reset_n(reset_n), .din(gold_out),
        .sf(gold_sf), .pre(gold_pre), .valid(gold_valid)
    );
    bmc_mon u_mon_cand (
        .clk(rx_clk), .reset_n(reset_n), .din(cand_out),
        .sf(cand_sf), .pre(cand_pre), .valid(cand_valid_sub)
    );

    reg [27:0] gold_sfs[0:2047];
    reg [27:0] cand_sfs[0:2047];
    reg [2:0]  gold_pres[0:2047];
    reg [2:0]  cand_pres[0:2047];
    integer gold_n = 0, cand_n = 0;

    always @(posedge rx_clk) begin
        if (gold_valid && gold_n < 2048) begin
            gold_sfs[gold_n] <= gold_sf;
            gold_pres[gold_n] <= gold_pre;
            gold_n <= gold_n + 1;
        end
        if (cand_valid_sub && cand_n < 2048) begin
            cand_sfs[cand_n] <= cand_sf;
            cand_pres[cand_n] <= cand_pre;
            cand_n <= cand_n + 1;
        end
    end

    integer i, errors = 0;
    initial begin
        wait (gold_n >= CHECK + SKIP && cand_n >= CHECK + SKIP);
        #1;
        if (gold_n != cand_n) begin
            $display("ERROR subframe count gold=%0d cand=%0d", gold_n, cand_n);
            errors = errors + 1;
        end
        for (i = SKIP; i < CHECK + SKIP; i = i + 1) begin
            if (gold_sfs[i] !== cand_sfs[i]) begin
                $display("ERROR sf[%0d] gold=%h cand=%h", i,
                         gold_sfs[i], cand_sfs[i]);
                errors = errors + 1;
            end
            if (gold_pres[i] !== cand_pres[i]) begin
                $display("ERROR pre[%0d] gold=%0d cand=%0d", i,
                         gold_pres[i], cand_pres[i]);
                errors = errors + 1;
            end
            if (errors > 8) break;
        end
        if (errors == 0)
            $display("RESULT: PASS crosscheck width=%0d delay=%0d subframes=%0d",
                     WIDTH, DELAY, CHECK);
        else
            $display("RESULT: FAIL errors=%0d width=%0d delay=%0d",
                     errors, WIDTH, DELAY);
        $finish;
    end

    initial begin
        repeat (20000000) @(posedge rx_clk);
        $display("RESULT: FAIL timeout gold=%0d cand=%0d", gold_n, cand_n);
        $finish;
    end

endmodule

// Independent BMC monitor: recovers the full 28-bit subframe and preamble.
module bmc_mon (
    input  wire       clk,
    input  wire       reset_n,
    input  wire       din,
    output reg  [27:0] sf,
    output reg  [2:0]  pre,
    output reg        valid
);
    reg s0 = 1'b0, s1 = 1'b0, prev = 1'b0;
    reg [3:0] cyc = 4'd0;
    always @(posedge clk) begin
        s0 <= din;
        s1 <= s0;
        prev <= s1;
        if (s1 ^ prev) cyc <= 4'd1;
        else if (cyc < 4'd15) cyc <= cyc + 4'd1;
    end
    wire sample_en = (cyc[1:0] == 2'b10);

    reg [8:0] hsr = 9'd0;
    always @(posedge clk)
        if (sample_en) hsr <= {hsr[7:0], s1};

    wire [7:0] pat = hsr[7:0];
    wire into_pre = (hsr[8] !== hsr[7]);
    wire is_z = (pat == 8'b11101000) || (pat == 8'b00010111);
    wire is_x = (pat == 8'b11100010) || (pat == 8'b00011101);
    wire is_y = (pat == 8'b11100100) || (pat == 8'b00011011);
    wire pre_det = into_pre && (is_z || is_x || is_y);

    reg dec_active = 1'b0;
    reg [6:0] dec_half = 7'd0;
    reg dec_state = 1'b0;
    reg [27:0] dec_sf = 28'd0;
    reg [2:0] dec_pre = 3'd0;
    integer bit_idx;

    always @(posedge clk) begin
        valid <= 1'b0;
        if (!reset_n) begin
            dec_active <= 1'b0;
            dec_half <= 7'd0;
            dec_state <= 1'b0;
            dec_sf <= 28'd0;
            dec_pre <= 3'd0;
            sf <= 28'd0;
            pre <= 3'd0;
        end else if (sample_en) begin
            if (!dec_active) begin
                if (pre_det) begin
                    dec_active <= 1'b1;
                    dec_half <= 7'd9;
                    dec_state <= s1;
                    dec_sf <= 28'd0;
                    dec_pre <= is_z ? 3'd0 : (is_x ? 3'd1 : 3'd2);
                end
            end else begin
                if (!dec_half[0])
                    dec_state <= s1;
                else begin
                    bit_idx = (dec_half - 7'd8) >> 1;
                    dec_sf[bit_idx] = dec_state ^ s1;
                    dec_state <= s1;
                end
                if (dec_half == 7'd63) begin
                    sf <= dec_sf;
                    pre <= dec_pre;
                    valid <= 1'b1;
                    dec_active <= 1'b0;
                end
                dec_half <= dec_half + 7'd1;
            end
        end
    end
endmodule
