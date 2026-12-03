// Self-check for the board debug block.
`timescale 1ns / 1ps

module tb_spdif_debug;
    reg mclk = 1'b0;
    always #22.321 mclk = ~mclk;              // 22.4 MHz reference

    reg reset_e2_n = 1'b0;

    // core_clk = mclk/4, as on the board.
    reg [1:0] div_cnt = 2'd0;
    always @(posedge mclk) div_cnt <= div_cnt + 2'd1;
    wire core_clk = div_cnt[1];

    reg [7:0] por = 8'd0;
    always @(posedge core_clk)
        if (!(&por)) por <= por + 8'd1;
    wire core_reset_n = &por;

    // b1 = mclk/8, matching the board's BCLK divider.
    reg [2:0] b1div = 3'd0;
    always @(posedge mclk) b1div <= b1div + 3'd1;
    wire b1 = b1div[2];

    // ---- transmitter stimulus ---------------------------------------------
    wire spdif_out;
    wire [15:0] tx_packed;
    spdif_tx #(.VOLUME_GAIN_Q8(256)) u_tx (
        .clk(core_clk), .reset_n(core_reset_n),
        .sample_valid(1'b1), .sample_in(16'h1234),
        .sample_pop(), .spdif_out(spdif_out),
        .dbg_out_clip(), .dbg_packed_sample(tx_packed)
    );

    reg inject = 1'b0;
    wire [15:0] packed_to_dut = inject ? 16'h5678 : tx_packed;

    // Fixed diagnostic fields let us verify ch1 packing after synchronization.
    wire [31:0] dbg_bclk = {8'hB1, 16'h1234, 4'd1, 4'd2, 4'd3};
    wire [7:0]  dbg_core = {4'd4, 4'd5};

    // ---- device under test -------------------------------------------------
    wire [10*32-1:0] probes;
    spdif_debug dut (
        .mclk(mclk), .reset_e2_n(reset_e2_n),
        .sig_d20(spdif_out), .sig_b1(b1),
        .core_clk(core_clk),
        .dbg_packed_sample(packed_to_dut),
        .dbg_bclk(dbg_bclk), .dbg_core(dbg_core),
        .dbg_peq_clip(4'd0),
        .dbg_fifo_level(11'd0), .dbg_fifo_min(11'd0), .dbg_fifo_max(11'd0),
        .probes(probes)
    );

    wire [31:0] ch0 = probes[31:0];
    wire [31:0] ch1 = probes[63:32];
    wire [31:0] ch2 = probes[95:64];
    wire [31:0] ch3 = probes[127:96];
    wire [31:0] ch4 = probes[159:128];
    wire [31:0] ch5 = probes[191:160];
    wire [31:0] ch6 = probes[223:192];
    wire [31:0] ch7 = probes[255:224];

    integer d20_got = 0;
    integer errors = 0;
    integer mismatch_before = 0;

    always @(posedge mclk)
        if (reset_e2_n && dut.u_rx_d20.valid)
            d20_got <= d20_got + 1;

    task check;
        input condition;
        input [255:0] msg;
        begin
            if (!condition) begin
                $display("ERROR %0s", msg);
                errors = errors + 1;
            end
        end
    endtask

    initial begin
        repeat (16) @(posedge mclk);
        reset_e2_n <= 1'b1;

        // Mismatch is counted only after lock, so a matching stream must keep
        // the counter at zero even if the decoder sees a false preamble first.
        wait (d20_got >= 40);
        #1;
        check(dut.u_rx_d20.lock, "d20 decoder did not lock");
        check(dut.d20_mismatch == 8'd0, "mismatch on matching payload");
        mismatch_before = dut.d20_mismatch;

        wait (d20_got >= 60);
        #1;
        check(dut.d20_mismatch == mismatch_before,
              "mismatch increased with matching payload");

        // Break the expected payload; the next valid subframes must be counted.
        inject <= 1'b1;
        wait (d20_got >= 80);
        #1;
        check(dut.d20_mismatch > mismatch_before,
              "d20_mismatch did not increment on wrong payload");

        // Channel layout must remain byte-for-byte compatible with the old top.
        check(ch0[31:24] == 8'hA5, "ch0 signature");
        check(ch1[31:24] == 8'h5A, "ch1 signature");
        check(ch1[19:16] == 4'd1, "ch1 in_clip field");
        check(ch1[15:12] == 4'd4, "ch1 out_clip field");
        check(ch1[11:8]  == 4'd2, "ch1 wr_drop field");
        check(ch1[7:4]   == 4'd5, "ch1 rd_und field");
        check(ch1[3:0]   == 4'd3, "ch1 in_jump field");
        // ch2/ch3/ch4 are the jitter-stat data channels ({C2/C3/C4, min, max,
        // counter}); the 5A5A signature lives on ch6 only.  On this TB's clean
        // clocks: d20 both-edge intervals span 4 (bit=1) / 8 (bit=0) / 12
        // (preamble) ref_clk cycles, BCLK rising interval is 8, and no bad
        // intervals are recorded.  Values match the flashed board exactly.
        check(ch2[31:24] == 8'hC2, "ch2 signature");
        check(ch2[23:20] == 4'd4,  "ch2 d20 interval min");
        check(ch2[19:16] == 4'd12, "ch2 d20 interval max");
        check(ch2[15:0]  == 16'd0, "ch2 d20 anomaly count");
        check(ch3[31:24] == 8'hC3, "ch3 signature");
        check(ch3[23:20] == 4'd8,  "ch3 bclk interval min");
        check(ch3[19:16] == 4'd8,  "ch3 bclk interval max");
        check(ch3[15:0]  == 16'd0, "ch3 bclk deviation count");
        check(ch4[31:24] == 8'hC4, "ch4 signature");
        check(ch4[23:0]  == 24'd0, "ch4 bad-interval stats clean");

        // ch5 = {C5, peq_clip[11:8], 0, d20_pre[6:4]}; pre is Z=0/X=1/Y=2
        check(ch5[31:16] == 16'h00C5, "ch5 signature");
        check(ch5[11:8]  == 4'd0,     "ch5 peq_clip clean");
        check(ch5[6:4]   <= 3'd2,     "ch5 d20_pre in range");
        check(ch6 == 32'h5A5A5A5A, "ch6 signature");
        check(ch7 == 32'hA5A5A5A5, "ch7 signature");

        if (errors == 0)
            $display("RESULT: PASS d20_got=%0d mismatch=%0d", d20_got, dut.d20_mismatch);
        else
            $display("RESULT: FAIL errors=%0d", errors);
        $finish;
    end

    initial begin
        repeat (200000) @(posedge mclk);
        $display("RESULT: FAIL timeout d20_got=%0d", d20_got);
        $finish;
    end

endmodule