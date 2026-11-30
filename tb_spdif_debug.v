// Self-check for the board debug block.
// A real spdif_tx stream feeds both k18 and sig_d20, so the d20 payload
// comparison is exercised against the exact net the board observes. Then a
// deliberately wrong expected payload must increment d20_mismatch.
`timescale 1ns / 1ps

module tb_spdif_debug;
    reg e2 = 1'b0;
    always #22.321 e2 = ~e2;              // 22.4 MHz reference

    reg reset_e2_n = 1'b0;

    // core_clk = e2/4, as on the board.
    reg [1:0] div_cnt = 2'd0;
    always @(posedge e2) div_cnt <= div_cnt + 2'd1;
    wire core_clk = div_cnt[1];

    reg [7:0] por = 8'd0;
    always @(posedge core_clk)
        if (!(&por)) por <= por + 8'd1;
    wire core_reset_n = &por;

    // b1 = e2/8, matching the board's BCLK divider.
    reg [2:0] b1div = 3'd0;
    always @(posedge e2) b1div <= b1div + 3'd1;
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
    wire [8*32-1:0] probes;
    spdif_debug dut (
        .e2(e2), .reset_e2_n(reset_e2_n),
        .k18(spdif_out), .sig_d20(spdif_out), .sig_b1(b1),
        .dbg_packed_sample(packed_to_dut),
        .dbg_bclk(dbg_bclk), .dbg_core(dbg_core),
        .probes(probes)
    );

    wire [31:0] ch0 = probes[31:0];
    wire [31:0] ch1 = probes[63:32];
    wire [31:0] ch5 = probes[191:160];
    wire [31:0] ch6 = probes[223:192];
    wire [31:0] ch7 = probes[255:224];

    integer d20_got = 0;
    integer errors = 0;
    integer mismatch_before = 0;

    always @(posedge e2)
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
        repeat (16) @(posedge e2);
        reset_e2_n <= 1'b1;

        // Mismatch is counted only after lock, so a matching stream must keep
        // the counter at zero even if the decoder sees a false preamble first.
        wait (d20_got >= 40);
        #1;
        check(dut.u_rx_d20.lock, "d20 decoder did not lock");
        check(dut.d20_mismatch == 8'd0, "mismatch on matching payload");
        check(dut.k_total > 0, "k18 decoder counted no subframes");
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
        check(ch5[31:16] == dut.k_total, "ch5 k_total field");
        check(ch6 == 32'h5A5A5A5A, "ch6 signature");
        check(ch7 == 32'hA5A5A5A5, "ch7 signature");

        if (errors == 0)
            $display("RESULT: PASS d20_got=%0d mismatch=%0d k_total=%0d",
                     d20_got, dut.d20_mismatch, dut.k_total);
        else
            $display("RESULT: FAIL errors=%0d", errors);
        $finish;
    end

    initial begin
        repeat (200000) @(posedge e2);
        $display("RESULT: FAIL timeout d20_got=%0d", d20_got);
        $finish;
    end

endmodule
