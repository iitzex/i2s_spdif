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

    reg clk25 = 1'b0;
    always #20 clk25 = ~clk25;         // 25 MHz reference (the por25 counter)
    reg inject = 1'b0;
    wire [15:0] packed_to_dut = inject ? 16'h5678 : tx_packed;

    // Fixed diagnostic fields let us verify ch1 packing after synchronization.
    wire [31:0] dbg_bclk = {8'hB1, 16'h1234, 4'd1, 4'd2, 4'd3};
    wire [7:0]  dbg_core = {4'd4, 4'd5};
    wire [31:0] dbg_gap  = {8'hF3, 8'h45, 16'h1234};

    // ---- device under test -------------------------------------------------
    wire [12*32-1:0] probes;
    spdif_debug dut (
        .mclk(mclk), .reset_e2_n(reset_e2_n),
        .clk25(clk25),
        .sig_spdif(spdif_out), .sig_b1(b1),
        .core_clk(core_clk),
        .dbg_packed_sample(packed_to_dut),
        .dbg_bclk(dbg_bclk), .dbg_core(dbg_core),
        .dbg_gap(dbg_gap),
        .dbg_peq_clip(4'd0),
        .dbg_peq_clip_cnt(24'hABCDEF),
        .dbg_fifo_level(12'd0), .dbg_fifo_min(12'd0), .dbg_fifo_max(12'd0),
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
    wire [31:0] ch10 = probes[351:320];
    wire [31:0] ch11 = probes[383:352];

    integer spdif_got = 0;
    integer errors = 0;
    integer mismatch_before = 0;

    always @(posedge mclk)
        if (reset_e2_n && dut.u_rx_spdif.valid)
            spdif_got <= spdif_got + 1;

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
        wait (spdif_got >= 40);
        #1;
        check(dut.u_rx_spdif.lock, "spdif decoder did not lock");
        // ---- lock-loss injection: flip a frame's decoded bit 0 -----------
        // (the frame parity then fails -> good_cnt resets -> the lock drops
        // -> spdif_unlock counts; model-level injection: BMC-level din
        // corruption flips TWO decoded bits per run, so the parity holds)
        begin
            integer wi;
            force dut.u_rx_spdif.dec_sf = {dut.u_rx_spdif.dec_sf[27:1],
                                           ~dut.u_rx_spdif.dec_sf[0]};
            wait (dut.u_rx_spdif.dec_half == 7'd63);
            repeat (8) @(posedge mclk);
            release dut.u_rx_spdif.dec_sf;
            // the lock drops after good_cnt < 8 (8 more corrupted frames)
            repeat (1400) @(posedge mclk);
            if (dut.u_rx_spdif.lock) begin
                $display("FAIL rx lock did not drop after sustained corruption");
                errors = errors + 1;
            end else
                $display("ok    rx lock dropped (sustained parity errors)");
            if (dut.spdif_unlock == 8'd0) begin
                $display("FAIL spdif_unlock did not count the lock loss");
                errors = errors + 1;
            end else
                $display("ok    spdif_unlock=%0d after the lock loss",
                         dut.spdif_unlock);
            // the clean stream re-locks
            repeat (4000) @(posedge mclk);
            if (!dut.u_rx_spdif.lock) begin
                $display("FAIL rx did not re-lock after the corruption release");
                errors = errors + 1;
            end else
                $display("ok    rx re-locked after the corruption release");
        end
        check(dut.spdif_mismatch == 8'd0, "mismatch on matching payload");
        mismatch_before = dut.spdif_mismatch;

        wait (spdif_got >= 60);
        #1;
        check(dut.spdif_mismatch == mismatch_before,
              "mismatch increased with matching payload");

        // Break the expected payload; the next valid subframes must be counted.
        inject <= 1'b1;
        wait (spdif_got >= 80);
        #1;
        check(dut.spdif_mismatch > mismatch_before,
              "spdif_mismatch did not increment on wrong payload");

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
        // clocks: spdif_out both-edge intervals span 4 (bit=1) / 8 (bit=0) / 12
        // (preamble) ref_clk cycles, BCLK rising interval is 8, and no bad
        // intervals are recorded.  Values match the flashed board exactly.
        check(ch2[31:24] == 8'hC2, "ch2 signature");
        check(ch2[23:20] == 4'd4,  "ch2 spdif_out interval min");
        check(ch2[19:16] == 4'd12, "ch2 spdif_out interval max");
        check(ch2[15:0]  == 16'd0, "ch2 spdif_out anomaly count");
        check(ch3[31:24] == 8'hC3, "ch3 signature");
        check(ch3[23:20] == 4'd8,  "ch3 bclk interval min");
        check(ch3[19:16] == 4'd8,  "ch3 bclk interval max");
        check(ch3[15:0]  == 16'd0, "ch3 bclk deviation count");
        check(ch4[31:24] == 8'hC4, "ch4 signature");
        check(ch4[23:0]  == 24'd0, "ch4 bad-interval stats clean");

        // ch5 = {C5, peq_clip[11:8], 0, spdif_pre[6:4]}; pre is Z=0/X=1/Y=2
        check(ch5[31:16] == 16'h00C5, "ch5 signature");
        check(ch5[11:8]  == 4'd0,     "ch5 peq_clip clean");
        check(ch5[6:4]   <= 3'd2,     "ch5 spdif_pre in range");
        // ch6 = {D2, spdif_sample[23:8], lock, ever_det, valid_cnt[3:0], 00}:
        // decoder health + demodulated audio; the stream matches the encoder
        // payload, so the decoded word must equal the TX-packed sample.
        check(ch6[31:24] == 8'hD2,     "ch6 signature");
        check(ch6[23:8]  == 16'h1234,  "ch6 decoded sample");
        check(ch6[7]     == 1'b1,      "ch6 decoder locked");
        check(ch6[6]     == 1'b1,      "ch6 ever_det sticky");
        check(ch7[31:24] == 8'hE5,     "ch7 signature");
        // ch10 = {F3, wr_gap_sat, wr_gap_max}; the source write-gap channel.
        check(ch10 == 32'hF3451234, "ch10 write-gap telemetry");
        // ch11 = {F4, peq_clip_cnt[23:0]}; free-running PEQ clip counter.
        check(ch11 == 32'hF4ABCDEF, "ch11 PEQ clip counter");

        if (errors == 0)
            $display("RESULT: PASS spdif_got=%0d mismatch=%0d", spdif_got, dut.spdif_mismatch);
        else begin
            $display("RESULT: FAIL errors=%0d", errors);
            $fatal(1, "tb_spdif_debug failed");
        end
        $finish;
    end

    initial begin
        repeat (200000) @(posedge mclk);
        $display("RESULT: FAIL timeout spdif_got=%0d", spdif_got);
        $fatal(1, "tb_spdif_debug failed");
    end

endmodule