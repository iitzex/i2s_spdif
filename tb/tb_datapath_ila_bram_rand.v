`timescale 1ns / 1ps
// Randomised window-content check for datapath_ila_bram.
//
// Each round arms the DUT, then drives random sample_valid / trigger /
// capture_en gaps with unique sample values. A monitor records every stored
// sample and the acceptance point; once FROZEN, the readout window must
// equal the corresponding slice of the recorded stream:
//   stream[accept_n - pre_len .. accept_n + POST_LEN)
// where accept_n is the number of samples stored before the acceptance
// cycle and pre_len = min(accept_n, DEPTH - POST_LEN).
module tb_datapath_ila_bram_rand;
`ifdef CFG_DEPTH
    localparam DEPTH = `CFG_DEPTH;
`else
    localparam DEPTH = 16;
`endif
`ifdef CFG_POST
    localparam POST_LEN = `CFG_POST;
`else
    localparam POST_LEN = 4;
`endif
`ifdef CFG_PRE
    localparam PRE_MIN = `CFG_PRE;
`else
    localparam PRE_MIN = 4;
`endif

    reg clk = 1'b0;
    reg rd_clk = 1'b0;
    reg reset_n = 1'b0;
    reg arm = 1'b0;
    reg capture_en = 1'b1;
    reg sample_valid = 1'b0;
    reg [31:0] data = 32'd0;
    reg trigger = 1'b0;
    reg rd_rewind = 1'b0;
    reg rd_advance = 1'b0;
    wire [31:0] rd_data;
    wire frozen, frozen_rd;
    wire [31:0] capture_len, trig_offset;

    integer errors = 0;
    integer seed = 32'hC0FFEE;
    integer rounds = 30;
    integer seed0;
    integer round, i, cycles;
    integer stream [0:65535];
    integer n_stored;
    integer accept_n;
    integer pre_len;
    integer next_val;
    reg [31:0] r;

    datapath_ila_bram #(
        .DATA_W(32), .DEPTH(DEPTH), .POST_LEN(POST_LEN), .PRE_MIN(PRE_MIN)
    ) dut (
        .clk(clk), .reset_n(reset_n), .arm(arm), .capture_en(capture_en),
        .sample_valid(sample_valid), .data(data), .trigger(trigger),
        .rd_clk(rd_clk), .rd_rewind(rd_rewind), .rd_advance(rd_advance),
        .rd_data(rd_data), .triggered_rd(), .frozen_rd(frozen_rd),
        .triggered(), .frozen(frozen), .sample_count(), .last_data(),
        .trigger_snapshot(), .capture_len(capture_len),
        .trig_offset(trig_offset)
    );

    always #5  clk    = ~clk;
    always #13 rd_clk = ~rd_clk;

    // Monitor: record stored samples and the acceptance point. Inputs are
    // driven on negedge, so sampling them on posedge is race-free.
    always @(posedge clk) begin
        if (reset_n && !arm) begin
            if (dut.trig_accept)
                accept_n = n_stored;
            if (dut.wr_en) begin
                stream[n_stored] = data;
                n_stored = n_stored + 1;
            end
        end
    end

    task check(input [31:0] got, input [31:0] exp, input [255:0] what);
        begin
            if (got !== exp) begin
                errors = errors + 1;
                $display("FAIL round %0d %0s: got %0d exp %0d",
                         round, what, got, exp);
            end
        end
    endtask

    initial begin
        if (!$value$plusargs("SEED=%d", seed)) seed = 32'hC0FFEE;
        if (!$value$plusargs("ROUNDS=%d", rounds)) rounds = 30;
        seed0 = seed;
        repeat (4) @(posedge clk);
        reset_n = 1'b1;
        next_val = 1;

        for (round = 0; round < rounds; round = round + 1) begin
            // Arm and reset the model.
            @(negedge clk);
            arm = 1'b1; trigger = 1'b0; sample_valid = 1'b0; capture_en = 1'b1;
            @(negedge clk);
            arm = 1'b0;
            n_stored = 0;
            accept_n = -1;

            // Random drive until frozen; force progress near the end so
            // every round terminates in a capture.
            cycles = 0;
            while (!frozen && cycles < 400) begin
                @(negedge clk);
                r = $random(seed);
                if (cycles > 200) begin
                    capture_en   = 1'b1;
                    sample_valid = 1'b1;
                    trigger      = 1'b1;
                end else begin
                    capture_en   = (r[3:0] != 4'd0);        // occasional gaps
                    sample_valid = r[4] | r[5];             // ~75% valid
                    trigger      = (r[11:6] == 6'd0);       // rare trigger
                end
                data = next_val[31:0];
                if (sample_valid && capture_en)
                    next_val = next_val + 1;
                cycles = cycles + 1;
            end
            @(negedge clk);
            sample_valid = 1'b0; trigger = 1'b0; capture_en = 1'b1;

            if (!frozen) begin
                errors = errors + 1;
                $display("FAIL round %0d: never froze", round);
            end else begin
                pre_len = (accept_n < (DEPTH - POST_LEN)) ?
                          accept_n : (DEPTH - POST_LEN);
                check(capture_len, pre_len + POST_LEN, "capture_len");
                check(trig_offset, pre_len, "trig_offset");

                wait (frozen_rd === 1'b1);
                @(negedge rd_clk); rd_rewind = 1'b1;
                @(negedge rd_clk); rd_rewind = 1'b0;
                repeat (2) @(posedge rd_clk); #1;
                for (i = 0; i < pre_len + POST_LEN; i = i + 1) begin
                    check(rd_data, stream[accept_n - pre_len + i],
                          "window sample");
                    @(negedge rd_clk); rd_advance = 1'b1;
                    @(negedge rd_clk); rd_advance = 1'b0;
                    @(posedge rd_clk); #1;
                end
            end
        end

        if (errors == 0)
            $display("RESULT: PASS datapath_ila_bram_rand (%0d rounds DEPTH=%0d POST=%0d PRE=%0d seed=%0d)",
                     rounds, DEPTH, POST_LEN, PRE_MIN, seed0);
        else begin
            $display("RESULT: FAIL datapath_ila_bram_rand errors=%0d", errors);
            $fatal(1, "tb_datapath_ila_bram_rand failed");
        end
        $finish;
    end

    initial begin
        #50000000;
        $display("RESULT: FAIL datapath_ila_bram_rand timeout");
        $fatal(1, "tb_datapath_ila_bram_rand failed");
    end
endmodule
