`timescale 1ns / 1ps
// Parameter corner cases for datapath_ila_bram:
//   A: POST_LEN=0, PRE_MIN=0  -> trigger freezes immediately, window is
//      pure pre-trigger history; trigger with zero history is accepted.
//   B: POST_LEN=1, PRE_MIN=0  -> the sample on the trigger cycle is the
//      single post sample and freezes at once.
module tb_datapath_ila_bram_params;
    reg clk = 1'b0;
    reg rd_clk = 1'b0;
    integer errors = 0;

    always #5  clk    = ~clk;
    always #17 rd_clk = ~rd_clk;

    task check(input [31:0] got, input [31:0] exp, input [255:0] what);
        begin
            if (got !== exp) begin
                errors = errors + 1;
                $display("FAIL %0s: got %0d exp %0d", what, got, exp);
            end
        end
    endtask

    // ---- DUT A: POST_LEN=0 -------------------------------------------------
    reg         a_reset_n = 1'b0, a_arm = 1'b0, a_valid = 1'b0, a_trig = 1'b0;
    reg  [31:0] a_data = 32'd0;
    reg         a_rewind = 1'b0, a_advance = 1'b0;
    wire [31:0] a_rd_data, a_len, a_off;
    wire        a_frozen, a_frozen_rd;

    datapath_ila_bram #(.DATA_W(32), .DEPTH(8), .POST_LEN(0), .PRE_MIN(0)) dut_a (
        .clk(clk), .reset_n(a_reset_n), .arm(a_arm), .capture_en(1'b1),
        .sample_valid(a_valid), .data(a_data), .trigger(a_trig),
        .rd_clk(rd_clk), .rd_rewind(a_rewind), .rd_advance(a_advance),
        .rd_data(a_rd_data), .triggered_rd(), .frozen_rd(a_frozen_rd),
        .triggered(), .frozen(a_frozen), .sample_count(), .last_data(),
        .trigger_snapshot(), .capture_len(a_len), .trig_offset(a_off)
    );

    // ---- DUT B: POST_LEN=1 -------------------------------------------------
    reg         b_reset_n = 1'b0, b_arm = 1'b0, b_valid = 1'b0, b_trig = 1'b0;
    reg  [31:0] b_data = 32'd0;
    reg         b_rewind = 1'b0, b_advance = 1'b0;
    wire [31:0] b_rd_data, b_len, b_off;
    wire        b_frozen, b_frozen_rd;

    datapath_ila_bram #(.DATA_W(32), .DEPTH(8), .POST_LEN(1), .PRE_MIN(0)) dut_b (
        .clk(clk), .reset_n(b_reset_n), .arm(b_arm), .capture_en(1'b1),
        .sample_valid(b_valid), .data(b_data), .trigger(b_trig),
        .rd_clk(rd_clk), .rd_rewind(b_rewind), .rd_advance(b_advance),
        .rd_data(b_rd_data), .triggered_rd(), .frozen_rd(b_frozen_rd),
        .triggered(), .frozen(b_frozen), .sample_count(), .last_data(),
        .trigger_snapshot(), .capture_len(b_len), .trig_offset(b_off)
    );


    // ---- DUT C: minimal DEPTH=2, POST_LEN=1, PRE_MIN=2 (=DEPTH) ----------
    reg         c_reset_n = 1'b0, c_valid = 1'b0, c_trig = 1'b0;
    reg  [31:0] c_data = 32'd0;
    reg         c_rewind = 1'b0, c_advance = 1'b0;
    wire [31:0] c_rd_data, c_len, c_off;
    wire        c_frozen, c_frozen_rd, c_triggered;

    datapath_ila_bram #(.DATA_W(32), .DEPTH(2), .POST_LEN(1), .PRE_MIN(2)) dut_c (
        .clk(clk), .reset_n(c_reset_n), .arm(1'b0), .capture_en(1'b1),
        .sample_valid(c_valid), .data(c_data), .trigger(c_trig),
        .rd_clk(rd_clk), .rd_rewind(c_rewind), .rd_advance(c_advance),
        .rd_data(c_rd_data), .triggered_rd(), .frozen_rd(c_frozen_rd),
        .triggered(c_triggered), .frozen(c_frozen), .sample_count(),
        .last_data(), .trigger_snapshot(), .capture_len(c_len),
        .trig_offset(c_off)
    );

    // ---- DUT D: POST_LEN=DEPTH-1 (max), PRE_MIN=DEPTH (max) ---------------
    reg         d_reset_n = 1'b0, d_valid = 1'b0, d_trig = 1'b0;
    reg  [31:0] d_data = 32'd0;
    reg         d_rewind = 1'b0, d_advance = 1'b0;
    wire [31:0] d_rd_data, d_len, d_off;
    wire        d_frozen, d_frozen_rd, d_triggered;

    datapath_ila_bram #(.DATA_W(32), .DEPTH(8), .POST_LEN(7), .PRE_MIN(8)) dut_d (
        .clk(clk), .reset_n(d_reset_n), .arm(1'b0), .capture_en(1'b1),
        .sample_valid(d_valid), .data(d_data), .trigger(d_trig),
        .rd_clk(rd_clk), .rd_rewind(d_rewind), .rd_advance(d_advance),
        .rd_data(d_rd_data), .triggered_rd(), .frozen_rd(d_frozen_rd),
        .triggered(d_triggered), .frozen(d_frozen), .sample_count(),
        .last_data(), .trigger_snapshot(), .capture_len(d_len),
        .trig_offset(d_off)
    );

    integer i;

    task a_push(input [31:0] v);
        begin
            @(negedge clk); a_data = v; a_valid = 1'b1;
            @(negedge clk); a_valid = 1'b0;
        end
    endtask

    task b_push(input [31:0] v);
        begin
            @(negedge clk); b_data = v; b_valid = 1'b1;
            @(negedge clk); b_valid = 1'b0;
        end
    endtask

    initial begin
        repeat (4) @(posedge clk);
        a_reset_n = 1'b1; b_reset_n = 1'b1; c_reset_n = 1'b1; d_reset_n = 1'b1;

        // A: zero-history trigger (PRE_MIN=0, POST_LEN=0) freezes at once
        // with an empty window.
        @(negedge clk); a_trig = 1'b1;
        @(negedge clk); a_trig = 1'b0;
        repeat (2) @(posedge clk);
        check({31'd0, a_frozen}, 1, "A zero-history freeze");
        check(a_len, 0, "A zero-history capture_len");

        // A: re-arm, 3 samples, trigger -> window is exactly those 3.
        @(negedge clk); a_arm = 1'b1;
        @(negedge clk); a_arm = 1'b0;
        a_push(11); a_push(12); a_push(13);
        @(negedge clk); a_trig = 1'b1;
        @(negedge clk); a_trig = 1'b0;
        repeat (2) @(posedge clk);
        check({31'd0, a_frozen}, 1, "A POST_LEN=0 freeze");
        check(a_len, 3, "A capture_len");
        check(a_off, 3, "A trig_offset at end");
        wait (a_frozen_rd === 1'b1);
        @(negedge rd_clk); a_rewind = 1'b1;
        @(negedge rd_clk); a_rewind = 1'b0;
        repeat (2) @(posedge rd_clk); #1;
        check(a_rd_data, 11, "A window[0]");
        @(negedge rd_clk); a_advance = 1'b1;
        @(negedge rd_clk); a_advance = 1'b0;
        @(posedge rd_clk); #1;
        check(a_rd_data, 12, "A window[1]");
        @(negedge rd_clk); a_advance = 1'b1;
        @(negedge rd_clk); a_advance = 1'b0;
        @(posedge rd_clk); #1;
        check(a_rd_data, 13, "A window[2]");

        // B: POST_LEN=1, trigger on the same cycle as a sample.
        b_push(21); b_push(22);
        @(negedge clk); b_data = 23; b_valid = 1'b1; b_trig = 1'b1;
        @(negedge clk); b_valid = 1'b0; b_trig = 1'b0;
        repeat (2) @(posedge clk);
        check({31'd0, b_frozen}, 1, "B POST_LEN=1 freeze");
        check(b_len, 3, "B capture_len");
        check(b_off, 2, "B trig_offset");
        wait (b_frozen_rd === 1'b1);
        @(negedge rd_clk); b_rewind = 1'b1;
        @(negedge rd_clk); b_rewind = 1'b0;
        repeat (2) @(posedge rd_clk); #1;
        check(b_rd_data, 21, "B window[0]");
        @(negedge rd_clk); b_advance = 1'b1;
        @(negedge rd_clk); b_advance = 1'b0;
        @(posedge rd_clk); #1;
        check(b_rd_data, 22, "B window[1]");
        @(negedge rd_clk); b_advance = 1'b1;
        @(negedge rd_clk); b_advance = 1'b0;
        @(posedge rd_clk); #1;
        check(b_rd_data, 23, "B window[2] is trigger-cycle sample");


        // C: DEPTH=2 minimal. 1 sample -> trigger rejected (PRE_MIN=2);
        // 2 samples -> accepted, pre_len capped at DEPTH-POST_LEN=1.
        @(negedge clk); c_data = 31; c_valid = 1'b1;
        @(negedge clk); c_valid = 1'b0; c_trig = 1'b1;
        @(negedge clk); c_trig = 1'b0;
        repeat (2) @(posedge clk);
        check({31'd0, c_triggered}, 0, "C PRE_MIN=DEPTH not yet reached");
        @(negedge clk); c_data = 32; c_valid = 1'b1;
        @(negedge clk); c_valid = 1'b0; c_trig = 1'b1;
        @(negedge clk); c_trig = 1'b0;
        @(negedge clk); c_data = 33; c_valid = 1'b1;
        @(negedge clk); c_valid = 1'b0;
        repeat (2) @(posedge clk);
        check({31'd0, c_frozen}, 1, "C DEPTH=2 frozen");
        check(c_len, 2, "C capture_len");
        check(c_off, 1, "C trig_offset");
        wait (c_frozen_rd === 1'b1);
        @(negedge rd_clk); c_rewind = 1'b1;
        @(negedge rd_clk); c_rewind = 1'b0;
        repeat (2) @(posedge rd_clk); #1;
        check(c_rd_data, 32, "C window[0] is last pre sample");
        @(negedge rd_clk); c_advance = 1'b1;
        @(negedge rd_clk); c_advance = 1'b0;
        @(posedge rd_clk); #1;
        check(c_rd_data, 33, "C window[1] post sample");

        // D: POST_LEN=DEPTH-1, PRE_MIN=DEPTH. Window is 1 pre + 7 post.
        for (i = 40; i < 47; i = i + 1) begin
            @(negedge clk); d_data = i[31:0]; d_valid = 1'b1;
            @(negedge clk); d_valid = 1'b0;
        end
        @(negedge clk); d_trig = 1'b1;
        @(negedge clk); d_trig = 1'b0;
        repeat (2) @(posedge clk);
        check({31'd0, d_triggered}, 0, "D PRE_MIN=DEPTH not yet reached");
        @(negedge clk); d_data = 47; d_valid = 1'b1;
        @(negedge clk); d_valid = 1'b0; d_trig = 1'b1;
        @(negedge clk); d_trig = 1'b0;
        for (i = 48; i < 55; i = i + 1) begin
            @(negedge clk); d_data = i[31:0]; d_valid = 1'b1;
            @(negedge clk); d_valid = 1'b0;
        end
        repeat (2) @(posedge clk);
        check({31'd0, d_frozen}, 1, "D max POST_LEN frozen");
        check(d_len, 8, "D capture_len = DEPTH");
        check(d_off, 1, "D trig_offset");
        wait (d_frozen_rd === 1'b1);
        @(negedge rd_clk); d_rewind = 1'b1;
        @(negedge rd_clk); d_rewind = 1'b0;
        repeat (2) @(posedge rd_clk); #1;
        for (i = 47; i < 55; i = i + 1) begin
            check(d_rd_data, i[31:0], "D window sample");
            @(negedge rd_clk); d_advance = 1'b1;
            @(negedge rd_clk); d_advance = 1'b0;
            @(posedge rd_clk); #1;
        end

        if (errors == 0)
            $display("RESULT: PASS datapath_ila_bram_params");
        else begin
            $display("RESULT: FAIL datapath_ila_bram_params errors=%0d", errors);
            $fatal(1, "tb_datapath_ila_bram_params failed");
        end
        $finish;
    end

    initial begin
        #200000;
        $display("RESULT: FAIL datapath_ila_bram_params timeout");
        $fatal(1, "tb_datapath_ila_bram_params failed");
    end
endmodule
