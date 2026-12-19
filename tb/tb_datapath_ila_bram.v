`timescale 1ns / 1ps
// Self-check for datapath_ila_bram: rolling pre-trigger history, early
// trigger rejection, post-trigger countdown + freeze, circular window
// readout via rewind/advance, and re-arm.
//
// DEPTH=16, POST_LEN=4, PRE_MIN=4. Sample values are their sequence number
// so the expected window contents are obvious.
module tb_datapath_ila_bram;
    reg         clk = 1'b0;
    reg         rd_clk = 1'b0;
    reg         reset_n = 1'b0;
    reg         arm = 1'b0;
    reg         capture_en = 1'b1;
    reg         sample_valid = 1'b0;
    reg  [31:0] data = 32'd0;
    reg         trigger = 1'b0;
    reg         rd_rewind = 1'b0;
    reg         rd_advance = 1'b0;
    reg         rd_burst_start = 1'b0;
    wire        rd_burst_valid, rd_burst_done;
    wire [31:0] rd_data;
    wire        triggered_rd, frozen_rd;
    wire        triggered, frozen;
    wire [31:0] sample_count, capture_len, trig_offset;
    wire [31:0] last_data, trigger_snapshot;

    integer errors = 0;
    integer i, j;

    datapath_ila_bram #(
        .DATA_W(32), .DEPTH(16), .POST_LEN(4), .PRE_MIN(4)
    ) dut (
        .clk(clk), .reset_n(reset_n), .arm(arm),
        .capture_en(capture_en), .sample_valid(sample_valid),
        .data(data), .trigger(trigger),
        .rd_clk(rd_clk), .rd_rewind(rd_rewind), .rd_advance(rd_advance),
        .rd_burst_start(rd_burst_start), .rd_burst_valid(rd_burst_valid),
        .rd_burst_done(rd_burst_done),
        .rd_data(rd_data), .triggered_rd(triggered_rd), .frozen_rd(frozen_rd),
        .triggered(triggered), .frozen(frozen),
        .sample_count(sample_count), .last_data(last_data),
        .trigger_snapshot(trigger_snapshot),
        .capture_len(capture_len), .trig_offset(trig_offset)
    );

    always #5  clk    = ~clk;     // 100 MHz sample domain
    always #17 rd_clk = ~rd_clk;  // unrelated JTAG-ish domain

    task check(input [31:0] got, input [31:0] exp, input [255:0] what);
        begin
            if (got !== exp) begin
                errors = errors + 1;
                $display("FAIL %0s: got %0d exp %0d", what, got, exp);
            end
        end
    endtask

    // One sample on the next clk edge.
    task push(input [31:0] v);
        begin
            @(negedge clk); data = v; sample_valid = 1'b1;
            @(negedge clk); sample_valid = 1'b0;
        end
    endtask

    // Read one sample: rd_data must already hold it; then advance.
    task read_expect(input [31:0] exp);
        begin
            check(rd_data, exp, "window sample");
            @(negedge rd_clk); rd_advance = 1'b1;
            @(negedge rd_clk); rd_advance = 1'b0;
            // registered BRAM read: rd_data settles one rd_clk after advance
            @(posedge rd_clk); #1;
        end
    endtask

    task rewind;
        begin
            @(negedge rd_clk); rd_rewind = 1'b1;
            @(negedge rd_clk); rd_rewind = 1'b0;
            @(posedge rd_clk); #1;
            @(posedge rd_clk); #1;
        end
    endtask

    initial begin
        // ---- reset + early trigger rejection ------------------------------
        repeat (4) @(posedge clk);
        reset_n = 1'b1;
        push(100); push(101);
        // Only 2 samples of history (< PRE_MIN=4): trigger must be ignored.
        @(negedge clk); trigger = 1'b1;
        @(negedge clk); trigger = 1'b0;
        repeat (2) @(posedge clk);
        check({31'd0, triggered}, 0, "early trigger rejected");

        // ---- fill past DEPTH so the window wraps --------------------------
        // Sequence so far: 100,101. Push 102..119 (total 20 samples);
        // wr_ptr wraps at 16. Then trigger with no sample that cycle:
        // pre_len = min(20, 16-4) = 12, window = last 12 pre samples
        // (108..119) + 4 post samples (200..203).
        for (i = 102; i < 120; i = i + 1) push(i[31:0]);
        @(negedge clk); trigger = 1'b1; data = 32'hDEAD;
        @(negedge clk); trigger = 1'b0;
        repeat (2) @(posedge clk);
        check({31'd0, triggered}, 1, "trigger accepted");
        check(capture_len, 16, "capture_len");
        check(trig_offset, 12, "trig_offset");
        check(trigger_snapshot, 32'hDEAD, "trigger_snapshot");

        push(200); push(201); push(202);
        check({31'd0, frozen}, 0, "not frozen before post window full");
        push(203);
        repeat (2) @(posedge clk);
        check({31'd0, frozen}, 1, "frozen after POST_LEN samples");

        // Frozen: further samples must not overwrite the window.
        push(300); push(301);
        check(sample_count, 24, "sample_count stops at freeze");

        // Wait for CDC flags, then stream the window out.
        wait (frozen_rd === 1'b1);
        check({31'd0, triggered_rd}, 1, "triggered_rd");
        rewind;
        for (i = 108; i < 120; i = i + 1) read_expect(i[31:0]);
        read_expect(200); read_expect(201); read_expect(202); read_expect(203);

        // Rewind again: readout is repeatable.
        rewind;
        read_expect(108); read_expect(109);

        // ---- re-arm and capture a short-history window --------------------
        @(negedge clk); arm = 1'b1;
        @(negedge clk); arm = 1'b0;
        repeat (2) @(posedge clk);
        check({31'd0, triggered}, 0, "re-arm clears triggered");
        check({31'd0, frozen}, 0, "re-arm clears frozen");
        // 5 samples of history, trigger on the same cycle as sample 504:
        // that sample counts as the first POST sample.
        push(500); push(501); push(502); push(503);
        @(negedge clk); data = 504; sample_valid = 1'b1; trigger = 1'b1;
        @(negedge clk); sample_valid = 1'b0; trigger = 1'b0;
        push(505); push(506); push(507);
        repeat (2) @(posedge clk);
        check({31'd0, frozen}, 1, "second capture frozen");
        // pre_len = 4 (500..503), post = 504..507
        check(capture_len, 8, "second capture_len");
        check(trig_offset, 4, "second trig_offset");
        wait (frozen_rd === 1'b1);
        rewind;
        for (i = 500; i < 508; i = i + 1) read_expect(i[31:0]);

        // ---- capture_en=0: no storage, trigger not accepted ---------------
        @(negedge clk); arm = 1'b1;
        @(negedge clk); arm = 1'b0; capture_en = 1'b0;
        for (i = 600; i < 608; i = i + 1) push(i[31:0]);
        @(negedge clk); trigger = 1'b1;
        @(negedge clk); trigger = 1'b0;
        repeat (2) @(posedge clk);
        check({31'd0, triggered}, 0, "trigger ignored while capture_en=0");
        check(sample_count, 0, "no samples stored while capture_en=0");
        capture_en = 1'b1;
        for (i = 610; i < 614; i = i + 1) push(i[31:0]);
        @(negedge clk); trigger = 1'b1;
        @(negedge clk); trigger = 1'b0;
        for (i = 614; i < 618; i = i + 1) push(i[31:0]);
        repeat (2) @(posedge clk);
        check({31'd0, frozen}, 1, "capture after capture_en re-enabled");
        wait (frozen_rd === 1'b1);
        rewind;
        for (i = 610; i < 618; i = i + 1) read_expect(i[31:0]);

        // ---- trigger held high across re-arm (level signal, e.g. underrun)
        // Arm while trigger=1: acceptance must wait for PRE_MIN history,
        // then fire on its own without a new trigger edge.
        @(negedge clk); arm = 1'b1; trigger = 1'b1;
        @(negedge clk); arm = 1'b0;
        push(700); push(701); push(702);
        check({31'd0, triggered}, 0, "held trigger waits for PRE_MIN");
        push(703);
        repeat (3) @(posedge clk);
        check({31'd0, triggered}, 1, "held trigger fires once history ready");
        for (i = 704; i < 708; i = i + 1) push(i[31:0]);
        @(negedge clk); trigger = 1'b0;
        repeat (2) @(posedge clk);
        check({31'd0, frozen}, 1, "held-trigger capture frozen");
        check(trig_offset, 4, "held-trigger trig_offset");
        wait (frozen_rd === 1'b1);
        rewind;
        for (i = 700; i < 708; i = i + 1) read_expect(i[31:0]);

        // ---- arm during POST aborts; sample_valid gaps in POST ------------
        @(negedge clk); arm = 1'b1;
        @(negedge clk); arm = 1'b0;
        for (i = 800; i < 804; i = i + 1) push(i[31:0]);
        @(negedge clk); trigger = 1'b1;
        @(negedge clk); trigger = 1'b0;
        push(804);
        repeat (6) @(posedge clk);   // gap: no samples, must not freeze
        check({31'd0, frozen}, 0, "POST waits through sample gaps");
        @(negedge clk); arm = 1'b1;  // abort mid-POST
        @(negedge clk); arm = 1'b0;
        repeat (2) @(posedge clk);
        check({31'd0, triggered}, 0, "arm during POST clears triggered");
        check({31'd0, frozen}, 0, "arm during POST clears frozen");
        for (i = 810; i < 814; i = i + 1) push(i[31:0]);
        @(negedge clk); trigger = 1'b1;
        @(negedge clk); trigger = 1'b0;
        push(814);
        repeat (5) @(posedge clk);   // gap inside POST
        push(815); push(816); push(817);
        repeat (2) @(posedge clk);
        check({31'd0, frozen}, 1, "capture with POST gaps frozen");
        wait (frozen_rd === 1'b1);
        rewind;
        for (i = 810; i < 818; i = i + 1) read_expect(i[31:0]);

        // ---- reset mid-POST, then a clean capture; read pointer wraps -----
        @(negedge clk); arm = 1'b1;
        @(negedge clk); arm = 1'b0;
        for (i = 900; i < 904; i = i + 1) push(i[31:0]);
        @(negedge clk); trigger = 1'b1;
        @(negedge clk); trigger = 1'b0;
        push(904);
        @(negedge clk); reset_n = 1'b0;
        repeat (4) @(posedge clk);
        @(negedge clk); reset_n = 1'b1;
        repeat (2) @(posedge clk);
        check({31'd0, triggered}, 0, "reset clears triggered");
        check(sample_count, 0, "reset clears sample_count");
        for (i = 910; i < 914; i = i + 1) push(i[31:0]);
        @(negedge clk); trigger = 1'b1;
        @(negedge clk); trigger = 1'b0;
        for (i = 914; i < 918; i = i + 1) push(i[31:0]);
        repeat (2) @(posedge clk);
        check({31'd0, frozen}, 1, "post-reset capture frozen");
        wait (frozen_rd === 1'b1);
        rewind;
        for (i = 910; i < 918; i = i + 1) read_expect(i[31:0]);
        // Advance through the rest of the buffer (stale contents, unchecked):
        // after DEPTH total advances the pointer wraps back to window start.
        for (i = 0; i < 8; i = i + 1) begin
            @(negedge rd_clk); rd_advance = 1'b1;
            @(negedge rd_clk); rd_advance = 1'b0;
            @(posedge rd_clk); #1;
        end
        read_expect(910);

        // ---- arm + trigger same cycle: arm wins, trigger eaten ------------
        for (i = 1000; i < 1004; i = i + 1) push(i[31:0]);
        @(negedge clk); arm = 1'b1; trigger = 1'b1;
        @(negedge clk); arm = 1'b0; trigger = 1'b0;
        repeat (2) @(posedge clk);
        check({31'd0, triggered}, 0, "arm+trigger same cycle: arm wins");
        check(sample_count, 0, "arm+trigger same cycle: count cleared");

        // ---- trigger during POST ignored; capture_en drop delays freeze ---
        for (i = 1010; i < 1014; i = i + 1) push(i[31:0]);
        @(negedge clk); trigger = 1'b1;
        @(negedge clk); trigger = 1'b0;
        push(1014);
        // Second trigger in POST must not restart the post countdown.
        @(negedge clk); trigger = 1'b1;
        @(negedge clk); trigger = 1'b0;
        // capture_en low in POST: samples not stored, freeze delayed.
        capture_en = 1'b0;
        push(2000); push(2001);
        repeat (2) @(posedge clk);
        check({31'd0, frozen}, 0, "capture_en=0 in POST delays freeze");
        capture_en = 1'b1;
        push(1015); push(1016); push(1017);
        repeat (2) @(posedge clk);
        check({31'd0, frozen}, 1, "freeze after capture_en restored");
        check(capture_len, 8, "POST trigger/en-drop capture_len");
        wait (frozen_rd === 1'b1);
        rewind;
        for (i = 1010; i < 1018; i = i + 1) read_expect(i[31:0]);

        // ---- PRE_MIN boundary: PRE_MIN-1 rejected, exactly PRE_MIN ok -----
        @(negedge clk); arm = 1'b1;
        @(negedge clk); arm = 1'b0;
        push(1100); push(1101); push(1102);
        @(negedge clk); trigger = 1'b1;
        @(negedge clk); trigger = 1'b0;
        repeat (2) @(posedge clk);
        check({31'd0, triggered}, 0, "PRE_MIN-1 samples: trigger rejected");
        push(1103);
        @(negedge clk); trigger = 1'b1;
        @(negedge clk); trigger = 1'b0;
        repeat (2) @(posedge clk);
        check({31'd0, triggered}, 1, "exactly PRE_MIN samples: accepted");
        for (i = 1104; i < 1108; i = i + 1) push(i[31:0]);
        repeat (2) @(posedge clk);
        check({31'd0, frozen}, 1, "PRE_MIN boundary capture frozen");
        wait (frozen_rd === 1'b1);
        rewind;
        for (i = 1100; i < 1108; i = i + 1) read_expect(i[31:0]);

        // ---- trig_ptr wraps to 0, full-DEPTH window -----------------------
        @(negedge clk); arm = 1'b1;
        @(negedge clk); arm = 1'b0;
        for (i = 1200; i < 1216; i = i + 1) push(i[31:0]);  // wr_ptr back to 0
        @(negedge clk); trigger = 1'b1;
        @(negedge clk); trigger = 1'b0;
        for (i = 1216; i < 1220; i = i + 1) push(i[31:0]);
        repeat (2) @(posedge clk);
        check({31'd0, frozen}, 1, "wrap trig_ptr capture frozen");
        check(capture_len, 16, "full DEPTH capture_len");
        check(trig_offset, 12, "wrap trig_offset");
        wait (frozen_rd === 1'b1);
        // rewind+advance same cycle: rewind wins, first read is window[0].
        @(negedge rd_clk); rd_rewind = 1'b1; rd_advance = 1'b1;
        @(negedge rd_clk); rd_rewind = 1'b0; rd_advance = 1'b0;
        repeat (2) @(posedge rd_clk); #1;
        for (i = 1204; i < 1220; i = i + 1) read_expect(i[31:0]);

        // ---- arm held high: samples/trigger dropped until release ---------
        @(negedge clk); arm = 1'b1; trigger = 1'b1;
        for (i = 1300; i < 1306; i = i + 1) push(i[31:0]);
        @(negedge clk); arm = 1'b0; trigger = 1'b0;
        repeat (2) @(posedge clk);
        check(sample_count, 0, "arm held: nothing stored");
        check({31'd0, triggered}, 0, "arm held: trigger dropped");
        for (i = 1310; i < 1314; i = i + 1) push(i[31:0]);
        @(negedge clk); trigger = 1'b1;
        @(negedge clk); trigger = 1'b0;
        for (i = 1314; i < 1318; i = i + 1) push(i[31:0]);
        repeat (2) @(posedge clk);
        check({31'd0, frozen}, 1, "post arm-held capture frozen");
        wait (frozen_rd === 1'b1);
        rewind;
        for (i = 1310; i < 1318; i = i + 1) read_expect(i[31:0]);

        // ---- continuous stream: sample_valid every clk --------------------
        @(negedge clk); arm = 1'b1;
        @(negedge clk); arm = 1'b0;
        @(negedge clk); sample_valid = 1'b1; data = 1400;
        for (i = 1401; i < 1410; i = i + 1) begin
            @(negedge clk); data = i[31:0];
            if (i == 1406) trigger = 1'b1;   // accepted on sample 1406 cycle
            if (i == 1407) trigger = 1'b0;
        end
        @(negedge clk); sample_valid = 1'b0;
        repeat (2) @(posedge clk);
        // Trigger accepted with 6 pre samples (1400..1405); 1406 is first
        // post sample, post = 1406..1409, then frozen despite valid held.
        check({31'd0, frozen}, 1, "continuous stream frozen");
        check(capture_len, 10, "continuous capture_len");
        check(trig_offset, 6, "continuous trig_offset");
        wait (frozen_rd === 1'b1);
        rewind;
        for (i = 1400; i < 1410; i = i + 1) read_expect(i[31:0]);

        // ---- burst readout of the 1400..1409 window -----------------------
        // Each word must sit in rd_data for exactly 32 rd_clk cycles with
        // valid high, back to back; done pulses after the last word.
        @(negedge rd_clk); rd_burst_start = 1'b1;
        @(negedge rd_clk); rd_burst_start = 1'b0;
        wait (rd_burst_valid === 1'b1);
        for (i = 1400; i < 1410; i = i + 1) begin
            for (j = 0; j < 32; j = j + 1) begin
                @(negedge rd_clk);
                if (rd_burst_valid !== 1'b1) begin
                    errors = errors + 1;
                    $display("FAIL burst valid dropped word=%0d bit=%0d", i, j);
                end
                check(rd_data, i[31:0], "burst word stable for DATA_W cycles");
            end
        end
        @(negedge rd_clk);
        check({31'd0, rd_burst_valid}, 0, "burst valid low after last word");
        check({31'd0, rd_burst_done}, 1, "burst done pulse");

        // ---- burst restart mid-stream -------------------------------------
        @(negedge rd_clk); rd_burst_start = 1'b1;
        @(negedge rd_clk); rd_burst_start = 1'b0;
        wait (rd_burst_valid === 1'b1);
        repeat (40) @(negedge rd_clk);          // into word 2
        @(negedge rd_clk); rd_burst_start = 1'b1;
        @(negedge rd_clk); rd_burst_start = 1'b0;
        wait (rd_burst_valid === 1'b1);
        @(negedge rd_clk);
        check(rd_data, 1400, "burst restart returns to window[0]");
        // drain this burst
        wait (rd_burst_done === 1'b1);
        @(negedge rd_clk);
        check({31'd0, rd_burst_valid}, 0, "burst drained");

        // ---- burst on empty window: immediate done, never valid -----------
        @(negedge clk); arm = 1'b1;
        @(negedge clk); arm = 1'b0;
        repeat (2) @(posedge clk);
        @(negedge rd_clk); rd_burst_start = 1'b1;
        @(negedge rd_clk); rd_burst_start = 1'b0;
        repeat (4) begin
            @(negedge rd_clk);
            check({31'd0, rd_burst_valid}, 0, "empty burst never valid");
        end


        if (errors == 0)
            $display("RESULT: PASS datapath_ila_bram");
        else begin
            $display("RESULT: FAIL datapath_ila_bram errors=%0d", errors);
            $fatal(1, "tb_datapath_ila_bram failed");
        end
        $finish;
    end

    initial begin
        #200000;
        $display("RESULT: FAIL datapath_ila_bram timeout");
        $fatal(1, "tb_datapath_ila_bram failed");
    end
endmodule
