// Self-checking testbench for peq_coef_load (runtime PEQ coefficient load).
//
// Covers: POR = compiled defaults; commit before any data write is ignored
// (locked); 69x 7-bit data writes + commit land the exact image in `active`
// (bit order included); commit is retried while the engine is busy;
// commit-with-clear raises and then drops clr_sticky at the next sample pop;
// a commit without a clear leaves clr_sticky at 0; back-to-back toggle
// writes are each consumed exactly once; count framing carries 0x6B/0x6C as
// data during a load (2026-12-19 framing-bug regression); a 0x6E mid-load
// restarts the framing cleanly (the host's whole-image retry path).
//
// The TB drives the toggle/data handshake directly (as the jtck shim in
// ecp5_jtagg_debug produces it).  The JUPDATE level-width behavior is
// tested at the shim itself: tb_ecp5_jtagg_debug.
`timescale 1ns/1ps
`default_nettype none

module tb_peq_coef_load;
    // 480 bits = 2 banks x 2 bands x 5 coeffs x 24
    localparam integer N_BITS = 480;

    reg        clk = 1'b0;
    always #8  clk = ~clk;

    reg        reset_n = 1'b0;
    reg        wr_toggle = 1'b0;
    reg [6:0]  wr_data = 7'd0;
    reg        engine_busy = 1'b0;
    reg        sample_valid = 1'b0;

    // POR defaults: each 24-bit word w (of 20) = 24'h100000 + w
    reg [N_BITS-1:0] defaults;
    initial begin
        defaults = {N_BITS{1'b0}};
        for (integer w = 0; w < 20; w = w + 1)
            defaults[w*24 +: 24] = 24'h100000 + w;
    end

    wire [N_BITS-1:0] active;
    wire              clr_sticky;

    peq_coef_load #(.N_BITS(N_BITS)) dut (
        .wr_toggle(wr_toggle), .wr_data(wr_data),
        .clk(clk), .reset_n(reset_n), .engine_busy(engine_busy),
        .sample_valid(sample_valid), .defaults(defaults),
        .active(active), .clr_sticky(clr_sticky)
    );

    // one committed ER2 write: wr_data set up BEFORE the toggle flips
    // (the shim guarantees er2_wdata is stable when er2_wr_toggle changes).
    // Spacing >= 4 clk models the real crossing: consecutive ER2 writes are
    // separated by a full JTAG scan, far more than the 3-cycle sync latency.
    task er2_write(input [6:0] v);
        begin
            @(negedge clk);
            wr_data   = v;
            wr_toggle = ~wr_toggle;   // data stable before the edge
            repeat (4) @(posedge clk);
            #1;
        end
    endtask

    // two writes back-to-back (5 clk apart -- still far tighter than the
    // real pacing of one full JTAG scan per write): the sync chain must
    // consume BOTH exactly once, each with its own payload.  Data changes
    // only with its toggle and AFTER the previous edge was consumed.
    task er2_write_pair(input [6:0] v1, input [6:0] v2);
        begin
            @(negedge clk);
            wr_data = v1; wr_toggle = ~wr_toggle;
            repeat (5) @(negedge clk);
            wr_data = v2; wr_toggle = ~wr_toggle;
            repeat (6) @(posedge clk);
            #1;
        end
    endtask

    task pop;
        begin
            @(negedge clk);
            sample_valid = 1'b1;
            @(posedge clk);
            @(negedge clk);
            sample_valid = 1'b0;
            @(posedge clk);
            #1;
        end
    endtask

    // send the 69 raw data chunks of an image (MSB-first, 3 pad bits first)
    task send_chunks(input [N_BITS-1:0] img);
        integer k;
        reg [482:0] padded;
        begin
            padded = {3'b000, img};
            for (k = 0; k < 69; k = k + 1)
                er2_write(padded >> (7*(68-k)));   // truncates to 7 bits
        end
    endtask

    // full load sequence: unlock + start + the 69 data chunks
    task send_image(input [N_BITS-1:0] img);
        begin
            er2_write(7'h6B);                      // unlock
            er2_write(7'h6E);                      // start: enter load mode
            send_chunks(img);
        end
    endtask

    integer errors = 0;
    integer w;

    initial begin
        repeat (4) @(posedge clk);
        reset_n = 1'b1;
        repeat (4) @(posedge clk);
        #1;

        // ---- 1. POR: active == compiled defaults -------------------------
        if (active !== defaults) begin
            $display("ERROR POR: active != defaults");
            errors = errors + 1;
        end else $display("ok    POR active == defaults");

        // ---- 2. commit without unlock+data writes is ignored -------------
        er2_write(7'h6F);
        repeat (10) @(posedge clk);
        #1;
        if (active !== defaults) begin
            $display("ERROR stray commit changed active");
            errors = errors + 1;
        end else $display("ok    stray commit ignored (no data loaded)");

        // ---- 3. load a distinctive image, commit keeping state -----------
        // word w of the new image = 24'h200000 + w (per 24-bit coeff word)
        begin
            reg [N_BITS-1:0] img;
            img = {N_BITS{1'b0}};
            for (w = 0; w < 20; w = w + 1)
                img[w*24 +: 24] = 24'h200000 + w;
            send_image(img);
            er2_write(7'h6F);                    // commit, keep state
            repeat (10) @(posedge clk);
            #1;
            for (w = 0; w < 20; w = w + 1) begin
                if (active[w*24 +: 24] !== 24'h200000 + w) begin
                    $display("ERROR active word %0d: %h expected %h",
                             w, active[w*24 +: 24], 24'h200000 + w);
                    errors = errors + 1;
                end
            end
            if (errors == 0) $display("ok    image load + commit (bit order intact)");
            if (clr_sticky !== 1'b0) begin
                $display("ERROR plain commit raised clr_sticky");
                errors = errors + 1;
            end else $display("ok    plain commit keeps filter state");
        end

        // ---- 4. commit while busy is retried after idle ------------------
        begin
            reg [N_BITS-1:0] img2;
            img2 = {N_BITS{1'b0}};
            for (w = 0; w < 20; w = w + 1)
                img2[w*24 +: 24] = 24'h300000 + w;
            engine_busy = 1'b1;
            send_image(img2);
            er2_write(7'h6F);                    // commit lands while busy
            repeat (20) @(posedge clk);
            #1;
            if (active[0 +: 24] === 24'h300000) begin
                $display("ERROR commit copied while engine busy");
                errors = errors + 1;
            end
            engine_busy = 1'b0;                  // idle now: retry must land
            repeat (20) @(posedge clk);
            #1;
            for (w = 0; w < 20; w = w + 1) begin
                if (active[w*24 +: 24] !== 24'h300000 + w) begin
                    $display("ERROR busy-retry word %0d: %h expected %h",
                             w, active[w*24 +: 24], 24'h300000 + w);
                    errors = errors + 1;
                end
            end
            if (errors == 0) $display("ok    busy commit retried after idle");
        end

        // ---- 5. commit-with-clear raises clr_sticky, dropped by a pop ----
        er2_write(7'h6B);                        // unlock (test 4 cleared it)
        er2_write(7'h6D);                        // commit + clear (same image)
        repeat (6) @(posedge clk);               // copy
        #1;
        if (clr_sticky !== 1'b1) begin
            $display("ERROR commit-with-clear did not raise clr_sticky");
            errors = errors + 1;
        end
        pop;                                     // engine consumes it here
        if (clr_sticky !== 1'b0) begin
            $display("ERROR clr_sticky not dropped by the pop");
            errors = errors + 1;
        end else $display("ok    commit-with-clear: clr_sticky consumed by pop");

        // ---- 6. reload the same image (unlock after commit) --------------
        // a commit re-locks; the full sequence must work again unchanged
        begin
            reg [N_BITS-1:0] img3;
            img3 = {N_BITS{1'b0}};
            for (w = 0; w < 20; w = w + 1)
                img3[w*24 +: 24] = 24'h400000 + w;
            send_image(img3);
            er2_write(7'h6D);                    // commit + clear
            repeat (10) @(posedge clk);
            #1;
            for (w = 0; w < 20; w = w + 1) begin
                if (active[w*24 +: 24] !== 24'h400000 + w) begin
                    $display("ERROR reload word %0d: %h expected %h",
                             w, active[w*24 +: 24], 24'h400000 + w);
                    errors = errors + 1;
                end
            end
            if (errors == 0) $display("ok    reload after commit (re-lock works)");
        end

        // ---- 7. back-to-back writes consumed exactly once each -----------
        // unlock + start + two data chunks 2 clk apart: chunk 1 must shift
        // in (its value 7'h11 lands in sr), chunk 2 must follow
        begin
            er2_write_pair(7'h6B, 7'h6E);        // unlock + start
            er2_write_pair(7'h11, 7'h22);        // two data chunks, tight
            repeat (4) @(posedge clk);
            #1;
            // sr[6:0] = last chunk shifted in so far (LSB end of sr)
            if (dut.sr[6:0] !== 7'h22) begin
                $display("ERROR tight pair: sr[6:0]=%h expected 22 (both chunks consumed)",
                         dut.sr[6:0]);
                errors = errors + 1;
            end else if (dut.cnt !== 7'd2) begin
                $display("ERROR tight pair: cnt=%0d expected 2 (chunk lost/doubled)",
                         dut.cnt);
                errors = errors + 1;
            end else
                $display("ok    tight pair consumed exactly once each");

            // finish this load: 67 more chunks + commit; the assembled image
            // must land bit-exactly (the tight-pair chunks are part of it)
            begin
                reg [482:0] stream;
                reg [N_BITS-1:0] img_exp;
                integer k;
                stream = 483'd0;
                stream = {stream[475:0], 7'h11};     // chunk 0 (tight pair)
                stream = {stream[475:0], 7'h22};     // chunk 1 (tight pair)
                for (k = 2; k < 69; k = k + 1) begin
                    er2_write(7'd3 + k[5:0]);        // < 0x6B: pure data
                    stream = {stream[475:0], 7'd3 + k[5:0]};
                end
                er2_write(7'h6F);                    // commit
                repeat (10) @(posedge clk);
                #1;
                img_exp = stream[N_BITS-1:0];
                if (active !== img_exp) begin
                    $display("ERROR tight-pair load: active=%h expected %h",
                             active, img_exp);
                    errors = errors + 1;
                end else
                    $display("ok    tight-pair load completes bit-exact");
            end
        end

        // ---- 8. count framing: 0x6B / 0x6C are DATA during a load --------
        // (2026-12-19 framing-bug regression: the old command-first decode
        // swallowed them, so a data chunk equal to 0x6C silently aborted the
        // load and the commit was ignored -- e.g. the compiled-defaults
        // image contains a 0x6C chunk, which made a bare `peq_load.py
        // --clear-state` a silent no-op)
        begin
            reg [482:0] stream;
            reg [N_BITS-1:0] img_exp;
            reg [6:0] c;
            integer k;
            stream = 483'd0;
            er2_write(7'h6B);                    // unlock
            er2_write(7'h6E);                    // start
            for (k = 0; k < 69; k = k + 1) begin
                c = (k == 8'd30) ? 7'h6B :
                    (k == 8'd40) ? 7'h6C : 7'd1 + k[5:0];
                er2_write(c);
                stream = {stream[475:0], c};
            end
            er2_write(7'h6F);                    // commit
            repeat (10) @(posedge clk);
            #1;
            img_exp = stream[N_BITS-1:0];
            if (active !== img_exp) begin
                $display("ERROR 0x6B/0x6C data chunks: active=%h expected %h",
                         active, img_exp);
                errors = errors + 1;
            end else
                $display("ok    0x6B/0x6C chunks are data during a load");
        end

        // ---- 9. 0x6E during a load restarts the framing (host retry) -----
        begin
            reg [N_BITS-1:0] img4;
            integer k;
            img4 = {N_BITS{1'b0}};
            for (w = 0; w < 20; w = w + 1)
                img4[w*24 +: 24] = 24'h500000 + w;
            er2_write(7'h6B);                    // unlock
            er2_write(7'h6E);                    // start
            for (k = 0; k < 10; k = k + 1)
                er2_write(7'd5);                 // junk data (not 0x6E)
            er2_write(7'h6E);                    // restart: cnt back to 0
            send_chunks(img4);
            er2_write(7'h6F);                    // commit
            repeat (10) @(posedge clk);
            #1;
            for (w = 0; w < 20; w = w + 1) begin
                if (active[w*24 +: 24] !== 24'h500000 + w) begin
                    $display("ERROR restart word %0d: %h expected %h",
                             w, active[w*24 +: 24], 24'h500000 + w);
                    errors = errors + 1;
                end
            end
            if (errors == 0)
                $display("ok    0x6E restart during a load re-frames cleanly");
        end

        if (errors == 0)
            $display("RESULT: PASS peq_coef_load");
        else begin
            $display("RESULT: FAIL peq_coef_load (%0d)", errors);
            $fatal(1, "tb_peq_coef_load failed");
        end
        $finish;
    end

    initial begin
        #20000000;
        $display("RESULT: FAIL peq_coef_load (timeout)");
        $fatal(1, "tb_peq_coef_load failed");
    end

endmodule
