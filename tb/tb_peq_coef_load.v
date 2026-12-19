// Self-checking testbench for peq_coef_load (runtime PEQ coefficient load).
//
// Covers: POR = compiled defaults; commit before any data write is ignored;
// 69x 7-bit data writes + commit land the exact image in `active` (bit order
// included); commit is retried while the engine is busy; commit-with-clear
// raises and then drops clr_sticky at the next sample pop; a commit without
// a clear leaves clr_sticky at 0.
`timescale 1ns/1ps
`default_nettype none

module tb_peq_coef_load;
    // 480 bits = 2 banks x 2 bands x 5 coeffs x 24
    localparam integer N_BITS = 480;

    reg        jclk = 1'b0;
    always #12 jclk = ~jclk;                 // JTCK-ish, unrelated to clk

    reg        clk = 1'b0;
    always #8  clk = ~clk;

    reg        reset_n = 1'b0;
    reg        er2_commit = 1'b0;
    reg [6:0]  er2_wdata = 7'd0;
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
        .jclk(jclk), .er2_commit(er2_commit), .er2_wdata(er2_wdata),
        .clk(clk), .reset_n(reset_n), .engine_busy(engine_busy),
        .sample_valid(sample_valid), .defaults(defaults),
        .active(active), .clr_sticky(clr_sticky)
    );

    // fake ER2 write: one commit pulse with the given 7-bit payload
    task er2_write(input [6:0] v);
        begin
            @(negedge jclk);
            er2_commit = 1'b1;
            er2_wdata  = v;
            @(posedge jclk);
            @(negedge jclk);
            er2_commit = 1'b0;
        end
    endtask

    // JUPDATE regression: the real JTAGG JUPDATE is a LEVEL and the fast
    // path can stretch it across 2+ jclk edges.  A loader fed the level
    // directly shifted every chunk TWICE (zero images survived by luck;
    // real ones self-oscillated).  Hold er2_commit for `cycles` posedges.
    task er2_write_level(input [6:0] v, input integer cycles);
        integer c;
        begin
            @(negedge jclk);
            er2_commit = 1'b1; er2_wdata = v;
            for (c = 0; c < cycles; c = c + 1) @(posedge jclk);
            @(negedge jclk);
            er2_commit = 1'b0;
        end
    endtask

    task send_image_level(input [N_BITS-1:0] img, input integer cycles);
        integer k;
        reg [482:0] padded;
        begin
            er2_write_level(7'h6B, cycles);        // unlock
            er2_write_level(7'h6E, cycles);
            padded = {3'b000, img};
            for (k = 0; k < 69; k = k + 1)
                er2_write_level(padded >> (7*(68-k)), cycles);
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

    // send a 480-bit image MSB-first in 7-bit chunks (3 zero pad bits first)
    task send_image(input [N_BITS-1:0] img);
        integer k;
        reg [482:0] padded;
        begin
            er2_write(7'h6B);                      // unlock
            er2_write(7'h6E);                      // start: enter load mode
            padded = {3'b000, img};
            for (k = 0; k < 69; k = k + 1)
                er2_write(padded >> (7*(68-k)));   // truncates to 7 bits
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

        // ---- 2. commit without data writes is ignored --------------------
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
        repeat (6) @(posedge clk);               // CDC sync + copy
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

        // ---- 6. JUPDATE level-width regression ---------------------------
        // the same image sent with 2- and 3-cycle commit levels must land
        // EXACTLY once per chunk (a level-fed loader double-shifts)
        begin
            reg [N_BITS-1:0] img3;
            img3 = {N_BITS{1'b0}};
            for (w = 0; w < 20; w = w + 1)
                img3[w*24 +: 24] = 24'h400000 + w;
            send_image_level(img3, 2);
            er2_write_level(7'h6D, 2);           // commit + clear
            repeat (10) @(posedge clk);
            #1;
            for (w = 0; w < 20; w = w + 1) begin
                if (active[w*24 +: 24] !== 24'h400000 + w) begin
                    $display("ERROR level-2 commit word %0d: %h expected %h",
                             w, active[w*24 +: 24], 24'h400000 + w);
                    errors = errors + 1;
                end
            end
            send_image_level(img3, 3);
            er2_write_level(7'h6D, 3);
            repeat (10) @(posedge clk);
            #1;
            for (w = 0; w < 20; w = w + 1) begin
                if (active[w*24 +: 24] !== 24'h400000 + w) begin
                    $display("ERROR level-3 commit word %0d: %h expected %h",
                             w, active[w*24 +: 24], 24'h400000 + w);
                    errors = errors + 1;
                end
            end
            if (errors == 0)
                $display("ok    JUPDATE level widths 2/3 shift exactly once");
        end

        if (errors == 0)
            $display("RESULT: PASS peq_coef_load");
        else
            $display("RESULT: FAIL peq_coef_load (%0d)", errors);
        $finish;
    end

    initial begin
        #20000000;
        $display("RESULT: FAIL peq_coef_load (timeout)");
        $finish;
    end

endmodule
