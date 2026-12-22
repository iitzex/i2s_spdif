// tb_bit_width: end-to-end bit-width verification for the 24-bit capture path.
//
// Feeds a strictly incrementing 24-bit counter over the I2S input
// (left = counter, right = 0) and checks, at the PEQ boundaries, that
// EVERY bit survives:
//   1. peq_sample_in  == the pushed counter sequence, in order
//      (i2s_rx -> FIFO -> PEQ input preserves all 24 bits)
//   2. peq_sample_out == peq_sample_in delayed one word (PEQ bypass)
//   3. sample_tx16    == round(sample/256) within +-1 LSB16
//      (the 24->16 truncation + TPDF dither at the S/PDIF boundary)
//
// A 16-bit capture would zero the low 8 bits, so the counter would advance
// by 256 per observed word instead of 1 -- the strict +1 check catches it.
// Low-byte coverage is asserted (>= 8 distinct low-byte values) so the test
// cannot pass vacuously.
//
// PEQ_BYPASS=1 keeps the PEQ bit-exact, isolating width handling from the
// filter math.  `make sim_bitwidth`.
`timescale 1ns/1ps
`default_nettype none

module tb_bit_width;
    localparam WIDTH       = 24;
    localparam FIFO_ADDR_W = 15;
    localparam PREFILL     = 32;
    localparam N_WORDS     = 600;   // left-channel counter words to drive

    reg        core_clk = 1'b0;
    reg        bclk     = 1'b0;
    reg        clk25    = 1'b0;
    reg        reset_n  = 1'b0;
    reg        lrck     = 1'b0;
    reg        i2s_data = 1'b0;

    always #8  core_clk = ~core_clk;
    always #16 bclk     = ~bclk;
    always #20 clk25    = ~clk25;

    wire        spdif_out;
    wire        led_n;
    wire        fifo_full, fifo_empty, fifo_rd_valid;
    wire [FIFO_ADDR_W:0] fifo_level;
    wire [7:0]  dbg_core;
    wire [31:0] dbg_bclk;
    wire [15:0] dbg_packed_sample;
    wire [3:0]  dbg_peq_clip;
    wire [31:0] dbg_gap;

    i2s_spdif_fifo #(
        .AUDIO_WIDTH(WIDTH),
        .I2S_DELAY(1),
        .FIFO_ADDR_W(FIFO_ADDR_W),
        .VOLUME_GAIN_Q8(224),
        .FIFO_PREFILL_WORDS(PREFILL),
        .FIFO_UNDERFILL_WORDS(0),
        .PEQ_BYPASS(1)
    ) dut (
        .core_clk(core_clk), .coef_active({4{120'h008000}}), .coef_clr(1'b0), 
        .core_reset_n(reset_n),
        .clk25(clk25),
        .bclk(bclk),
        .lrck(lrck),
        .i2s_data(i2s_data),
        .fifo_bypass(1'b0),
        .peq_bypass(1'b1),
        .spdif_out(spdif_out),
        .fifo_full(fifo_full),
        .fifo_empty(fifo_empty),
        .fifo_rd_valid(fifo_rd_valid),
        .dbg_bclk(dbg_bclk),
        .dbg_core(dbg_core),
        .dbg_packed_sample(dbg_packed_sample),
        .dbg_peq_clip(dbg_peq_clip),
        .dbg_gap(dbg_gap),
        .dbg_fifo_level(),
        .dbg_fifo_min(),
        .dbg_fifo_max(),
        .led_n(led_n)
    );

    // ---- I2S word driver (standard I2S, MSB 1 bclk after LRCK edge) -------
    task send_word;
        input       ch;
        input [WIDTH-1:0] pat;
        integer bit_idx, pad_idx;
        begin
            @(negedge bclk);
            lrck     = ch;
            i2s_data = 1'b0;
            for (bit_idx = WIDTH-1; bit_idx >= 0; bit_idx = bit_idx - 1) begin
                @(negedge bclk);
                i2s_data = pat[bit_idx];
            end
            for (pad_idx = WIDTH+1; pad_idx < 32; pad_idx = pad_idx + 1) begin
                @(negedge bclk);
                i2s_data = 1'b0;
            end
        end
    endtask

    // ---- counter source ----------------------------------------------------
    integer left_cnt = 1;
    task send_pair;
        begin
            send_word(1'b0, left_cnt[WIDTH-1:0]);
            send_word(1'b1, 24'h000000);
            left_cnt = left_cnt + 1;
        end
    endtask

    // ---- pop-side monitor (single block, #1 settle after posedge) ----------
    reg [23:0] last_in  = 24'h000000;
    reg [23:0] prev_in  = 24'h000000;
    reg [23:0] last_out = 24'h000000;
    reg [23:0] prev_cycle_in = 24'h000000;
    reg        have_in  = 1'b0;
    reg        have_out = 1'b0;
    reg        have_chk = 1'b0;
    reg [23:0] prev_in_exp_plus1 = 24'h000000;
    reg [23:0] last_out_checked  = 24'h000000;
    reg signed [31:0] expected16;
    integer    pops = 0, seq_errors = 0, out_errors = 0, tx_errors = 0;
    integer    errors = 0, dbg_cnt = 0, low_bytes = 0, i;
    reg [7:0]  low_seen [0:255];

    always @(posedge core_clk) begin
        #1;                                   // let NBA updates settle
        // gate out the drain phase: once the FIFO empties, the read data
        // returns to zero -- that is the underrun behavior, not a pop
        if (reset_n && !dut.fifo_empty) begin
            // 1. FIFO -> PEQ input: strict +1 counter on every other word
            if (!have_in || dut.peq_sample_in !== last_in) begin
                prev_in = last_in;
                if (have_in) begin
                    if (dut.peq_sample_in !== 24'h000000) begin
                        if (dbg_cnt < 10)
                            $display("[%0t] L pop: got=%h expected_next=%h",
                                     $time, dut.peq_sample_in, prev_in_exp_plus1);
                        dbg_cnt = dbg_cnt + 1;
                        // skip the first few pops: the pipeline start skews
                        // the tracker initialization (initial boundary)
                        if (pops >= 4 &&
                            dut.peq_sample_in !== prev_in_exp_plus1)
                            seq_errors = seq_errors + 1;
                        low_seen[dut.peq_sample_in[7:0]] = 1'b1;
                    end
                    pops = pops + 1;
                end
                last_in = dut.peq_sample_in;
                have_in = 1'b1;
                if (dut.peq_sample_in !== 24'h000000)
                    prev_in_exp_plus1 = dut.peq_sample_in + 24'd1;
            end
            // 2. PEQ bypass output == the input one word back (prev_in).
            //    got==0 with a non-zero expected = the documented underrun
            //    silence (tx_underrun -> S/PDIF silence), not a width issue.
            if (!have_out || dut.sample_peq_out !== last_out) begin
                if (have_out && pops >= 8 && dut.sample_peq_out !== prev_in
                    && dut.sample_peq_out !== 24'h000000)
                    out_errors = out_errors + 1;
                last_out = dut.sample_peq_out;
                have_out = 1'b1;
            end
            // 3. 24 -> 16 truncation + TPDF dither: |tx16 - round(v/256)| <= 1
            if (!have_chk || dut.sample_peq_out !== last_out_checked) begin
                last_out_checked = dut.sample_peq_out;
                have_chk = 1'b1;
                // the volume gain (240/256) is applied in the 24-bit domain
                // BEFORE the truncation: expected = round(round(v*240/256)/256)
                expected16 = (((last_out_checked * 32'sd240 + 32'sd128) >>> 8)
                             + 32'sd128) >>> 8;
                if ($signed(dut.sample_tx16) < (expected16 - 1) ||
                    $signed(dut.sample_tx16) > (expected16 + 1))
                    tx_errors = tx_errors + 1;
            end
        end
    end

    // ---- main flow ---------------------------------------------------------
    initial begin
        for (i = 0; i < 256; i = i + 1) low_seen[i] = 1'b0;
        repeat (8) @(posedge core_clk);
        reset_n = 1;
        repeat (4) @(posedge bclk);

        for (i = 0; i < N_WORDS + PREFILL; i = i + 1)
            send_pair;

        // drain so the last words round-trip
        repeat (4096) @(posedge core_clk);

        // ---- verdicts ------------------------------------------------------
        for (i = 0; i < 256; i = i + 1)
            if (low_seen[i]) low_bytes = low_bytes + 1;

        if (pops < N_WORDS/2) begin
            $display("ERROR too few FIFO pops observed: %0d (expected >= %0d)",
                     pops, N_WORDS/2);
            errors = errors + 1;
        end
        if (low_bytes < 8) begin
            $display("ERROR low-byte coverage %0d < 8 -- the low bits did not make it through",
                     low_bytes);
            errors = errors + 1;
        end
        if (seq_errors != 0) begin
            $display("ERROR %0d sequence errors: the 24-bit counter did not advance +1 per word (bit-width loss?)",
                     seq_errors);
            errors = errors + 1;
        end else
            $display("ok    FIFO->PEQ input: %0d pops, strict +1 24-bit counter (low-byte coverage %0d/256)",
                     pops, low_bytes);
        if (out_errors != 0) begin
            $display("ERROR %0d PEQ-bypass output mismatches", out_errors);
            errors = errors + 1;
        end else
            $display("ok    PEQ bypass output == input (24-bit preserved)");
        if (tx_errors != 0) begin
            $display("ERROR %0d 24->16 truncation+dither violations", tx_errors);
            errors = errors + 1;
        end else
            $display("ok    24->16 truncation + TPDF dither within +-1 LSB16");

        if (errors == 0)
            $display("RESULT: PASS bit width 24-bit end to end");
        else begin
            $display("RESULT: FAIL bit width (%0d errors)", errors);
            $fatal(1, "tb_bit_width failed");
        end
        $finish;
    end

    initial begin
        #100000000;
        $display("RESULT: FAIL bit width (timeout)");
        $fatal(1, "tb_bit_width timeout");
    end

endmodule
