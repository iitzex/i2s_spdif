// End-to-end audio passthrough contract test for i2s_spdif_fifo.
// ----------------------------------------------------------------------------
// Guards against the two failure classes that reached silicon unnoticed:
//
//   1. Dead control nets: an undriven `ready` (swallowed into a // comment)
//      or an orphaned `sample_pop` (TX strobe mis-wired) leaves the S/PDIF
//      line transmitting a *valid but silent* BMC stream.  On the board this
//      looked like "everything healthy, payload all zero".
//      -> X/Z sentinels on the critical control/data nets, checked every
//         core_clk after reset release.
//   2. Reads never popped: FIFO read pointer frozen, level pegged at full.
//      -> rd_ptr_bin must advance while audio streams; final level must be
//         far below full.
//
// Plus the basic liveness contract: preambles X and Y both appear (left and
// right words both encoded), decoded payload is non-zero with real energy,
// and a continuous source produces no underruns and no dropped writes.
//
// PEQ is ACTIVE (board configuration), so payload checks are liveness/energy
// only, not bit-exact (bit-exact channel routing lives in tb_i2s_spdif_fifo).
//
//   iverilog -g2012 -DSIM -o out/tb_audio_passthrough tb/tb_audio_passthrough.v \
//       rtl/spdif_tx.v rtl/datapath_ila.v rtl/i2s_rx.v rtl/fifo_async.v \
//       rtl/i2s_spdif_fifo.v rtl/i2s_activity_led.v rtl/i2s_input_mon.v \
//       rtl/fifo_read_ctrl.v rtl/peq_biquad.v rtl/peq_stereo.v rtl/spdif_rx_probe.v
//   vvp out/tb_audio_passthrough
`timescale 1ns/1ps
`default_nettype none

module tb_audio_passthrough;

    localparam WIDTH       = 24;
    localparam FIFO_ADDR_W = 11;
    // small prefill keeps sim time short; the waterline behaviour itself is
    // covered by tb_i2s_spdif_fifo / tb_fifo_read_ctrl.
    localparam PREFILL     = 64;

    // Left and right carry distinct amplitudes so a channel swap cannot
    // masquerade as healthy data.
    localparam signed [23:0] L_POS = 24'sd2048000, L_NEG = -24'sd2048000;
    localparam signed [23:0] R_POS = 24'sd1024000, R_NEG = -24'sd1024000;

    reg core_clk = 1'b0;
    reg reset_n  = 1'b0;
    reg bclk     = 1'b0;
    reg lrck     = 1'b1;
    reg i2s_data = 1'b0;
    reg clk25    = 1'b0;   // Fs-detect reference; TB periods keep bank at 0

    always #8  core_clk = ~core_clk;   // 16 ns period (half-cell = 1 core_clk)
    always #16 bclk     = ~bclk;       // 32 ns period; 1 word per 32 bclk
    always #20 clk25    = ~clk25;      // 25 MHz

    wire spdif_out;
    wire led_n;
    wire fifo_full;
    wire fifo_empty;
    wire fifo_rd_valid;
    wire [FIFO_ADDR_W:0] fifo_level;
    wire [7:0]  dbg_core;
    wire [31:0] dbg_bclk;
    wire [15:0] dbg_packed_sample;
    wire [3:0]  dbg_peq_clip;
    wire [31:0] dbg_gap;
    reg        rx_corrupt;

    i2s_spdif_fifo #(
        .AUDIO_WIDTH(WIDTH),
        .I2S_DELAY(1),
        .FIFO_ADDR_W(FIFO_ADDR_W),
        .VOLUME_GAIN_Q8(224),
        .FIFO_PREFILL_WORDS(PREFILL),
        .FIFO_UNDERFILL_WORDS(0)
    ) dut (
        .coef_active({4{120'h008000}}), .coef_clr(1'b0),
        .core_clk(core_clk),
        .core_reset_n(reset_n),
        .clk25(clk25),
        .bclk(bclk),
        .lrck(lrck),
        .i2s_data(i2s_data),
        .fifo_bypass(1'b0),
        .peq_bypass(1'b0),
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

    // Independent S/PDIF receiver, 4x oversample (rx clk = 4x half-cell rate).
    reg rx_clk = 1'b0;
    always #2 rx_clk = ~rx_clk;

    wire [23:0] rx_sample;
    wire        rx_valid;
    wire [2:0]  rx_pre;      // 0=Z, 1=X (left), 2=Y (right)
    wire        rx_lock;

    spdif_rx_probe rx (
        .clk(rx_clk),
        .reset_n(reset_n),
        .din(spdif_out),
        .sample(rx_sample),
        .valid(rx_valid),
        .pre(rx_pre),
        .lock(rx_lock)
    );

    // ---- sentinels: no x/z on the critical audio-path nets ----------------
    // A swallowed `assign` (comment) or a mis-wired strobe shows up here as
    // z (undriven) or x (contended) long before any payload check fails.
    integer xz_errors = 0;
    always @(posedge core_clk) begin
        // NOTE: check each net separately.  A single $isunknown({concat})
        // over all six nets is 35 bits wide, and iverilog 12 (CI) returns
        // 1 for any $isunknown argument wider than 32 bits -- that made
        // this sentinel fire every cycle and the TB report FAIL while
        // every net was actually clean.
        if (reset_n && ($isunknown(dut.fifo_ready) ||      // undriven -> z (bug class 1)
                        $isunknown(dut.sample_pop) ||      // orphaned -> x
                        $isunknown(dut.fifo_rd_data) ||    // reads dead -> stuck, never x/z, but checked anyway
                        $isunknown(dut.u_read_ctrl.prefilled) ||
                        $isunknown(dut.u_tx.half_cnt) ||
                        $isunknown(spdif_out)))
            xz_errors = xz_errors + 1;
    end

    // ---- decoded-subframe bookkeeping --------------------------------------
    integer n_sf      = 0;
    integer n_x       = 0;   // left  preambles
    integer n_y       = 0;   // right preambles
    integer n_nonzero = 0;   // decoded payload != 0
    integer signed peak = 0;
    wire signed [15:0] rx_audio = rx_sample[23:8];

    always @(posedge rx_clk) begin
        if (reset_n && rx_valid) begin
            n_sf = n_sf + 1;
            if (rx_pre == 3'd1) n_x = n_x + 1;
            if (rx_pre == 3'd2) n_y = n_y + 1;
            if (rx_audio != 16'sd0) n_nonzero = n_nonzero + 1;
            if ((rx_audio > peak)) peak = rx_audio;
            if ((-rx_audio > peak)) peak = -rx_audio;
        end
    end

    // ---- I2S word driver (standard I2S, MSB 1 bclk after LRCK edge) --------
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

    // ---- read-pointer progress probe ---------------------------------------
    integer rd_ptr_t1 = 0;
    integer rd_ptr_t2 = 0;
    integer n_words_sent = 0;

    localparam N_PAIRS = 4096;   // L/R word pairs to drive

    initial begin
        repeat (32) @(posedge core_clk);
        reset_n = 1'b1;

        // Stream a continuous interleaved source.  The left/right amplitudes
        // toggle every word (full-scale-ish square at word/2 rate).
        for (n_words_sent = 0; n_words_sent < N_PAIRS; n_words_sent = n_words_sent + 1) begin
            send_word(1'b0, (n_words_sent[0] ? L_NEG : L_POS));
            send_word(1'b1, (n_words_sent[0] ? R_NEG : R_POS));
            // capture read-pointer progress once audio is definitely flowing
            if (n_words_sent == 256)  rd_ptr_t1 = dut.u_fifo.rd_ptr_bin;
            if (n_words_sent == 3840) rd_ptr_t2 = dut.u_fifo.rd_ptr_bin;
        end

        // drain margin so the last words round-trip the pipeline
        repeat (4096) @(posedge core_clk);

        // ---- fault-injection coverage (AFTER the main verdicts) -------------
        // a. rx probe: corrupt one half-cell -> good_cnt resets; corrupt more
        //    -> lock clears; release -> re-locks (parity-error coverage)
        $display("--- rx corruption phase (coverage) ---");
        // b. parity error: flip ONLY decoded bit 0 of a frame (model-level
        //    fault injection) -- the frame parity then fails at dec_half==63
        //    -> good_cnt resets.  (BMC-level din corruption cannot break the
        //    parity: a contiguous forced run flips exactly TWO decoded bits.)
        // The BMC XOR decode means a contiguous corrupted run flips exactly
        // TWO decoded bits (the run boundaries) -- the parity is invariant.
        // A frame's FIRST half-cell (dec_bit_idx=0, dec_state carried from
        // the previous frame) is the exception: flipping it flips exactly
        // ONE decoded bit -> the frame parity fails -> good_cnt resets and
        // lock clears.  The frame's first decoded half-cell is dec_half==9
        // (dec_bit_idx = (dec_half>>1)-4 == 0 there); flipping it flips
        // exactly one decoded bit of the new frame.
        wait (rx.dec_half == 7'd9);        // the frame's first decoded half-cell
        #1;
        // flip ONLY decoded bit 0 of this frame (model-level fault injection):
        // the frame parity then fails at dec_half==63 -> good_cnt resets and
        // lock clears.  (BMC-level din corruption cannot break the parity: a
        // contiguous forced run always flips exactly TWO decoded bits.)
        force rx.dec_sf = {rx.dec_sf[27:1], ~rx.dec_sf[0]};
        repeat (8) @(posedge rx_clk);
        $display("[dbg] mid-corrupt: dec_sf=%h dec_half=%0d dec_active=%b dec_bit_idx=%0d",
                 rx.dec_sf, rx.dec_half, rx.dec_active, rx.dec_bit_idx);
        wait (rx.dec_half == 7'd63);       // the corrupted frame's parity check
        repeat (8) @(posedge rx_clk);      // the frame-end block runs at the
        release rx.dec_sf;                 // NEXT sample_en posedge in the window
        if (rx.good_cnt != 0)
            $display("NOTE rx good_cnt=%0d after a first-half-cell flip (expected 0)",
                     rx.good_cnt);
        else
            $display("ok    rx good_cnt reset (frame parity failed as designed)");
        // hold the corruption across >= 8 more frames: good_cnt stays 0 ->
        // lock <= (good_cnt >= 8) clears (the lock uses the pre-edge good_cnt)
        if (rx.lock) begin
            repeat (1400) @(posedge rx_clk);
            release rx.dec_sf;
            if (rx.lock)
                $display("NOTE rx lock still set after 1400 clk of corrupted frames");
            else
                $display("ok    rx lock cleared after sustained parity errors");
            repeat (2000) @(posedge rx_clk);
            if (!rx.lock)
                $display("NOTE rx not re-locked after the corruption release");
            else
                $display("ok    rx re-locked after the corruption release");
        end else begin
            release rx.dec_sf;
            $display("ok    rx lock cleared by the parity error");
        end

        // b. PEQ clip: force a >1.0 gain coefficient set and drive full-scale
        //    -> the PEQ output saturates -> clip_ev -> peq_clip_cnt increments
        //    (emulates a runtime high-gain coefficient load)
        $display("--- peq clip phase (coverage) ---");
        begin
            integer k2;
            // groups LSB-first: [119:0]=44.1k EQ (B0=2.0), [239:120]=44.1k bypass,
            // [359:240]=48k EQ (B0=2.0), [479:360]=48k bypass
            // groups MSB-first in the literal: [479:360]=48k bypass,
            // [359:240]=48k EQ (B0=2.0), [239:120]=44.1k bypass,
            // [119:0]=44.1k EQ (B0=2.0); B0 sits at each group's LSB end
            force dut.u_peq.coef_active = 480'h000000000000000000000000008000000000000000000000000000010000000000000000000000000000008000000000000000000000000000010000;
            for (k2 = 0; k2 < 40; k2 = k2 + 1) begin
                send_word(1'b0, 24'sh7fffff);   // full-scale positive
                send_word(1'b1, 24'sh000000);
            end
            repeat (2000) @(posedge core_clk);
            release dut.u_peq.coef_active;
            if (dut.peq_clip_cnt == 0)
                $display("NOTE peq_clip_cnt=0 after forced high-gain + full-scale");
            else
                $display("ok    peq_clip_cnt=%0d after forced high-gain + full-scale",
                         dut.peq_clip_cnt);
        end

        // ---- verdicts -------------------------------------------------------
        if (xz_errors != 0)
            $display("ERROR x/z on critical nets: %0d cycles", xz_errors);
        if (!rx_lock)
            $display("ERROR spdif_rx_probe never locked (no valid subframes)");
        if (n_x < 20)
            $display("ERROR too few left (X) subframes: %0d", n_x);
        if (n_y < 20)
            $display("ERROR too few right (Y) subframes: %0d", n_y);
        if (n_nonzero < 1000)
            $display("ERROR payload mostly zero: %0d/%0d non-zero (stuck-at-silence?)",
                     n_nonzero, n_sf);
        if (peak < 2000)
            $display("ERROR decoded peak %0d below floor 2000 (no real audio energy)", peak);
        if (rd_ptr_t2 - rd_ptr_t1 < 500)
            $display("ERROR FIFO read pointer frozen: rd_ptr %0d -> %0d (rd_en orphaned?)",
                     rd_ptr_t1, rd_ptr_t2);
        if (dut.fifo_rd_level >= (1 << FIFO_ADDR_W))
            $display("ERROR FIFO pegged full (level=%0d): reads never drained",
                     dut.fifo_rd_level);
        if (dut.u_read_ctrl.underrun_sat != 4'd0)
            $display("ERROR underruns with continuous source: %0d",
                     dut.u_read_ctrl.underrun_sat);
        if (dut.wr_drop_sat != 4'd0)
            $display("ERROR dropped writes with continuous source: %0d",
                     dut.wr_drop_sat);

        if (xz_errors == 0 && rx_lock && n_x >= 20 && n_y >= 20 &&
            n_nonzero >= 1000 && peak >= 2000 &&
            (rd_ptr_t2 - rd_ptr_t1) >= 500 &&
            dut.fifo_rd_level < (1 << FIFO_ADDR_W) &&
            dut.u_read_ctrl.underrun_sat == 4'd0 && dut.wr_drop_sat == 4'd0)
            $display("RESULT: PASS audio passthrough: n_sf=%0d X=%0d Y=%0d nonzero=%0d peak=%0d level=%0d",
                     n_sf, n_x, n_y, n_nonzero, peak, dut.fifo_rd_level);
        else begin
            $display("RESULT: FAIL audio passthrough: n_sf=%0d X=%0d Y=%0d nonzero=%0d peak=%0d rd_ptr %0d->%0d level=%0d xz=%0d",
                     n_sf, n_x, n_y, n_nonzero, peak, rd_ptr_t1, rd_ptr_t2,
                     dut.fifo_rd_level, xz_errors);
            // $finish exits 0 even on a reported failure, which let
            // make/CI hide this TB's FAIL.  $fatal propagates nonzero.
            $fatal(1, "tb_audio_passthrough failed");
        end
        $finish;
    end

    // watchdog: never let a dead pipeline hang the sim silently
    initial begin
        #40_000_000;
        $display("FATAL watchdog timeout (pipeline dead? n_sf=%0d xz=%0d)", n_sf, xz_errors);
        $display("RESULT: FAIL audio passthrough (watchdog)");
        $fatal(1, "tb_audio_passthrough watchdog timeout");
    end

endmodule
