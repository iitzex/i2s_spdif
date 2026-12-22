// Board-path integration testbench for i2s_spdif_fifo.
//
// Drives a real interleaved I2S stream (independent BCLK domain, standard
// I2S_DELAY=1, 16-bit) into the full board path and decodes the S/PDIF output
// with the independent spdif_rx_probe checker.  Verifies the P0 requirements:
//
//   1. L/R is deterministic: a left-only signal appears only in left
//      subframes (preamble Z/X), a right-only signal only in right
//      subframes (preamble Y); a left-only tone never leaks into right.
//   2. subframes alternate left/right and use valid IEC 60958 preambles.
//   3. channel comes from the real per-word tag, not strobe parity.
//   4. BMC boundaries, even parity, and V/U fields decode correctly.
//   5. the `rd_und` underrun counter is reachable; see tb_fifo_read_ctrl.
//
// PEQ applies a +3 dB 1 kHz boost per channel; a DC/constant input is not
// bit-exact, so checks are on channel routing/order, not exact payload.
//
// `timescale 1ns/1ps
`default_nettype none

module tb_i2s_spdif_fifo;

    localparam WIDTH = 24;
    localparam FIFO_ADDR_W = 11;
    localparam FIFO_PREFILL_WORDS = 1 << (FIFO_ADDR_W - 1);
    localparam FIFO_UNDERFILL_WORDS = 1;

    reg core_clk = 1'b0;
    reg reset_n  = 1'b0;
    reg bclk     = 1'b0;
    reg bclk_enable = 1'b1;
    reg lrck     = 1'b1;
    reg i2s_data = 1'b0;
    reg clk25    = 1'b0;   // 25 MHz board reference (Fs detect; TB periods
                           // are far below the 44.1k window so bank stays 0)

    wire spdif_out;
    wire led_n;
    wire fifo_full;
    wire fifo_empty;
    wire fifo_rd_valid;
    wire [FIFO_ADDR_W:0] fifo_level;
    wire [7:0] dbg_core;
    wire [3:0] rd_und = dbg_core[3:0];
    localparam FIFO_LEVEL_TOLERANCE = 16;

    // core_clk = 2x bclk (board: 128Fs core vs 64Fs bclk).  Word write rate
    // (1 per 32 bclk) then matches S/PDIF read rate (1 per 64 core).
    always #8  core_clk = ~core_clk;  // 16ns period
    always #16 begin
        if (bclk_enable)
            bclk = ~bclk;              // 32ns period
    end
    always #20 clk25 = ~clk25;        // 40ns period (25 MHz)

    i2s_spdif_fifo #(
        .AUDIO_WIDTH(WIDTH),
        .I2S_DELAY(1),
        .FIFO_ADDR_W(FIFO_ADDR_W),
        .VOLUME_GAIN_Q8(224),
        .FIFO_PREFILL_WORDS(FIFO_PREFILL_WORDS),
        .FIFO_UNDERFILL_WORDS(FIFO_UNDERFILL_WORDS)
    ) dut (
        .core_clk(core_clk), .coef_active({4{120'h008000}}), .coef_clr(1'b0), 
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
        .dbg_bclk(),
        .dbg_core(dbg_core),
        .dbg_packed_sample(),
        .dbg_fifo_level(fifo_level),
        .led_n(led_n)
    );

    wire dec_clk = ~core_clk;
    wire [27:0] dec_sf;
    wire [2:0]  dec_pre;
    wire        dec_valid, dec_pre_start;
    wire [6:0]  dec_half;
    wire        dec_err_first, dec_err_boundary, dec_err_parity, dec_err_vu;

    bmc_check #(.OVERSAMPLE(0)) bmc (
        .clk(dec_clk),
        .reset_n(reset_n),
        .din(spdif_out),
        .sf(dec_sf),
        .pre(dec_pre),
        .valid(dec_valid),
        .pre_start(dec_pre_start),
        .half(dec_half),
        .err_first_data(dec_err_first),
        .err_boundary(dec_err_boundary),
        .err_parity(dec_err_parity),
        .err_vu(dec_err_vu)
    );

    // independent S/PDIF receiver, 4x oversample (rx clk = 4x half-cell)
    reg rx_clk = 1'b0;
    always #2 rx_clk = ~rx_clk;

    wire [23:0] rx_sample;
    wire        rx_valid;
    wire [2:0]  rx_pre;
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

    localparam [2:0] PRE_Z = 3'd0, PRE_X = 3'd1, PRE_Y = 3'd2;

    integer errors = 0;
    integer n_sf = 0;
    integer n_left = 0, n_right = 0;
    integer bmc_sf_count = 0;
    integer left_energy = 0, right_energy = 0;
    integer last_left_sample = 0;
    integer bit_idx, pad_idx;

    task send_slot(input ch, input [WIDTH-1:0] pat);
        begin
            @(negedge bclk);
            lrck = ch;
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

    task check_fifo_health;
        begin
            #1;
            if (rd_und != 0) begin
                $display("ERROR FIFO underrun during equal-rate input: %0d", rd_und);
                errors = errors + 1;
            end
            if (fifo_full) begin
                $display("ERROR FIFO became full during equal-rate input");
                errors = errors + 1;
            end
            if (fifo_empty || !fifo_rd_valid) begin
                $display("ERROR FIFO empty/invalid during equal-rate input");
                errors = errors + 1;
            end
            if ((fifo_level < FIFO_PREFILL_WORDS - FIFO_LEVEL_TOLERANCE) ||
                (fifo_level > FIFO_PREFILL_WORDS + FIFO_LEVEL_TOLERANCE)) begin
                $display("ERROR FIFO level outside midpoint tolerance: got %0d expected %0d +/- %0d",
                         fifo_level, FIFO_PREFILL_WORDS, FIFO_LEVEL_TOLERANCE);
                errors = errors + 1;
            end
        end
    endtask

    task check_fifo_recovered;
        begin
            #1;
            if (!dut.u_read_ctrl.prefilled || !dut.fifo_ready) begin
                $display("ERROR FIFO did not re-arm after midpoint refill: prefilled=%b ready=%b",
                         dut.u_read_ctrl.prefilled, dut.fifo_ready);
                errors = errors + 1;
            end
            if (fifo_full || fifo_empty || !fifo_rd_valid) begin
                $display("ERROR FIFO not valid after midpoint refill: full=%b empty=%b valid=%b",
                         fifo_full, fifo_empty, fifo_rd_valid);
                errors = errors + 1;
            end
            if ((fifo_level < FIFO_PREFILL_WORDS - FIFO_LEVEL_TOLERANCE) ||
                (fifo_level > FIFO_PREFILL_WORDS + FIFO_LEVEL_TOLERANCE)) begin
                $display("ERROR recovered FIFO level outside midpoint tolerance: got %0d expected %0d +/- %0d",
                         fifo_level, FIFO_PREFILL_WORDS, FIFO_LEVEL_TOLERANCE);
                errors = errors + 1;
            end
        end
    endtask

    // ordering tracking
    reg order_check = 1'b0;
    reg [2:0] prev_pre = PRE_Z;
    reg       prev_valid = 1'b0;
    reg       bmc_prev_right = 1'b0;
    reg       bmc_prev_valid = 1'b0;

    always @(posedge rx_clk) begin
        if (rx_valid && rx_lock && order_check) begin
            n_sf = n_sf + 1;

            // ---- channel / preamble routing -----------------------------
            // signed accumulation: TPDF dither (P1) puts +-1 LSB16 of
            // signal-independent noise on every subframe, so a silent
            // channel no longer sums to exactly 0 -- an unsigned slice
            // would turn the -1 LSB16 samples into 65535.
            if (rx_pre == PRE_Y) begin
                n_right = n_right + 1;
                right_energy = right_energy + $signed(rx_sample[23:8]);
            end else begin
                n_left = n_left + 1;
                left_energy = left_energy + $signed(rx_sample[23:8]);
            end

            // ---- ordering: strict left/right alternation ----------------
            // subframes alternate; never two rights in a row, never two
            // lefts in a row (a left subframe after a left is only the very
            // first one).
            if (prev_valid) begin
                if (rx_pre == PRE_Y && prev_pre == PRE_Y) begin
                    $display("ERROR two right subframes in a row (n=%0d)", n_sf);
                    errors = errors + 1;
                end
                if (rx_pre != PRE_Y && prev_pre != PRE_Y) begin
                    $display("ERROR two left subframes in a row (n=%0d pre=%0d prev=%0d)",
                             n_sf, rx_pre, prev_pre);
                    errors = errors + 1;
                end
            end
            prev_pre = rx_pre;
            prev_valid = 1'b1;
        end
    end

    // Independent half-cell decoder checks the actual board-path output,
    // including BMC transition rules, preambles, parity, and V/U bits.
    always @(posedge core_clk) begin
        if (reset_n) begin
            if (dec_err_first) begin
                $display("ERROR BMC first data half-cell has no transition");
                errors = errors + 1;
            end
            if (dec_err_boundary) begin
                $display("ERROR BMC boundary transition missing at half %0d", dec_half);
                errors = errors + 1;
            end
            if (dec_err_parity) begin
                $display("ERROR S/PDIF parity is not even");
                errors = errors + 1;
            end
            if (dec_err_vu) begin
                $display("ERROR S/PDIF V/U bits are not zero");
                errors = errors + 1;
            end
            if (dec_valid && order_check) begin
                reg current_right;
                current_right = (dec_pre == PRE_Y);
                bmc_sf_count = bmc_sf_count + 1;
                if (dec_pre > PRE_Y) begin
                    $display("ERROR invalid preamble code %0d", dec_pre);
                    errors = errors + 1;
                end
                if (bmc_prev_valid && (current_right == bmc_prev_right)) begin
                    $display("ERROR BMC decoder found repeated channel preamble %0d", dec_pre);
                    errors = errors + 1;
                end
                bmc_prev_right = current_right;
                bmc_prev_valid = 1'b1;
            end
        end
    end

    integer i;
    integer drain_cycles;

    initial begin
        // reset
        repeat (8) @(posedge core_clk);
        reset_n <= 1;
        repeat (4) @(posedge bclk);

        // dummy slot to establish prev_lrck
        send_slot(1'b1, 24'h000000);

        // Fill to the 2048-entry FIFO midpoint before starting transmission.
        for (i = 0; i < (FIFO_PREFILL_WORDS/2 + 8); i = i + 1) begin
            send_slot(1'b0, 24'h200000);   // left-only nonzero
            send_slot(1'b1, 24'h000000);   // right silent
        end
        if (dut.u_activity_led.led_level < 8'd16) begin
            $display("ERROR U16 activity level did not follow I2S input: %0d",
                     dut.u_activity_led.led_level);
            errors = errors + 1;
        end

        order_check = 1'b1;

        for (i = 0; i < 200; i = i + 1) begin
            send_slot(1'b0, 24'h200000);   // left-only nonzero
            send_slot(1'b1, 24'h000000);   // right silent
            if (i == 99)
                check_fifo_health();
        end

        // Pause the source and verify empty FIFO disarms playback until it
        // has refilled to the midpoint.
        order_check = 1'b0;
        bclk_enable = 1'b0;
        drain_cycles = 0;
        while ((!fifo_empty || dut.u_read_ctrl.prefilled) &&
               (drain_cycles < FIFO_PREFILL_WORDS*64 + 1024)) begin
            @(posedge core_clk);
            #1;
            drain_cycles = drain_cycles + 1;
        end
        if (!fifo_empty || dut.u_read_ctrl.prefilled) begin
            $display("ERROR FIFO did not disarm after source pause: empty=%b prefilled=%b level=%0d",
                     fifo_empty, dut.u_read_ctrl.prefilled, fifo_level);
            errors = errors + 1;
        end
        repeat (64*16) @(posedge core_clk);
        #1;
        // rd_und counts drain events (gate disarms): one pause = one event
        if (rd_und < 4'd1) begin
            $display("ERROR expected a drain event during empty pause: %0d", rd_und);
            errors = errors + 1;
        end

        // Refill to below midpoint; playback must remain disarmed.
        bclk_enable = 1'b1;
        for (i = 0; i < (FIFO_PREFILL_WORDS/2 - 4); i = i + 1) begin
            send_slot(1'b0, 24'h200000);
            send_slot(1'b1, 24'h000000);
        end
        #1;
        if (dut.u_read_ctrl.prefilled || dut.fifo_ready ||
            (fifo_level >= FIFO_PREFILL_WORDS)) begin
            $display("ERROR FIFO re-armed before midpoint: prefilled=%b ready=%b level=%0d",
                     dut.u_read_ctrl.prefilled, dut.fifo_ready, fifo_level);
            errors = errors + 1;
        end

        // Cross midpoint and allow a few subframes to consume from the FIFO.
        for (i = 0; i < 12; i = i + 1) begin
            send_slot(1'b0, 24'h200000);
            send_slot(1'b1, 24'h000000);
        end
        check_fifo_recovered();

        $display("pause/resume: rebuffered in %0d core cycles, level=%0d rd_und=%0d",
                 drain_cycles, fifo_level, rd_und);

        // Allow decoder and telemetry to settle after resume.
        repeat (2000) @(posedge rx_clk);

        $display("---- integration results ----");
        $display("n_sf=%0d bmc_sf=%0d n_left=%0d n_right=%0d",
                 n_sf, bmc_sf_count, n_left, n_right);
        $display("left_energy=%0d right_energy=%0d", left_energy, right_energy);
        $display("rd_und_after_drain=%0d dbg_core=%h", rd_und, dbg_core);

        if (n_sf < 16) begin
            $display("ERROR too few subframes n_sf=%0d", n_sf);
            errors = errors + 1;
        end
        if (n_left < 4 || n_right < 4) begin
            $display("ERROR L/R imbalance left=%0d right=%0d", n_left, n_right);
            errors = errors + 1;
        end
        if (bmc_sf_count < 16) begin
            $display("ERROR too few BMC-checked subframes n=%0d", bmc_sf_count);
            errors = errors + 1;
        end
        // left-only input: the right channel may only carry the TPDF dither
        // noise floor (+-1 LSB16 per subframe, zero-mean), never signal
        if (right_energy > 200 || right_energy < -200) begin
            $display("ERROR right-channel energy on left-only input: %0d", right_energy);
            errors = errors + 1;
        end
        if (left_energy <= 0) begin
            $display("ERROR no left-channel energy: %0d", left_energy);
            errors = errors + 1;
        end

        if (errors == 0)
            $display("RESULT: PASS tb_i2s_spdif_fifo (I2S->FIFO->PEQ->SPDIF, channel routing, BMC/parity/VU)");
        else begin
            $display("RESULT: FAIL tb_i2s_spdif_fifo errors=%0d", errors);
            $fatal(1, "tb_i2s_spdif_fifo failed");
        end
        $finish;
    end

    // watchdog
    initial begin
        repeat (400000) @(posedge core_clk);
        $display("RESULT: FAIL timeout n_sf=%0d", n_sf);
        $fatal(1, "tb_i2s_spdif_fifo timed out");
    end

endmodule
`default_nettype wire
