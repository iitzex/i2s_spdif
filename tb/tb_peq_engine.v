// Self-checking unit testbench for peq_engine (multi-band, time-multiplexed).
//
// The core regression: with band 1 = the canonical un-scaled +3 dB @ 1 kHz
// peaking set and band 2 = transparent bypass, the cascade MUST reproduce the
// old single peq_biquad's impulse response BIT-EXACT (the expected table below
// is the independent Python reference also used by the old tb_peq_biquad).
// That pins the time-multiplexed sequencing to the exact same arithmetic.
//
// Also covered: silence tail parks at 0 (EF), DC mean tracking, saturation
// without wrap (clip counters), per-channel independence, bank-switch state
// clear on both channels.
//
// Build/run manually:
//   iverilog -g2012 -o out/tb_peq_engine tb/tb_peq_engine.v rtl/peq_engine.v
//   vvp out/tb_peq_engine
// or `make sim_peq`.

`timescale 1ns/1ps
`default_nettype none

module tb_peq_engine;
    reg               clk = 1'b0;
    reg               reset_n = 1'b0;
    reg               sample_valid = 1'b0;
    reg               sample_ch = 1'b0;
    reg               state_clr = 1'b0;
    reg               peq_bypass = 1'b0;
    reg               bank = 1'b0;
    reg  signed [23:0] sample_in = 24'sd0;
    wire signed [23:0] sample_out;
    wire               sample_ch_out;
    wire [3:0]         dbg_peq_clip;
    wire               clip_ev;

    always #5 clk = ~clk;

    // canonical un-scaled +3 dB @ 1 kHz / Q=2 set (Q8.15)
    localparam signed [23:0] B0 = 24'sh008188, B1 = 24'shFF09F1,
                             B2 = 24'sh00770B, A1 = 24'shFF09F1,
                             A2 = 24'sh007893;
    // transparent bypass band
    localparam signed [23:0] BP0 = 24'sh008000, BZ = 24'sd0;

    // group index = bank*2 + band; {B0,B1,B2,A1,A2} per group
    wire [479:0] coeffs = {
        /* g3: 48k bypass */ BZ, BZ, BZ, BZ, BP0,
        /* g2: 48k EQ     */ A2, A1, B2, B1, B0,   // same set: bank-invariant test
        /* g1: 44.1 bypass*/ BZ, BZ, BZ, BZ, BP0,
        /* g0: 44.1 EQ    */ A2, A1, B2, B1, B0
    };

    peq_engine #(.N_BANDS(2), .N_BANKS(2)) dut (
        .clk(clk), .reset_n(reset_n),
        .sample_valid(sample_valid), .sample_ch(sample_ch),
        .state_clr(state_clr), .peq_bypass(peq_bypass), .bank(bank),
        .coeffs(coeffs), .sample_in(sample_in),
        .sample_out(sample_out), .sample_ch_out(sample_ch_out),
        .dbg_peq_clip(dbg_peq_clip), .clip_ev(clip_ev)
    );

    // Expected impulse response for sample_in = 256000 (24-bit scale),
    // computed offline from the same Q8.15 coefficients with the independent
    // Python reference (EF: e_next = y_in mod 2^15, cleared on saturation;
    // output truncated to 24-bit LSB).  Band 2 is bypass, so the cascade
    // response equals the single-biquad response bit for bit.
    function integer exp_impulse(input integer idx);
        case (idx)
             0: exp_impulse =   259062;   1: exp_impulse =     5886;
             2: exp_impulse =     5368;   3: exp_impulse =     4775;
             4: exp_impulse =     4122;   5: exp_impulse =     3426;
             6: exp_impulse =     2703;   7: exp_impulse =     1969;
             8: exp_impulse =     1239;   9: exp_impulse =      527;
            10: exp_impulse =    -154;  11: exp_impulse =    -793;
            12: exp_impulse =   -1379;  13: exp_impulse =   -1904;
            14: exp_impulse =   -2361;  15: exp_impulse =   -2745;
            16: exp_impulse =   -3053;  17: exp_impulse =   -3283;
            18: exp_impulse =   -3435;  19: exp_impulse =   -3511;
            20: exp_impulse =   -3513;  21: exp_impulse =   -3446;
            22: exp_impulse =   -3315;  23: exp_impulse =   -3127;
            24: exp_impulse =   -2888;  25: exp_impulse =   -2606;
            26: exp_impulse =   -2290;  27: exp_impulse =   -1947;
            28: exp_impulse =   -1585;  29: exp_impulse =   -1213;
            30: exp_impulse =    -839;  31: exp_impulse =    -470;
            32: exp_impulse =    -113;  33: exp_impulse =     225;
            34: exp_impulse =     539;  35: exp_impulse =     824;
            36: exp_impulse =    1076;  37: exp_impulse =    1293;
            38: exp_impulse =    1472;  39: exp_impulse =    1611;
            40: exp_impulse =    1711;  41: exp_impulse =    1771;
            42: exp_impulse =    1793;  43: exp_impulse =    1778;
            44: exp_impulse =    1729;  45: exp_impulse =    1649;
            46: exp_impulse =    1541;  47: exp_impulse =    1409;
            48: exp_impulse =    1257;  49: exp_impulse =    1090;
            50: exp_impulse =     911;  51: exp_impulse =     724;
            52: exp_impulse =     534;  53: exp_impulse =     344;
            54: exp_impulse =     159;  55: exp_impulse =     -19;
            56: exp_impulse =    -186;  57: exp_impulse =    -340;
            58: exp_impulse =    -478;  59: exp_impulse =    -599;
            60: exp_impulse =    -701;  61: exp_impulse =    -783;
            62: exp_impulse =    -845;  63: exp_impulse =    -887;
            default: exp_impulse = 0;
        endcase
    endfunction

    integer n;
    integer errors = 0;
    integer dc_sum;

    // Apply one sample on channel `ch`.  The engine finishes ~14 cycles after
    // the pop; wait long enough, then the registered result is stable.
    task automatic push(input ch, input signed [23:0] x);
        begin
            @(negedge clk);
            sample_ch    = ch;
            sample_in    = x;
            sample_valid = 1'b1;
            @(posedge clk);     // DUT captures (pop)
            @(negedge clk);
            sample_valid = 1'b0;
            repeat (16) @(posedge clk);   // engine update completes
            #1;
        end
    endtask

    initial begin
        repeat (4) @(posedge clk);
        reset_n = 1'b1;
        @(posedge clk);

        // ---- 1. bit-exact impulse response (left channel) ----------------
        for (n = 0; n < 64; n = n + 1) begin
            push(1'b0, (n == 0) ? 24'sd256000 : 24'sd0);
            if (sample_out !== exp_impulse(n)) begin
                $display("ERROR impulse[%0d]: got %0d expected %0d",
                         n, sample_out, exp_impulse(n));
                errors = errors + 1;
            end
        end
        if (errors == 0) $display("ok    impulse response bit-exact (cascade == old biquad)");

        // ---- 2. right-channel independence: its state is still clean ----
        push(1'b1, 24'sd0);
        if (sample_out !== 24'sd0 || sample_ch_out !== 1'b1) begin
            $display("ERROR right channel not clean: out=%0d ch=%b",
                     sample_out, sample_ch_out);
            errors = errors + 1;
        end else begin
            $display("ok    right channel independent (silent in -> silent out)");
        end

        // ---- 3. silence tail parks at 0 (EF) -----------------------------
        repeat (8) push(1'b0, 24'sd0);
        dc_sum = 0;
        for (n = 0; n < 200; n = n + 1) begin
            push(1'b0, 24'sd0);
            dc_sum = dc_sum + sample_out;
        end
        if (sample_out !== 24'sd0) begin
            $display("ERROR silence tail: parked at %0d, expected 0", sample_out);
            errors = errors + 1;
        end else begin
            $display("ok    silence tail parks at 0 (EF)");
        end

        // ---- 4. DC mean tracking (EF carry) ------------------------------
        // EF makes sum(output) - sum(ideal) telescope to (e_first - e_last),
        // so the 2000-sample mean must equal the input to within the EF bound
        // (same methodology/bound as the old tb_peq_biquad DC test).
        for (n = 0; n < 2000; n = n + 1) push(1'b0, 24'sd25600);
        dc_sum = 0;
        for (n = 0; n < 2000; n = n + 1) begin
            push(1'b0, 24'sd25600);
            dc_sum = dc_sum + sample_out;
        end
        if (dc_sum > 32'sd51200512 || dc_sum < 32'sd51199488) begin
            $display("ERROR DC+ mean: sum %0d, expected 51200000 (+-512)", dc_sum);
            errors = errors + 1;
        end else begin
            $display("ok    DC+ mean tracks ideal (sum %0d)", dc_sum);
        end
        for (n = 0; n < 2000; n = n + 1) push(1'b0, -24'sd25600);
        dc_sum = 0;
        for (n = 0; n < 2000; n = n + 1) begin
            push(1'b0, -24'sd25600);
            dc_sum = dc_sum + sample_out;
        end
        if (dc_sum > -32'sd51199488 || dc_sum < -32'sd51200512) begin
            $display("ERROR DC- mean: sum %0d, expected -51200000 (+-512)", dc_sum);
            errors = errors + 1;
        end else begin
            $display("ok    DC- mean tracks ideal (sum %0d)", dc_sum);
        end

        // ---- 5. saturation without wrap (DC overdrive) -------------------
        // un-scaled numerator reaches 1.527x full scale: a full-scale DC
        // input must saturate (clip counters move) and never sign-flip.
        dc_sum = 0;
        for (n = 0; n < 60; n = n + 1) begin
            push(1'b0, 24'sd8388607);
            dc_sum = dc_sum + sample_out;
        end
        if (dbg_peq_clip == 4'd0 || sample_out <= 24'sd0) begin
            $display("ERROR overdrive: clip=%0d out=%0d (expected clip + positive sat)",
                     dbg_peq_clip, sample_out);
            errors = errors + 1;
        end else begin
            $display("ok    overdrive saturates (clip=%0d out=%0d)",
                     dbg_peq_clip, sample_out);
        end

        // ---- 6. bank switch clears state on BOTH channels ----------------
        // ring the filter, switch bank, then one impulse per channel: each
        // must reproduce the fresh impulse head exactly.
        repeat (30) push(1'b0, 24'sd8388607);
        repeat (30) push(1'b1, 24'sd8388607);
        @(negedge clk);
        bank = 1'b1;                     // bank_chg fires on the next pop
        state_clr = 1'b1;
        push(1'b0, 24'sd0);              // state_clr sample (output 0)
        state_clr = 1'b0;
        if (sample_out !== 24'sd0) begin
            $display("ERROR bank switch sample: out=%0d expected 0", sample_out);
            errors = errors + 1;
        end
        push(1'b0, 24'sd256000);         // impulse on the cleared filter
        if (sample_out !== exp_impulse(0)) begin
            $display("ERROR post-switch impulse L: got %0d expected %0d",
                     sample_out, exp_impulse(0));
            errors = errors + 1;
        end
        // R was NOT cleared in the old wrapper -- it must be cleared now.
        push(1'b1, 24'sd256000);
        if (sample_out !== exp_impulse(0)) begin
            $display("ERROR post-switch impulse R: got %0d expected %0d",
                     sample_out, exp_impulse(0));
            errors = errors + 1;
        end else begin
            $display("ok    bank switch clears state on both channels");
        end

        // ---- 7. bypass passthrough (paired with channel label) -----------
        peq_bypass = 1'b1;
        push(1'b1, 24'shABCDEF);
        if (sample_out !== 24'shABCDEF || sample_ch_out !== 1'b1) begin
            $display("ERROR bypass: out=%h ch=%b", sample_out, sample_ch_out);
            errors = errors + 1;
        end else begin
            $display("ok    bypass passthrough paired with channel");
        end
        peq_bypass = 1'b0;

        if (errors == 0)
            $display("RESULT: PASS peq_engine");
        else begin
            $display("RESULT: FAIL peq_engine (%0d)", errors);
            $fatal(1, "tb_peq_engine failed");
        end
        $finish;
    end

    initial begin
        #4000000;
        $display("RESULT: FAIL peq_engine (timeout)");
        $fatal(1, "tb_peq_engine failed");
    end

endmodule
