// Self-checking unit testbench for peq_biquad.
//
// Checks five things that together cover the fixed-point implementation:
//   1. Impulse response is bit-exact against an independent Python model of
//      the same Q8.15 TDF2 difference equation WITH 1st-order error feedback
//      (input impulse = 256000 = the 16-bit-era 1000 impulse MSB-aligned
//      into 24 bits, P3-2B).
//   2. The filter is stable: after 600 zero-input samples the output has
//      decayed to the EF tail (poles are at |z| = 0.9706).
//   3. Full-scale overdrive saturates instead of wrapping (no sign flip).
//   4. Silence tail: EF must park at 0 (truncation parked at -2 LSB,
//      round-to-nearest at -23 LSB; both were rejected).
//   5. DC tracking: the output MEAN equals the DC input exactly (the EF
//      carry makes the average of the quantized output equal the ideal).
//
// Build/run manually:
//   iverilog -g2012 -o out/tb_peq_biquad tb/tb_peq_biquad.v rtl/peq_biquad.v
//   vvp out/tb_peq_biquad
// or `make sim_peq`.

`timescale 1ns/1ps
`default_nettype none

module tb_peq_biquad;
    reg               clk = 1'b0;
    reg               reset_n = 1'b0;
    reg               sample_valid = 1'b0;
    reg  signed [23:0] sample_in = 24'sd0;
    wire signed [23:0] sample_out;

    always #5 clk = ~clk;

    peq_biquad dut (
        .clk(clk),
        .reset_n(reset_n),
        .sample_valid(sample_valid),
        .state_clr(1'b0),
        // canonical un-scaled +3 dB @ 1 kHz / Q=2 set (Q8.15)
        .b0(24'sh008188), .b1(24'shFF09F1), .b2(24'sh00770B),
        .a1(24'shFF09F1), .a2(24'sh007893),
        .sample_in(sample_in),
        .sample_out(sample_out)
    );

    // Expected impulse response for sample_in = 256000 (24-bit scale),
    // computed offline from the same Q8.15 coefficients with the independent
    // Python reference (EF: e_next = y_in mod 2^15, cleared on saturation;
    // output truncated to 24-bit LSB).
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

    // Apply one sample.  Drive on negedge so there is no race with the DUT's
    // posedge always block; the registered result is stable when this returns.
    task automatic push(input signed [23:0] x);
        begin

            @(negedge clk);
            sample_in    = x;
            sample_valid = 1'b1;
            @(posedge clk);     // DUT captures
            @(negedge clk);
            sample_valid = 1'b0;
            @(posedge clk);     // idle cycle
            #1;
        end
    endtask

    initial begin
        repeat (4) @(posedge clk);
        reset_n = 1'b1;
        @(posedge clk);

        // ---- 1. bit-exact impulse response ------------------------------
        for (n = 0; n < 64; n = n + 1) begin
            push((n == 0) ? 24'sd256000 : 24'sd0);
            if (sample_out !== exp_impulse(n)) begin
                $display("ERROR impulse[%0d]: got %0d expected %0d",
                         n, sample_out, exp_impulse(n));
                errors = errors + 1;
            end
        end

        // ---- 2. stability + EF tail contract ----------------------------
        // With 1st-order error feedback the silence tail parks at exactly 0
        // (truncation parked at -2 LSB, round-to-nearest at -23 LSB; see the
        // quantizer note in peq_biquad.v).  Values outside {0, -1} fail.
        for (n = 0; n < 600; n = n + 1) begin
            push(24'sd0);
            if (n >= 500 && (sample_out > 24'sd0 || sample_out < -24'sd1)) begin
                $display("ERROR decay[%0d]: output %0d outside EF tail bound",
                         n, sample_out);
                errors = errors + 1;
            end
        end

        // ---- 3. full-scale overdrive must saturate, not wrap ------------
        for (n = 0; n < 400; n = n + 1)
            push(24'sd8388607);
        if (sample_out < 24'sd7680000) begin
            $display("ERROR +overdrive: output %0d, expected near +8388607", sample_out);
            errors = errors + 1;
        end
        for (n = 0; n < 400; n = n + 1)
            push(-24'sd8388608);
        if (sample_out > -24'sd7680000) begin
            $display("ERROR -overdrive: output %0d, expected near -8388608", sample_out);
            errors = errors + 1;
        end

        // ---- 4. DC tracking: mean of quantized output == DC input --------
        // EF carry makes sum(output) - sum(ideal) telescope to (e_first -
        // e_last), so the 2000-sample mean must equal the input to within
        // the EF bound (16-bit era: +-2 LSB16; 24-bit scale: +-2*256).
        for (n = 0; n < 2000; n = n + 1)
            push(24'sd25600);
        dc_sum = 32'sd0;
        for (n = 0; n < 2000; n = n + 1) begin
            push(24'sd25600);
            dc_sum = dc_sum + sample_out;
        end
        if (dc_sum > 32'sd51200512 || dc_sum < 32'sd51199488) begin
            $display("ERROR DC+ mean: sum %0d, expected 51200000 (+-512)", dc_sum);
            errors = errors + 1;
        end
        for (n = 0; n < 2000; n = n + 1)
            push(-24'sd25600);
        dc_sum = 32'sd0;
        for (n = 0; n < 2000; n = n + 1) begin
            push(-24'sd25600);
            dc_sum = dc_sum + sample_out;
        end
        if (dc_sum > -32'sd51199488 || dc_sum < -32'sd51200512) begin
            $display("ERROR DC- mean: sum %0d, expected -51200000 (+-512)", dc_sum);
            errors = errors + 1;
        end

        if (errors == 0)
            $display("RESULT: PASS peq_biquad (impulse/stability/saturation/EF-DC)");
        else
            $display("RESULT: FAIL peq_biquad errors=%0d", errors);
        $finish;
    end
endmodule
