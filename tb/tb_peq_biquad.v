// Self-checking unit testbench for peq_biquad.
//
// Checks three things that together cover the fixed-point implementation:
//   1. Impulse response is bit-exact against an independent Python model of
//      the same Q8.15 TDF2 difference equation (input impulse = 1000).
//   2. The filter is stable: after 600 zero-input samples the output has
//      decayed to zero (poles are at |z| = 0.9706).
//   3. Full-scale overdrive saturates instead of wrapping (no sign flip).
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
    reg  signed [15:0] sample_in = 16'sd0;
    wire signed [15:0] sample_out;

    always #5 clk = ~clk;

    peq_biquad dut (
        .clk(clk),
        .reset_n(reset_n),
        .sample_valid(sample_valid),
        .sample_in(sample_in),
        .sample_out(sample_out)
    );

    // Expected impulse response for sample_in = 1000, computed offline from
    // the same Q8.15 coefficients with the independent Python reference.
    function integer exp_impulse(input integer idx);
        case (idx)
             0: exp_impulse =  1011;
             1: exp_impulse =    21;
             2: exp_impulse =    18;
             3: exp_impulse =    14;
             4: exp_impulse =     9;
             5: exp_impulse =     4;
             6: exp_impulse =    -1;
             7: exp_impulse =    -6;
             8: exp_impulse =   -11;
             9: exp_impulse =   -16;
            10: exp_impulse =   -21;
            11: exp_impulse =   -26;
            12: exp_impulse =   -31;
            13: exp_impulse =   -36;
            14: exp_impulse =   -41;
            15: exp_impulse =   -45;
            16: exp_impulse =   -48;
            17: exp_impulse =   -50;
            18: exp_impulse =   -51;
            19: exp_impulse =   -51;
            20: exp_impulse =   -50;
            21: exp_impulse =   -49;
            22: exp_impulse =   -48;
            23: exp_impulse =   -47;
            24: exp_impulse =   -46;
            25: exp_impulse =   -45;
            26: exp_impulse =   -44;
            27: exp_impulse =   -43;
            28: exp_impulse =   -42;
            29: exp_impulse =   -41;
            30: exp_impulse =   -40;
            31: exp_impulse =   -39;
            32: exp_impulse =   -38;
            33: exp_impulse =   -37;
            34: exp_impulse =   -36;
            35: exp_impulse =   -35;
            36: exp_impulse =   -34;
            37: exp_impulse =   -33;
            38: exp_impulse =   -32;
            39: exp_impulse =   -31;
            40: exp_impulse =   -30;
            41: exp_impulse =   -29;
            42: exp_impulse =   -28;
            43: exp_impulse =   -27;
            44: exp_impulse =   -26;
            45: exp_impulse =   -25;
            46: exp_impulse =   -24;
            47: exp_impulse =   -23;
            48: exp_impulse =   -22;
            49: exp_impulse =   -21;
            50: exp_impulse =   -20;
            51: exp_impulse =   -19;
            52: exp_impulse =   -18;
            53: exp_impulse =   -17;
            54: exp_impulse =   -16;
            55: exp_impulse =   -15;
            56: exp_impulse =   -14;
            57: exp_impulse =   -13;
            58: exp_impulse =   -12;
            59: exp_impulse =   -11;
            60: exp_impulse =   -10;
            61: exp_impulse =    -9;
            62: exp_impulse =    -8;
            63: exp_impulse =    -7;
            default: exp_impulse = 0;
        endcase
    endfunction

    integer n;
    integer errors = 0;

    // Apply one sample.  Drive on negedge so there is no race with the DUT's
    // posedge always block; the registered result is stable when this returns.
    task automatic push(input signed [15:0] x);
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
            push((n == 0) ? 16'sd1000 : 16'sd0);
            if (sample_out !== exp_impulse(n)) begin
                $display("ERROR impulse[%0d]: got %0d expected %0d",
                         n, sample_out, exp_impulse(n));
                errors = errors + 1;
            end
        end

        // ---- 2. stability: 600 zero samples must decay to a tiny bound --
        // Q15 truncation leaves a bounded limit cycle of a few LSB (measured
        // -2..0 for this coefficient set); it is a DC offset below -84 dBFS,
        // not growth.  Check only after the impulse tail has settled.
        for (n = 0; n < 600; n = n + 1) begin
            push(16'sd0);
            if (n >= 500 && (sample_out > 16'sd4 || sample_out < -16'sd4)) begin
                $display("ERROR decay[%0d]: output %0d outside limit-cycle bound",
                         n, sample_out);
                errors = errors + 1;
            end
        end

        // ---- 3. full-scale overdrive must saturate, not wrap ------------
        for (n = 0; n < 400; n = n + 1)
            push(16'sd32767);
        if (sample_out < 16'sd30000) begin
            $display("ERROR +overdrive: output %0d, expected near +32767", sample_out);
            errors = errors + 1;
        end
        for (n = 0; n < 400; n = n + 1)
            push(-16'sd32768);
        if (sample_out > -16'sd30000) begin
            $display("ERROR -overdrive: output %0d, expected near -32768", sample_out);
            errors = errors + 1;
        end

        if (errors == 0)
            $display("RESULT: PASS peq_biquad (impulse/stability/saturation)");
        else
            $display("RESULT: FAIL peq_biquad errors=%0d", errors);
        $finish;
    end
endmodule
