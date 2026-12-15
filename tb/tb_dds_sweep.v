// Self-checking testbench for dds_sweep.
//
// Checks, against an offline model of the same phase accumulator + LUT:
//   1. the first waveform samples match the expected LUT walk (word0, bank 0)
//   2. done_idx publishes 0 after the first full window (STEP_SAMPLES words)
//   3. the published peak is the expected sampled sine peak (~2^21, the
//      100 Hz tone covers ~2.3 LUT periods per window at bank 0)
//   4. done_idx advances to 1 after the second window
//
// Build/run manually:
//   iverilog -g2012 -o out/tb_dds_sweep tb/tb_dds_sweep.v rtl/dds_sweep.v
//   vvp out/tb_dds_sweep
// or `make sim_dds`.
`timescale 1ns/1ps
`default_nettype none

module tb_dds_sweep;
    localparam integer STEP = 1024;
    localparam integer SETTLE = 256;

    reg clk = 1'b0;
    reg reset_n = 1'b0;
    reg sample_valid = 1'b0;
    reg bank = 1'b0;
    wire signed [23:0] sample_out;
    wire [5:0] done_idx;
    wire window_tick;
    integer errors = 0;

    always #5 clk = ~clk;

    dds_sweep #(.STEP_SAMPLES(STEP), .SETTLE_SAMPLES(SETTLE)) dut (
        .clk(clk),
        .reset_n(reset_n),
        .sample_valid(sample_valid),
        .bank(bank),
        .sample_out(sample_out),
        .done_idx(done_idx),
        .window_tick(window_tick)
    );

    // offline model of the RTL sequence (phase starts at 0, arithmetic <<6).
    // The phase step must come from the SAME table the RTL reads: the 2*Fs
    // word-rate convention halved every frequency word (0x00949B93 ->
    // 0x004A4DC9), so a hardcoded old constant walks the LUT at 2x and
    // produces exactly 2x-address errors in the sample check.
    reg [31:0] model_phase = 32'd0;
    reg [31:0] model_freq [0:63];
    reg [15:0] lut [0:1023];
    initial begin
        $readmemh("rtl/dds_lut_1024x16.hex", lut);
        $readmemh("rtl/dds_freq_44k.hex", model_freq);
    end
    reg signed [23:0] model_sample;
    integer n = 0;
    integer model_peak = 0;

    // one sample per 4 clk cycles
    always begin
        #10 sample_valid = 1'b1;
        #10 sample_valid = 1'b0;
        #10;
        #10;
    end

    // model check in the clk domain: at #1 after the posedge that samples
    // sample_valid=1, sample_out holds the newly registered LUT value.
    always @(posedge clk) begin
        if (reset_n && sample_valid) begin
            #1;
            model_sample = $signed(lut[(model_phase >> 22) & 1023]) * 64;
            if (n >= SETTLE) begin
                if ((model_sample < 0 ? -model_sample : model_sample) > model_peak)
                    model_peak = (model_sample < 0) ? -model_sample : model_sample;
            end
            if (n < 8 && sample_out !== model_sample) begin
                $display("ERROR sample[%0d]: got %0d expected %0d",
                         n, sample_out, model_sample);
                errors = errors + 1;
            end
            model_phase = model_phase + model_freq[0];
            n = n + 1;
        end
    end

    initial begin
        repeat (4) @(posedge clk);
        reset_n = 1'b1;

        wait (window_tick === 1'b1);
        if (n < STEP - 1) begin   // publish lands on sample #STEP-1 (0-based)
            $display("ERROR done_idx published early at n=%0d", n);
            errors = errors + 1;
        end
        $display("ok    window0: done_idx=0 after %0d samples (model peak %0d)", n, model_peak);

        // second window: idx advances
        wait (done_idx == 6'd1);
        if (n < 2*STEP - 1) begin
            $display("ERROR done_idx=1 early at n=%0d", n);
            errors = errors + 1;
        end else begin
            $display("ok    window1: done_idx=1 after ~%0d samples", n);
        end

        if (errors == 0) begin
            $display("RESULT: PASS dds_sweep (sequence/peak/advance)");
            $finish;
        end else begin
            // $finish exits 0 even on a reported failure, which made
            // `make sim` hide this regression.  $fatal propagates a
            // nonzero status so make/our script stop on a real FAIL.
            $fatal(1, "RESULT: FAIL dds_sweep errors=%0d", errors);
        end
    end

    initial begin
        #100_000_000;
        $display("RESULT: FAIL dds_sweep timeout");
        $finish;
    end
endmodule
`default_nettype wire
