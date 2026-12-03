// Self-checking testbench for peq_stereo.
//
// This is the regression test for the bug found on the board with the
// measurement bitstream: the FIFO stream is interleaved L/R at 88.2 kHz, but
// the coefficients are tuned for 44.1 kHz.  A single shared biquad advanced on
// every strobe put the +3 dB peak at 2 kHz instead of 1 kHz.
//
// The test drives an interleaved stream (one strobe per channel word) and
// checks:
//   1. 1 kHz on one channel only: +3 dB peak (11603 +-3%), other channel 0.
//   2. 2 kHz on one channel only: ~0.3 dB (+8509 +-3%), other channel 0.
//   3. 1 kHz on both channels: both peaks in the +3 dB band and equal.
//
// Sample values are generated at the digital frequency 1 kHz / 44.1 kHz, so
// the absolute simulation clock rate is irrelevant to the response.
//
// Build/run manually:
//   iverilog -g2012 -o out/tb_peq_stereo tb/tb_peq_stereo.v \
//       rtl/peq_stereo.v rtl/peq_biquad.v
//   vvp out/tb_peq_stereo

`timescale 1ns/1ps
`default_nettype none

module tb_peq_stereo;
    localparam integer FS_CH = 44100;   // per-channel sample rate the coefficients target

    reg               clk = 1'b0;
    reg               reset_n = 1'b0;
    reg               sample_valid = 1'b0;
    reg               sample_ch = 1'b0;
    reg  signed [15:0] sample_in = 16'sd0;
    wire signed [15:0] sample_out;
    wire              sample_ch_out;

    always #5 clk = ~clk;

    peq_stereo dut (
        .clk(clk),
        .reset_n(reset_n),
        .sample_valid(sample_valid),
        .sample_ch(sample_ch),
        .sample_in(sample_in),
        .sample_out(sample_out),
        .sample_ch_out(sample_ch_out)
    );

    integer errors = 0;

    // Apply one interleaved word.  Drive on negedge to avoid a race with the
    // DUT posedge; sample_out is updated by the enabled filter and selected by
    // the wrapper mux when this task returns.  `ch` is the real per-word
    // channel tag (0=left, 1=right).
    task automatic push(input signed [15:0] x, input ch);
        begin
            @(negedge clk);
            sample_in    = x;
            sample_ch    = ch;
            sample_valid = 1'b1;
            @(posedge clk);
            @(negedge clk);
            sample_valid = 1'b0;
            @(posedge clk);
            #1;
        end
    endtask

    task automatic do_reset;
        begin
            reset_n = 1'b0;
            repeat (3) @(posedge clk);
            @(negedge clk);
            reset_n = 1'b1;
            @(posedge clk);
        end
    endtask

    // Integer sample at digital frequency freq/FS_CH.
    task automatic tone(input integer i, input integer freq, input integer amp,
                        output signed [15:0] x);
        real phase;
        begin
            phase = 2.0 * 3.141592653589793 * freq * i / FS_CH;
            x = $rtoi(amp * $sin(phase));
        end
    endtask

    // Run one measurement.  both=0 drives the second channel with silence,
    // both=1 drives the same tone into both channels.  Peak tracking starts
    // after 2000 per-channel samples so start-up transients are excluded.
    task automatic measure(input integer freq, input integer amp, input integer both,
                           output integer peak0, output integer peak1);
        integer i;
        integer a;
        reg signed [15:0] x;
        begin
            peak0 = 0;
            peak1 = 0;
            do_reset;
            for (i = 0; i < 8000; i = i + 1) begin
                tone(i, freq, amp, x);

                push(x, 1'b0);
                a = (sample_out < 0) ? -sample_out : sample_out;
                if (i >= 2000 && a > peak0) peak0 = a;

                push(both ? x : 16'sd0, 1'b1);
                a = (sample_out < 0) ? -sample_out : sample_out;
                if (i >= 2000 && a > peak1) peak1 = a;
            end
        end
    endtask

    task automatic check_peak(input [255:0] name, input integer got,
                              input integer lo, input integer hi);
        begin
            if (got < lo || got > hi) begin
                $display("ERROR %0s: peak %0d outside [%0d, %0d]", name, got, lo, hi);
                errors = errors + 1;
            end else begin
                $display("ok    %0s: peak %0d in [%0d, %0d]", name, got, lo, hi);
            end
        end
    endtask

    integer p0, p1;

    initial begin
        repeat (4) @(posedge clk);

        // ---- 1. 1 kHz, one channel: +3 dB, other channel silent ----------
        measure(1000, 8192, 0, p0, p1);
        check_peak("1k boost",   p0, 11255, 11951);
        if (p1 > 1) begin
            $display("ERROR 1k isolation: silent channel peak %0d, expected 0", p1);
            errors = errors + 1;
        end else begin
            $display("ok    1k isolation: silent channel peak %0d", p1);
        end

        // ---- 2. 2 kHz must be near unity, not the +3 dB peak -------------
        measure(2000, 8192, 0, p0, p1);
        check_peak("2k flat", p0, 8254, 8764);
        if (p1 > 1) begin
            $display("ERROR 2k isolation: silent channel peak %0d, expected 0", p1);
            errors = errors + 1;
        end

        // ---- 3. same tone on both channels: equal independent states -----
        measure(1000, 8192, 1, p0, p1);
        check_peak("both 1k ch0", p0, 11255, 11951);
        check_peak("both 1k ch1", p1, 11255, 11951);
        if ((p0 - p1 > 8) || (p1 - p0 > 8)) begin
            $display("ERROR both 1k: channel mismatch %0d vs %0d", p0, p1);
            errors = errors + 1;
        end

        if (errors == 0)
            $display("RESULT: PASS peq_stereo (per-channel rate/isolation)");
        else
            $display("RESULT: FAIL peq_stereo errors=%0d", errors);
        $finish;
    end
endmodule
