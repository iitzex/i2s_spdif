// Self-checking testbench for peq_stereo.
//
// This is the regression test for the bug found on the board with the
// measurement bitstream: the FIFO stream is interleaved L/R at 88.2 kHz, but
// the coefficients are tuned for 44.1 kHz.  A single shared biquad advanced on
// every strobe put the +3 dB peak at 2 kHz instead of 1 kHz.
//
// The test drives an interleaved stream (one strobe per channel word) and
// checks:
//   1. 1 kHz on one channel only: the EQ peak stays in band (7520 +-3%), other
//      channel 0.  The board coefficient set is scaled by k=0.65 for headroom,
//      so the absolute peak is no longer the un-scaled +3 dB value.
//   2. 2 kHz on one channel only: in the flat band (~-3.4 dB, 5510 +-3%),
//      other channel 0.
//   3. 1 kHz on both channels: both peaks equal.
//   4. headroom: a full-scale 1 kHz tone on both channels must leave clip_cnt
//      at 0 (the un-scaled filter would clip; the scaled board set cannot).
//   5. clip counter self-check: a second instance with the canonical un-scaled
//      numerator does saturate on DC overdrive, proving clip_cnt works and
//      that the 0 in (4) is not a dead counter.
//
// clip_cnt = peq_stereo.dbg_peq_clip: the 4-bit SATURATING (not free-running)
// max across L/R.  Nonzero means "clipped at least once"; it stops counting
// at 15, so assertions here only test zero vs nonzero, never exact totals.
//
// Sample values are generated at the digital frequency 1 kHz / 44.1 kHz, so
// the absolute simulation clock rate is irrelevant to the response.
//
// P3-2B: the datapath is 24-bit.  All amplitudes and expected peaks below are
// the original 16-bit values scaled by 2^8 (MSB-aligned into 24 bits); the
// filter response is scale-invariant, so the bands scale exactly.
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
    reg  signed [23:0] sample_in = 24'sd0;
    wire signed [23:0] sample_out;
    wire              sample_ch_out;
    wire [3:0]        clip_cnt;

    always #5 clk = ~clk;

    wire [479:0] dut_defs;
    peq_stereo dut (
        .coef_defaults(dut_defs),
        .coef_active(dut_defs), .coef_clr(1'b0), .bank(1'b0),
        .clk(clk),
        .reset_n(reset_n),
        .sample_valid(sample_valid),
        .sample_ch(sample_ch),
        .sample_in(sample_in),
        .sample_out(sample_out),
        .sample_ch_out(sample_ch_out),
        .dbg_peq_clip(clip_cnt)
    );

    // Second instance with the canonical un-scaled +3 dB numerator.  It exists
    // only to prove the clip counter still counts: full-scale DC overdrive
    // saturates it (2 transient clips), while the scaled board instance cannot.
    wire [3:0]  nom_clip_cnt;
    wire [479:0] nom_defs;

    peq_stereo #(
        .B0(24'sh008188), .B1(24'shFF09F1), .B2(24'sh00770B),
        .A1(24'shFF09F1), .A2(24'sh007893)
    ) dut_nominal (
        .coef_defaults(nom_defs),
        .coef_active(nom_defs), .coef_clr(1'b0), .bank(1'b0),
        .clk(clk),
        .reset_n(reset_n),
        .sample_valid(sample_valid),
        .sample_ch(sample_ch),
        .sample_in(sample_in),
        .sample_out(),
        .sample_ch_out(),
        .dbg_peq_clip(nom_clip_cnt)
    );

    integer errors = 0;

    // Apply one interleaved word.  Drive on negedge to avoid a race with the
    // DUT posedge; sample_out is updated by the enabled filter and selected by
    // the wrapper mux when this task returns.  `ch` is the real per-word
    // channel tag (0=left, 1=right).
    task automatic push(input signed [23:0] x, input ch);
        begin
            @(negedge clk);
            sample_in    = x;
            sample_ch    = ch;
            sample_valid = 1'b1;
            @(posedge clk);
            @(negedge clk);
            sample_valid = 1'b0;
            // peq_engine registers sample_out/sample_ch_out at the END of its
            // ~14-cycle update (inside the same subframe slot); wait it out so
            // the registered result is stable when this task returns.
            repeat (16) @(posedge clk);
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
                        output signed [23:0] x);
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
        reg signed [23:0] x;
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

        // ---- 1. 1 kHz, one channel: in the EQ band, other channel silent --
        // amp 8192<<8 = 2097152; peaks: 16-bit band x 256.
        measure(1000, 2097152, 0, p0, p1);
        check_peak("1k band",    p0, 1867264, 1982976);
        if (p1 > 256) begin
            $display("ERROR 1k isolation: silent channel peak %0d, expected 0", p1);
            errors = errors + 1;
        end else begin
            $display("ok    1k isolation: silent channel peak %0d", p1);
        end

        // ---- 2. 2 kHz must be in the flat band, not the 1 kHz peak -------
        measure(2000, 2097152, 0, p0, p1);
        check_peak("2k band", p0, 1368320, 1452800);
        if (p1 > 256) begin
            $display("ERROR 2k isolation: silent channel peak %0d, expected 0", p1);
            errors = errors + 1;
        end

        // ---- 3. same tone on both channels: equal independent states -----
        measure(1000, 2097152, 1, p0, p1);
        check_peak("both 1k ch0", p0, 1867264, 1982976);
        check_peak("both 1k ch1", p1, 1867264, 1982976);
        if ((p0 - p1 > 2048) || (p1 - p0 > 2048)) begin
            $display("ERROR both 1k: channel mismatch %0d vs %0d", p0, p1);
            errors = errors + 1;
        end

        // ---- 4. headroom: full-scale tone must not saturate --------------
        // The board coefficients guarantee |y| <= 0.9924 * full scale for any
        // input, so even a full-scale 1 kHz tone (the worst realistic case;
        // the un-scaled filter reaches 1.41x here) must leave clip_cnt at 0.
        measure(1000, 8388607, 1, p0, p1);
        if (clip_cnt != 0) begin
            $display("ERROR headroom: full-scale 1 kHz clipped %0d times", clip_cnt);
            errors = errors + 1;
        end else begin
            $display("ok    headroom: full-scale 1 kHz clip_cnt=0");
        end

        // ---- 5. clip counter self-check ----------------------------------
        // do_reset clears both counters.  DC full-scale overdrive saturates
        // only the canonical un-scaled instance (2 transient clips); the
        // scaled board instance must stay at 0.  This proves the 0 above is a
        // working counter reading zero, not a dead counter.
        do_reset;
        repeat (200) push(24'sd8388607, 1'b0);
        if (nom_clip_cnt == 0) begin
            $display("ERROR nominal instance did not clip on DC overdrive");
            errors = errors + 1;
        end else if (clip_cnt != 0) begin
            $display("ERROR headroom-scaled instance clipped on DC overdrive: %0d", clip_cnt);
            errors = errors + 1;
        end else begin
            $display("ok    clip counter: nominal=%0d scaled=0", nom_clip_cnt);
        end

        if (errors == 0)
            $display("RESULT: PASS peq_stereo (per-channel rate/isolation)");
        else begin
            $display("RESULT: FAIL peq_stereo errors=%0d", errors);
            $fatal(1, "tb_peq_stereo failed");
        end
        $finish;
    end
endmodule
