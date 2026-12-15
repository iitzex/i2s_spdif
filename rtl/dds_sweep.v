`default_nettype none
`timescale 1ns / 1ps

// Auto-sweeping test-tone DDS + per-frequency peak detector (measurement
// instrument, P3-3 / sound-quality task #8).
//
// Replaces the I2S sample stream at the PEQ input in MEASURE builds: a sine
// tone sweeps through 64 log-spaced frequencies (100 Hz .. 12 kHz), holding
// each for STEP_SAMPLES words, while a peak detector records max |sample_out|
// per frequency.  The host polls the freq_idx + peak JTAG channels and
// reconstructs the real frequency response of the whole digital chain
// (PEQ -> 24->16 truncation), no scope and no source-machine cooperation
// needed (only MCLK must be present for core_clk).
//
//   sample rate  : one phase advance per sample_valid (i.e. per FIFO word,
//                  2*Fs interleaved L/R -- both channels get the same tone)
//   amplitude    : LUT (16-bit) << AMP_SHIFT = +-2^21 (~-12 dBFS in 24-bit);
//                  leaves 9.5 dB to PEQ full scale -- no saturation possible
//   freq table   : per-bank (44.1/48 kHz) 64-entry frequency-word tables;
//                  word = round(f_Hz * 2^32 / Fs)
//   peak window  : STEP_SAMPLES per frequency; the first SETTLE_SAMPLES are
//                  ignored (biquad transient at the step boundary)
//
// Outputs are core_clk-domain registers (change once per freq step) -- safe
// to snapshot-CDC for JTAG.
module dds_sweep #(
    parameter integer STEP_SAMPLES = 1024,  // words per frequency
    parameter integer SETTLE_SAMPLES = 256  // ignored at each step start
)(
    input  wire        clk,
    input  wire        reset_n,
    input  wire        sample_valid,   // one pulse per FIFO word (2*Fs)
    input  wire        bank,           // 0 = 44.1 kHz table, 1 = 48 kHz table
    output reg  signed [23:0] sample_out,  // test tone, MSB-aligned 24-bit
    output reg  [5:0]  done_idx,       // frequency index of the window just ended
    output reg         window_tick     // one-cycle pulse at each step boundary
);

    // ---- 1024x16 sine LUT (full period, hex generated offline) ------------
    reg signed [15:0] lut [0:1023];
    initial $readmemh("rtl/dds_lut_1024x16.hex", lut);

    // ---- per-bank frequency tables ----------------------------------------
    // word = round(f_Hz * 2^32 / Fs), f log-spaced 100 Hz .. 12 kHz (64 pts)
    reg [31:0] freq_44k [0:63];
    reg [31:0] freq_48k [0:63];
    initial begin
        $readmemh("rtl/dds_freq_44k.hex", freq_44k);
        $readmemh("rtl/dds_freq_48k.hex", freq_48k);
    end

    // ---- phase accumulator + waveform lookup ------------------------------
    reg [31:0] phase = 32'd0;
    wire [9:0] lut_addr = phase[31:22];

    // ---- step control ------------------------------------------------------
    // Peak detection lives OUTSIDE this module (on the PEQ output, driven by
    // the caller using window_tick); measuring the DDS's own output would
    // just report the constant input amplitude.
    reg [5:0]  sweep_idx;   // frequency currently being swept
    reg [10:0] step_cnt;

    wire [31:0] freq_word = bank ? freq_48k[sweep_idx] : freq_44k[sweep_idx];

    wire step_done = (step_cnt == STEP_SAMPLES - 1);

    always @(posedge clk) begin
        if (!reset_n) begin
            phase      <= 32'd0;
            sweep_idx  <= 6'd0;
            done_idx   <= 6'd0;
            step_cnt   <= 11'd0;
            window_tick <= 1'b0;
            sample_out <= 24'sd0;
        end else begin
            window_tick <= 1'b0;
            if (sample_valid) begin
                // waveform for THIS sample (phase advanced after use).
                // NOTE: {lut, 6'b0} concatenation is NOT lut*64 for negative
                // LUT values (the 16-bit sign bit lands on bit 23, quadrupling
                // the negative half-wave); the arithmetic shift is correct.
                sample_out <= lut[lut_addr] <<< 6;
                phase      <= phase + freq_word;

                step_cnt <= step_cnt + 11'd1;
                if (step_done) begin
                    done_idx    <= sweep_idx;
                    window_tick <= 1'b1;
                    step_cnt    <= 11'd0;
                    sweep_idx   <= (sweep_idx == 6'd63) ? 6'd0 : sweep_idx + 6'd1;
                end
            end
        end
    end

endmodule

`default_nettype wire
