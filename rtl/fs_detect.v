`default_nettype none
`timescale 1ns / 1ps

// Fs detector: classify the I2S source sample rate (44.1 kHz / 48 kHz) by
// timing LRCK periods against the board's independent 25 MHz oscillator
// (CLK25, pin P3).  The source clocks alone cannot reveal absolute Fs
// (MCLK = 512*Fs and BCLK = 64*Fs keep a constant ratio), so an independent
// timebase is required.
//
// Measurement: count CLK25 cycles between consecutive LRCK rising edges.
//   44.1 kHz: 25e6/44100 = 566.9  -> window 566 +- 11
//   48.0 kHz: 25e6/48000 = 520.8  -> window 521 +- 10
// Windows are +-2% (the classes are 8.5% apart, so a misread is impossible
// unless the 25 MHz reference is ~7% off).
//
// Hysteresis: the bank output only changes after CONSEC consecutive periods
// classified the same way; CONSEC consecutive unclassifiable periods clear
// `detected`.  On detection loss the bank HOLDS its last value (caller keeps
// using the last-known coefficient set -- no audible event on a marginal
// source).  Outputs are in the clk25 domain; the caller crosses them.
module fs_detect #(
    parameter integer CLK25_HZ = 25_000_000, // board reference oscillator
    parameter [3:0]   CONSEC   = 4'd8        // consistent periods to commit
)(
    input  wire        clk25,
    input  wire        reset_n,     // clk25 domain
    input  wire        lrck,
    output reg         bank,        // 0 = 44.1 kHz, 1 = 48 kHz
    output reg         detected,    // 1 = Fs classification locked
    output reg  [19:0] fs_raw       // last LRCK period in CLK25 cycles (JTAG)
);
    // Rounded windows: round(CLK25_HZ/Fs) +- 2%.  Integer (32-bit) arithmetic;
    // `count` is 32-bit so every comparison is width-matched.
    localparam integer C441 = (CLK25_HZ + 22050) / 44100;
    localparam integer C480 = (CLK25_HZ + 24000) / 48000;
    localparam integer T441 = C441 / 50;
    localparam integer T480 = C480 / 50;

    reg [31:0] count;
    reg        lrck_d0, lrck_d1;
    reg [3:0]  good441, good480, bad;

    wire lrck_rise = lrck_d0 & ~lrck_d1;
    wire is441 = (count >= C441 - T441) && (count <= C441 + T441);
    wire is480 = (count >= C480 - T480) && (count <= C480 + T480);
    wire classified = is441 | is480;

    // saturating 4-bit counters
    wire [3:0] inc441 = good441[3] ? good441 : good441 + 4'd1;
    wire [3:0] inc480 = good480[3] ? good480 : good480 + 4'd1;
    wire [3:0] incbad = bad[3]     ? bad     : bad     + 4'd1;

    always @(posedge clk25) begin
        if (!reset_n) begin
            lrck_d0  <= 1'b0;
            lrck_d1  <= 1'b0;
            count    <= 32'd0;
            good441  <= 4'd0;
            good480  <= 4'd0;
            bad      <= 4'd0;
            bank     <= 1'b0;
            detected <= 1'b0;
            fs_raw   <= 20'd0;
        end else begin
            lrck_d0 <= lrck;
            lrck_d1 <= lrck_d0;
            count   <= count + 32'd1;

            if (lrck_rise) begin
                fs_raw <= count[19:0];
                count  <= 32'd0;

                // per-class consistency counters; the other class decays
                good441 <= is441 ? inc441 : 4'd0;
                good480 <= is480 ? inc480 : 4'd0;
                bad     <= classified ? 4'd0 : incbad;

                if (good441 == CONSEC - 4'd1 && is441) begin
                    bank     <= 1'b0;
                    detected <= 1'b1;
                end else if (good480 == CONSEC - 4'd1 && is480) begin
                    bank     <= 1'b1;
                    detected <= 1'b1;
                end else if (bad == CONSEC - 4'd1 && !classified) begin
                    detected <= 1'b0;   // bank HOLDS its last value
                end
            end
        end
    end

endmodule

`default_nettype wire
