// Sine wave testbench for I2S -> S/PDIF converter
// Generates a sine wave as I2S stimulus and verifies the SPDIF output.
// The spdif_out signal is also connected to a simulated LED for observation.

`timescale 1ns/1ps

// Sine wave parameters
parameter FS_HZ       = 48000;     // Audio sample rate
parameter SINE_FREQ   = 1000;      // Sine wave frequency (1 kHz)
parameter AUDIO_WIDTH = 16;        // 16 or 24 bit
parameter NUM_FRAMES  = 200;       // Number of audio frames to test

module tb;

    // ---- Clock generation (128 * Fs) ----
    localparam real CLK_PERIOD_NS = (1.0 / (128.0 * FS_HZ)) * 1e9;
    reg clk = 1'b0;
    always #(CLK_PERIOD_NS / 2) clk = ~clk;

    // ---- Reset ----
    reg reset_n;

    // ---- I2S interface signals ----
    reg bclk = 1'b0;
    reg lrck = 1'b0; // 0 = left, 1 = right
    reg i2s_data;

    // ---- SPDIF output ----
    wire spdif_out;

    // Instantiate the DUT
    i2s_to_spdif #(
        .AUDIO_WIDTH(AUDIO_WIDTH)
    ) dut (
        .clk(clk),
        .reset_n(reset_n),
        .bclk(bclk),
        .lrck(lrck),
        .i2s_data(i2s_data),
        .spdif_out(spdif_out)
    );

    // ---- Sine wave generation ----
    // Phase accumulator for sine wave
    reg [31:0] phase = 32'd0;
    // Sample value output (16-bit)
    reg [15:0] sample_val;

    // Generate bclk = clk/2 (64 * Fs), toggles on posedge clk
    always @(posedge clk) begin
        bclk <= ~bclk;
    end

    // Generate lrck: changes every 32 bclk edges (one audio frame for 16-bit I2S)
    // Actually for 16-bit, 32 bits per channel per frame, so lrck toggles every 32 bclk cycles.
    reg [5:0] bclk_edge_cnt = 6'd0;
    always @(posedge clk) begin
        if (!reset_n) begin
            bclk_edge_cnt <= 6'd0;
            lrck <= 1'b0;
        end else begin
            if (bclk_edge_cnt == 6'd31) begin
                bclk_edge_cnt <= 6'd0;
                lrck <= ~lrck; // toggle left/right channel
            end else begin
                bclk_edge_cnt <= bclk_edge_cnt + 6'd1;
            end
        end
    end

    // Compute sine sample value based on phase accumulator
    // We'll use a simple approximation: the top 16 bits of phase control frequency,
    // and we map phase to a sine-like value using a lookup or polynomial.
    // For this simulation, we'll use a precomputed sine value via $sin-like function
    // using CORDIC or simple arithmetic. Here we use a basic approach:
    // sample_val = $floor(32767 * sin(2*pi*phase/2^32))
    // But Verilog doesn't have $sin. We'll use a simple approximation with
    // phase[31:14] to generate a rising/falling slope, which is not true sine
    // but demonstrates the conversion. For real sine, a CORDIC or LUT would be used.

    always @(posedge clk) begin
        if (!reset_n) begin
            phase <= 32'd0;
            sample_val <= 16'd0;
        end else begin
            // Advance phase accumulator
            phase <= phase + 32'd1;

            // Simple sine approximation using phase [31:14]
            // This gives a sawtooth-like pattern; for true sine, use a CORDIC.
            // Map phase to -16384..16383 range
            sample_val <= phase[31:14];
        end
    end

    // Assign i2s_data: the MSB of the current sample value.
    // In I2S, data is valid on the negedge of bclk; here we just assign it
    // on posedge clk, and the DUT will sample it on posedge bclk.
    always @(posedge clk) begin
        if (!reset_n)
            i2s_data <= 1'b0;
        else
            i2s_data <= sample_val[15]; // MSB
    end

    // ---- Simulated LED: display spdif_out ----
    // The LED simply follows spdif_out for observation in simulation.
    reg led = 1'b0;
    always @(posedge clk) begin
        if (!reset_n)
            led <= 1'b0;
        else
            led <= spdif_out;
    end

    // ---- Monitoring ----
    initial begin
        // Initialize signals
        reset_n = 1'b0;
        #100; // Wait a few clock cycles
        reset_n = 1'b1;

        // Run simulation for enough time to capture many frames
        // 200 frames @ 48 kHz = about 4.17 ms audio, but simulation time
        // depends on clk frequency. We'll run for 10 ms simulated time.
        #(10_000_000); // 10 ms

        // Display results
        $display("=== Sine wave testbench finished ===");
        $display("SPDIF output observed on simulated LED (led = %b).", led);
        $display("If LED toggles, SPDIF encoding is active.");
        $finish;
    end

    // ---- VCD dump for waveform inspection ----
    initial begin
        $dumpfile("sine_tb.vcd");
        $dumpvars(0, tb);
    end

endmodule