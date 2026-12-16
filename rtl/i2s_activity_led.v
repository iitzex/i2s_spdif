`default_nettype none
// Audio-level indicator for the Colorlight i5 active-low user LED.
// The stable sample bus and event toggle cross from BCLK to core_clk; samples
// arrive much slower than core_clk, so the two-stage data sync settles first.
`timescale 1ns / 1ps

module i2s_activity_led #(
    parameter integer DECAY_BITS = 14
) (
    input  wire        core_clk,
    input  wire        reset_n,
    input  wire        sample_clk,
    input  wire        sample_reset_n,
    input  wire        sample_valid,
    input  wire [15:0] sample,
    output wire        led_n
);

    localparam [DECAY_BITS-1:0] DECAY_MAX = {DECAY_BITS{1'b1}};
    localparam [7:0] ACTIVITY_FLOOR = 8'd4;

    reg [15:0] sample_hold;
    reg        sample_toggle;

    always @(posedge sample_clk) begin
        if (!sample_reset_n) begin
            sample_hold   <= 16'd0;
            sample_toggle <= 1'b0;
        end else if (sample_valid) begin
            sample_hold   <= sample;
            sample_toggle <= ~sample_toggle;
        end
    end

    reg        toggle_meta;
    reg        toggle_sync;
    reg        toggle_seen;
    reg [15:0] sample_meta;
    reg [15:0] sample_sync;
    reg [7:0]  pwm_count;
    reg [7:0]  led_level;
    reg [DECAY_BITS-1:0] decay_count;

    wire [8:0] scaled_level = sample_sync[15] ?
        ((~sample_sync[15:7]) + {8'd0, (sample_sync[6:0] == 7'd0)}) :
        sample_sync[15:7];
    wire [7:0] amplitude_level =
        (scaled_level > 9'd255) ? 8'hff : scaled_level[7:0];
    wire [15:0] amplitude_square =
        {8'd0, amplitude_level} * {8'd0, amplitude_level};
    wire [8:0] curve_level =
        {1'b0, ACTIVITY_FLOOR} +
        {1'b0, amplitude_square[15:8]} +
        {8'd0, (|amplitude_square[7:0])};
    wire [7:0] sample_level =
        (curve_level > 9'd255) ? 8'hff : curve_level[7:0];

    always @(posedge core_clk) begin
        if (!reset_n) begin
            toggle_meta <= 1'b0;
            toggle_sync <= 1'b0;
            toggle_seen <= 1'b0;
            sample_meta <= 16'd0;
            sample_sync <= 16'd0;
            pwm_count   <= 8'd0;
            led_level   <= 8'd0;
            decay_count <= {DECAY_BITS{1'b0}};
        end else begin
            toggle_meta <= sample_toggle;
            toggle_sync <= toggle_meta;
            sample_meta <= sample_hold;
            sample_sync <= sample_meta;
            pwm_count   <= pwm_count + 8'd1;

            if (toggle_sync != toggle_seen) begin
                toggle_seen <= toggle_sync;
                if (sample_level > led_level) begin
                    led_level   <= sample_level;
                    decay_count <= {DECAY_BITS{1'b0}};
                end else if (decay_count == DECAY_MAX) begin
                    decay_count <= {DECAY_BITS{1'b0}};
                    if (led_level != 8'd0)
                        led_level <= led_level - 8'd1;
                end else begin
                    decay_count <= decay_count + 1'b1;
                end
            end else if (decay_count == DECAY_MAX) begin
                decay_count <= {DECAY_BITS{1'b0}};
                if (led_level != 8'd0)
                    led_level <= led_level - 8'd1;
            end else begin
                decay_count <= decay_count + 1'b1;
            end
        end
    end

    // LED D2 is active low; the LPF configures this as an open-drain output.
    assign led_n = ~(pwm_count < led_level);

endmodule
