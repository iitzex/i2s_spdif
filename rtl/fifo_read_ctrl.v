`default_nettype none
`timescale 1ns / 1ps

// Core-clock bootstrap gate and underrun counter for the async FIFO read side.
//
// ready holds spdif_tx off until the FIFO has been running for PREFILL_CYCLES,
// so the first handoff has data behind it.  COUNTER_STOP matches the original
// inline 16'd32767 stop value; both are parameters so the unit test can use a
// short window.
module fifo_read_ctrl #(
    parameter [15:0] PREFILL_CYCLES = 16'd22050,
    parameter [15:0] COUNTER_STOP   = 16'd32767
)(
    input  wire       clk,
    input  wire       reset_n,
    input  wire       rd_valid,
    input  wire       sample_pop,
    input  wire       empty,
    output wire       ready,
    output reg  [3:0] underrun_sat
);

    reg [15:0] prefill_cnt = 16'd0;

    always @(posedge clk) begin
        if (!reset_n)
            prefill_cnt <= 16'd0;
        else if (prefill_cnt != COUNTER_STOP)
            prefill_cnt <= prefill_cnt + 16'd1;
    end

    assign ready = rd_valid && (prefill_cnt >= PREFILL_CYCLES);

    always @(posedge clk) begin
        if (!reset_n)
            underrun_sat <= 4'd0;
        else if (sample_pop && empty && (underrun_sat != 4'd15))
            underrun_sat <= underrun_sat + 4'd1;
    end

endmodule
