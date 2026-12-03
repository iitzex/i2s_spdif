`default_nettype none
`timescale 1ns / 1ps

// Atomic multi-bit CDC snapshot (source-capture + toggle handshake).
//
// In the SOURCE clock domain, capture din into `snap` only when it changes,
// then toggle a flag.  In the DEST clock domain, 2-FF synchronize the toggle
// and, on a change, copy the already-stable `snap`.  Because `snap` is written
// before `toggle` and held stable across the toggle sync, multi-bit `dout`
// never tears, unlike independent per-bit sync_2ff on a live bus.
//
// Monotonic telemetry (e.g. saturating counters) is safe; for a value that
// could be mid-update in source, still read dout twice and compare.
module cdc_snapshot #(
    parameter integer WIDTH = 1
)(
    input  wire             src_clk,
    input  wire             src_rst_n,
    input  wire [WIDTH-1:0] din,
    input  wire             dst_clk,
    input  wire             dst_rst_n,
    output reg  [WIDTH-1:0] dout
);

    reg [WIDTH-1:0] snap   = {WIDTH{1'b0}};
    reg             toggle = 1'b0;

    always @(posedge src_clk) begin
        if (!src_rst_n) begin
            snap   <= {WIDTH{1'b0}};
            toggle <= 1'b0;
        end else if (din != snap) begin
            snap   <= din;
            toggle <= ~toggle;
        end
    end

    reg toggle_meta = 1'b0;
    reg toggle_sync = 1'b0;
    reg toggle_d    = 1'b0;

    always @(posedge dst_clk) begin
        if (!dst_rst_n) begin
            toggle_meta <= 1'b0;
            toggle_sync <= 1'b0;
            toggle_d    <= 1'b0;
            dout        <= {WIDTH{1'b0}};
        end else begin
            toggle_meta <= toggle;
            toggle_sync <= toggle_meta;
            toggle_d    <= toggle_sync;
            if (toggle_sync != toggle_d)
                dout <= snap;
        end
    end

endmodule
`default_nettype wire
