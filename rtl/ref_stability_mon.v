`default_nettype none
// Source-clock frequency / short-term stability monitor for Colorlight i5.
// ---------------------------------------------------------------------------
// Purpose: use the board's independent 25 MHz oscillator (CLK25, pin P3) as a
// reference to measure the source MCLK (22.5792 MHz = 512*44.1k).  It answers
// "what is MCLK's real frequency, and is it stable/wandering?" -- it is NOT a
// jitter meter (see limitation below).
//
// Method:
//   * dut_cnt is a free-running counter in the DUT (MCLK) domain.  Counting in
//     the DUT domain (not by oversampling with the reference) makes the edge
//     count exact instead of dropping edges.
//   * cdc_snapshot carries the counter into the reference (CLK25) domain
//     without multi-bit tearing.  This requires ref_clk to be FASTER than
//     dut_clk so the destination never misses a source update; the board has
//     CLK25 = 25 MHz > MCLK ~= 22.58 MHz, which satisfies that.  (At 48 kHz,
//     MCLK = 24.576 MHz, still < 25 MHz.)
//   * A gate of 2^GATE_LOG2 reference cycles (~0.671 s at GATE_LOG2=24)
//     bounds one measurement window.  At each gate boundary the counter is
//     latched and the delta from the previous boundary is the number of DUT
//     edges per gate.  delta spread across gates reveals drift / dropouts.
//
// Readout:
//   dut_stat    = {8'hF5, dut_edges[23:0]}   edges in the last complete gate
//   spread_stat = {8'hF6, gate_count[7:0], spread[15:0]}
//                 gate_count: compared gates (saturating)
//                 spread: max(delta)-min(delta) over gates (saturating)
//
// Host converts: MCLK_hz = 25e6 * dut_edges / 2^GATE_LOG2 (assuming CLK25 is
// exactly 25.000000 MHz; its own ppm error offsets the absolute result).
// spread/edges * 1e6 gives the observed per-gate freq variation in ppm.
//
// LIMITATION: a counter cannot see jitter finer than one DUT period (~44.6 ns
// here).  Audio-band jitter (100 ps-10 ns) is invisible to this block by
// construction and needs a TDC (delay-line time interpolator).  This block
// detects wrong rate, frequency drift, dropouts and gross slips only.
// ---------------------------------------------------------------------------
`default_nettype none
`timescale 1ns / 1ps

module ref_stability_mon #(
    parameter integer GATE_LOG2 = 24,   // gate = 2^GATE_LOG2 ref cycles
    parameter integer DUT_CNT_W = 24    // DUT edges per gate must fit here
) (
    input  wire ref_clk,      // independent reference (CLK25, 25 MHz)
    input  wire ref_rst_n,    // ref-domain POR
    input  wire dut_clk,      // clock under test (MCLK)
    input  wire dut_rst_n,    // dut-domain POR
    output wire [31:0] dut_stat,
    output wire [31:0] spread_stat
);

    localparam integer GATE_MAX = (1 << GATE_LOG2);

    // ---- DUT-domain free-running edge counter ----------------------------
    reg [DUT_CNT_W-1:0] dut_cnt = {DUT_CNT_W{1'b0}};
    always @(posedge dut_clk)
        dut_cnt <= dut_cnt + 1'b1;

    wire [DUT_CNT_W-1:0] dut_snap;
    cdc_snapshot #(.WIDTH(DUT_CNT_W)) u_dut_snap (
        .src_clk(dut_clk), .src_rst_n(dut_rst_n), .din(dut_cnt),
        .dst_clk(ref_clk), .dst_rst_n(ref_rst_n), .dout(dut_snap)
    );

    // ---- reference-domain gate + per-gate statistics ----------------------
    reg [GATE_LOG2-1:0] gate_cnt;
    reg [DUT_CNT_W-1:0] prev_snap;
    reg [DUT_CNT_W-1:0] dut_edges;
    reg [DUT_CNT_W-1:0] delta_min;
    reg [DUT_CNT_W-1:0] delta_max;
    reg                 have_base;
    reg                 have_stats;
    reg [7:0]           gate_count;

    wire [DUT_CNT_W-1:0] delta       = dut_snap - prev_snap;
    wire [DUT_CNT_W-1:0] spread_full = delta_max - delta_min;
    wire [15:0]          spread      = (spread_full > 16'hFFFF)
                                     ? 16'hFFFF : spread_full[15:0];

    always @(posedge ref_clk or negedge ref_rst_n) begin
        if (!ref_rst_n) begin
            gate_cnt   <= {GATE_LOG2{1'b0}};
            prev_snap  <= {DUT_CNT_W{1'b0}};
            dut_edges  <= {DUT_CNT_W{1'b0}};
            delta_min  <= {DUT_CNT_W{1'b0}};
            delta_max  <= {DUT_CNT_W{1'b0}};
            have_base  <= 1'b0;
            have_stats <= 1'b0;
            gate_count <= 8'd0;
        end else if (gate_cnt == GATE_MAX - 1) begin
            gate_cnt <= {GATE_LOG2{1'b0}};
            if (!have_base) begin
                // First complete gate only establishes the baseline.
                prev_snap <= dut_snap;
                have_base <= 1'b1;
            end else begin
                prev_snap <= dut_snap;
                dut_edges <= delta;
                if (!have_stats) begin
                    delta_min  <= delta;
                    delta_max  <= delta;
                    have_stats <= 1'b1;
                end else begin
                    if (delta < delta_min) delta_min <= delta;
                    if (delta > delta_max) delta_max <= delta;
                end
                if (gate_count != 8'hFF)
                    gate_count <= gate_count + 8'd1;
            end
        end else begin
            gate_cnt <= gate_cnt + 1'b1;
        end
    end

    assign dut_stat    = {8'hF5, dut_edges};
    assign spread_stat = {8'hF6, gate_count, spread};

endmodule
`default_nettype wire
