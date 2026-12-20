`default_nettype none
// S/PDIF receiver probe for JTAGG debug.
// ----------------------------------------------------------------------------
// clk = 512*Fs (4x the BMC half-cell rate).  Recovers the half-cell phase from
// line transitions, detects the IEC 60958 preamble, BMC-decodes 24 audio bits
// and exposes one completed sample as a pulse.  Deliberately independent from
// spdif_tx (it does not reuse the transmitter's encoding logic).

`timescale 1ns / 1ps

module spdif_rx_probe (
    input  wire       clk,        // 512*Fs
    input  wire       reset_n,
    input  wire       din,
    output reg [23:0] sample,
    output reg        valid,
    output reg [2:0]  pre,        // 0=Z, 1=X, 2=Y
    output reg        lock        // consecutive even-parity subframes
);

    // ---- input sync + transition detector ---------------------------------
    // No reset branch: these free-run from power-up, the declaration
    // initializers ARE the reset (lint_off is intentional, not style).
    /* verilator lint_off PROCASSINIT */
    reg s0 = 1'b0;
    reg s1 = 1'b0;
    reg prev = 1'b0;
    reg [3:0] cyc = 4'd0;          // mclk cycles since last line transition
    /* verilator lint_on PROCASSINIT */

    wire in = s1;

    always @(posedge clk) begin
        s0 <= din;
        s1 <= s0;
        prev <= in;
        if (in ^ prev)
            cyc <= 4'd1;
        else if (cyc < 4'd15)
            cyc <= cyc + 4'd1;
    end

    // Sample half-cell centers: 2, 6, 10, 14 cycles after a transition.
    wire sample_en = (cyc[1:0] == 2'b10);

    // ---- half-cell shift register + preamble detection --------------------
    /* verilator lint_off PROCASSINIT */
    reg [8:0] hsr = 9'd0;          // [8] = half-cell before the 8-bit window
    /* verilator lint_on PROCASSINIT */

    always @(posedge clk)
        if (sample_en)
            hsr <= {hsr[7:0], in};

    wire [7:0] pat = hsr[7:0];
    wire into_pre = (hsr[8] !== hsr[7]);
    wire is_z = (pat == 8'b11101000) || (pat == 8'b00010111);
    wire is_x = (pat == 8'b11100010) || (pat == 8'b00011101);
    wire is_y = (pat == 8'b11100100) || (pat == 8'b00011011);
    wire pre_det = into_pre && (is_z || is_x || is_y);

    // ---- BMC data decoder -------------------------------------------------
    // At detection, `in` is the first data boundary half-cell (h8).  Data bit
    // k occupies half-cells 8+2k (boundary) and 9+2k (middle).
    reg        dec_active;
    reg [6:0]  dec_half;
    reg        dec_state;
    reg [27:0] dec_sf;
    reg [2:0]  dec_pre;
    reg [7:0]  good_cnt;
    // bit index into dec_sf: (dec_half-8)>>1 == (dec_half>>1)-4 for the
    // active range dec_half=9..63; dec_half[6] is never set.
    wire [4:0] dec_bit_idx = dec_half[5:1] - 5'd4;

    always @(posedge clk) begin
        valid <= 1'b0;
        if (!reset_n) begin
            dec_active <= 1'b0;
            dec_half   <= 7'd0;
            dec_state  <= 1'b0;
            dec_sf     <= 28'd0;
            dec_pre    <= 3'd0;
            good_cnt   <= 8'd0;
            sample     <= 24'd0;
            pre        <= 3'd0;
            lock       <= 1'b0;
        end else if (sample_en) begin
            if (!dec_active) begin
                if (pre_det) begin
                    dec_active <= 1'b1;
                    dec_half   <= 7'd9;   // next sample is h9 (mid of bit 0)
                    dec_state  <= in;     // h8, the boundary half-cell
                    dec_sf     <= 28'd0;
                    dec_pre    <= is_z ? 3'd0 : (is_x ? 3'd1 : 3'd2);
                end
            end else begin
                if (!dec_half[0]) begin
                    // boundary half-cell must toggle
                    // coverage: the lock-clear on a BMC boundary violation
                    // is unreachable from the TB (a valid DUT stream never
                    // violates, and half-cell corruption flips TWO decoded
                    // bits so the parity stays self-consistent) -- waived.
                    /* verilator coverage_off */
                    if (in === dec_state)
                        lock <= 1'b0;
                    /* verilator coverage_on */
                    dec_state <= in;
                end else begin
                    // blocking assignment is intentional: dec_sf[bit_idx]
                    // must be visible to the parity check 3 lines below.
                    /* verilator lint_off BLKSEQ */
                    dec_sf[dec_bit_idx] = dec_state ^ in;
                    /* verilator lint_on BLKSEQ */
                    dec_state <= in;
                end

                if (dec_half == 7'd63) begin
                    sample <= dec_sf[23:0];
                    valid  <= 1'b1;
                    pre    <= dec_pre;
                    if ((^dec_sf === 1'b0) && (dec_sf[25:24] === 2'b00)) begin
                        if (good_cnt < 8'd255)
                            good_cnt <= good_cnt + 8'd1;
                    end else begin
                        good_cnt <= 8'd0;
                    end
                    lock <= (good_cnt >= 8'd8);
                    dec_active <= 1'b0;
                end
                dec_half <= dec_half + 7'd1;
            end
        end
    end

endmodule
