// Test-only independent S/PDIF BMC decoder/checker.
//
// Recovers the preamble and the full 28-bit subframe (parity, C/U/V, audio,
// AUX) without reusing any DUT encoder logic. Shared by board-path
// integration/replay tests (1x half-cell sampling) and tb_spdif_crosscheck.v
// (4x oversampling with mid-cell sampling).
//
// OVERSAMPLE=0 : caller supplies a half-cell clock (negation of top clk) and
//                din is sampled directly at each posedge.
// OVERSAMPLE=1 : internal 4x edge-to-mid-cell recovery from a 4x clock.
//
// Error pulses are registered one caller-clock cycle and are meant to be
// counted by the instantiating testbench.
module bmc_check #(
    parameter OVERSAMPLE = 0
)(
    input  wire        clk,
    input  wire        reset_n,
    input  wire        din,
    output reg  [27:0] sf,
    output reg  [2:0]  pre,
    output reg         valid,
    output reg         pre_start,
    output reg  [6:0]  half,
    output reg         err_first_data,
    output reg         err_boundary,
    output reg         err_parity,
    output reg         err_vu
);
    // ---- 4x oversampling path (used only when OVERSAMPLE=1) -----------------
    reg s0 = 1'b0, s1 = 1'b0, prev = 1'b0;
    reg [3:0] cyc = 4'd0;
    always @(posedge clk) begin
        s0 <= din;
        s1 <= s0;
        prev <= s1;
        if (s1 ^ prev) cyc <= 4'd1;
        else if (cyc < 4'd15) cyc <= cyc + 4'd1;
    end
    wire sample_en = (OVERSAMPLE != 0) ? (cyc[1:0] == 2'b10) : 1'b1;
    wire sampled   = (OVERSAMPLE != 0) ? s1 : din;

    // ---- preamble detection ------------------------------------------------
    reg [8:0] hsr = 9'd0;
    always @(posedge clk)
        if (sample_en) hsr <= {hsr[7:0], sampled};

    wire [7:0] pat = hsr[7:0];
    wire into_pre = (hsr[8] !== hsr[7]);
    wire is_z = (pat == 8'b11101000) || (pat == 8'b00010111);
    wire is_x = (pat == 8'b11100010) || (pat == 8'b00011101);
    wire is_y = (pat == 8'b11100100) || (pat == 8'b00011011);
    wire pre_det = into_pre && (is_z || is_x || is_y);

    // ---- subframe recovery -------------------------------------------------
    reg dec_active = 1'b0;
    reg dec_state  = 1'b0;
    reg [6:0]  dec_half = 7'd0;
    reg [27:0] dec_sf   = 28'd0;
    reg [2:0]  dec_pre  = 3'd0;
    integer bit_idx;

    always @(posedge clk) begin
        valid          <= 1'b0;
        pre_start      <= 1'b0;
        err_first_data <= 1'b0;
        err_boundary   <= 1'b0;
        err_parity     <= 1'b0;
        err_vu         <= 1'b0;

        if (!reset_n) begin
            dec_active <= 1'b0;
            dec_state  <= 1'b0;
            dec_half   <= 7'd0;
            dec_sf     <= 28'd0;
            dec_pre    <= 3'd0;
            hsr        <= 9'd0;
            sf         <= 28'd0;
            pre        <= 3'd0;
            half       <= 7'd0;
        end else if (sample_en) begin
            half <= dec_half;
            if (!dec_active) begin
                if (pre_det) begin
                    // The current sample is the first data half-cell; it must
                    // differ from the previous line state (BMC boundary rule).
                    if (sampled === dec_state)
                        err_first_data <= 1'b1;
                    pre_start <= 1'b1;
                    dec_pre   <= is_z ? 3'd0 : (is_x ? 3'd1 : 3'd2);
                    dec_state <= sampled;
                    dec_active <= 1'b1;
                    dec_half   <= 7'd9;
                    dec_sf     <= 28'd0;
                end
            end else begin
                if (!dec_half[0]) begin
                    if (sampled === dec_state)
                        err_boundary <= 1'b1;
                    dec_state <= sampled;
                end else begin
                    bit_idx = (dec_half - 7'd8) >> 1;
                    dec_sf[bit_idx] = dec_state ^ sampled;  // blocking: visible
                    dec_state <= sampled;                   // to parity check below
                end
                if (dec_half == 7'd63) begin
                    if (^dec_sf !== 1'b0) err_parity <= 1'b1;
                    if (dec_sf[25:24] !== 2'b00) err_vu <= 1'b1;
                    sf    <= dec_sf;
                    pre   <= dec_pre;
                    valid <= 1'b1;
                    dec_active <= 1'b0;
                end
                dec_half <= dec_half + 7'd1;
            end
        end
    end
endmodule
