`default_nettype none
// Minimal I2S receiver in independent BCLK domain.
// Outputs one AUDIO_WIDTH-bit sample per channel slot for async FIFO.
//
// IMPORTANT: this module is clocked directly by posedge bclk; it is the
// capture stage used by the board path before the asynchronous FIFO.
// LRCK changes on negedge bclk, so at the posedge where lr_edge is seen:
//   I2S_DELAY=1 -> the present data bit is the DUMMY bit (discard it here)
//   I2S_DELAY=0 -> the present data bit is the MSB (capture it here)
// Therefore no extra skip_first state is needed; chan_bit starts at 0 for
// I2S_DELAY=1 and at 1 for I2S_DELAY=0.
`timescale 1ns / 1ps

module i2s_rx #(
    parameter AUDIO_WIDTH = 16,
    parameter I2S_DELAY   = 1
)(
    input  wire                  bclk,
    input  wire                  wrst_n,
    input  wire                  lrck,
    input  wire                  i2s_data,
    output reg                   wr_en,
    output reg [AUDIO_WIDTH-1:0] wr_data,
    output reg                   wr_channel
);

    reg prev_lrck;
    reg [4:0] chan_bit;
    reg [AUDIO_WIDTH-1:0] sample;

    wire lr_edge = lrck ^ prev_lrck;
    wire [AUDIO_WIDTH-1:0] sample_next =
        (chan_bit < AUDIO_WIDTH) ? {sample[AUDIO_WIDTH-2:0], i2s_data} : sample;

    always @(posedge bclk) begin
        if (!wrst_n) begin
            prev_lrck  <= 1'b0;
            chan_bit   <= 5'd0;
            sample     <= {AUDIO_WIDTH{1'b0}};
            wr_en      <= 1'b0;
            wr_data    <= {AUDIO_WIDTH{1'b0}};
            wr_channel <= 1'b0;
        end else begin
            prev_lrck <= lrck;
            wr_en     <= 1'b0;

            if (lr_edge) begin
                // The bit present at this edge is dummy for standard I2S.
                chan_bit <= (I2S_DELAY == 0) ? 5'd1 : 5'd0;
                sample   <= (I2S_DELAY == 0) ?
                            {{AUDIO_WIDTH-1{1'b0}}, i2s_data} :
                            {AUDIO_WIDTH{1'b0}};
            end else begin
                if (chan_bit < AUDIO_WIDTH)
                    sample <= sample_next;

                if (chan_bit == AUDIO_WIDTH - 1) begin
                    wr_en      <= 1'b1;
                    wr_data    <= sample_next;
                    wr_channel <= lrck;
                end

                if (chan_bit == 5'd31)
                    chan_bit <= 5'd0;
                else
                    chan_bit <= chan_bit + 5'd1;
            end
        end
    end

endmodule
