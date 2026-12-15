`default_nettype none
// Async FIFO for independent-clock audio buffering.
// Board configuration: WIDTH=17, ADDR_W=11 (2048 audio words).
// Single synchronous read port so ECP5 DP16KD can be inferred.
`timescale 1ns / 1ps

module fifo_async #(
    parameter WIDTH  = 16,
    parameter ADDR_W = 10
)(
    input  wire              wclk,
    input  wire              wrst_n,
    input  wire              wr_en,
    input  wire [WIDTH-1:0]  wr_data,
    output wire              full,

    input  wire              rclk,
    input  wire              rrst_n,
    input  wire              rd_en,
    output reg  [WIDTH-1:0]  rd_data,
    output wire              rd_valid,
    output wire              empty,
    output reg  [ADDR_W:0]   rd_level   // occupancy in read domain (words)
);

    localparam DEPTH = (1 << ADDR_W);

    reg [WIDTH-1:0] mem [0:DEPTH-1];

    reg [ADDR_W:0] wr_ptr_bin;
    reg [ADDR_W:0] wr_ptr_gray;
    reg [ADDR_W:0] rd_ptr_bin;
    reg [ADDR_W:0] rd_ptr_gray;

    reg [ADDR_W:0] wr_ptr_gray_meta;
    reg [ADDR_W:0] wr_ptr_gray_sync;
    reg [ADDR_W:0] rd_ptr_gray_meta;
    reg [ADDR_W:0] rd_ptr_gray_sync;

    wire [ADDR_W:0] wr_ptr_bin_next  = wr_ptr_bin + 1'b1;
    wire [ADDR_W:0] rd_ptr_bin_next  = rd_ptr_bin + 1'b1;
    wire [ADDR_W:0] wr_ptr_gray_next = (wr_ptr_bin_next >> 1) ^ wr_ptr_bin_next;
    wire [ADDR_W:0] rd_ptr_gray_next = (rd_ptr_bin_next >> 1) ^ rd_ptr_bin_next;

    assign full = (wr_ptr_gray == {~rd_ptr_gray_sync[ADDR_W:ADDR_W-1],
                                   rd_ptr_gray_sync[ADDR_W-2:0]});
    assign empty = (rd_ptr_gray == wr_ptr_gray_sync);
    assign rd_valid = !empty;

    // synchronized write pointer in binary (read domain)
    reg [ADDR_W:0] wr_ptr_bin_sync;
    integer gi;
    always @* begin
        wr_ptr_bin_sync[ADDR_W] = wr_ptr_gray_sync[ADDR_W];
        for (gi = ADDR_W-1; gi >= 0; gi = gi - 1)
            wr_ptr_bin_sync[gi] = wr_ptr_bin_sync[gi+1] ^ wr_ptr_gray_sync[gi];
    end
// rd_level registered in read domain to avoid combinational glitches from
// wr_ptr_bin_sync synchronized from write domain.
always @(posedge rclk) begin
    rd_level <= wr_ptr_bin_sync - rd_ptr_bin;
end


    always @(posedge wclk) begin
        if (!wrst_n) begin
            wr_ptr_bin       <= {(ADDR_W+1){1'b0}};
            wr_ptr_gray      <= {(ADDR_W+1){1'b0}};
            rd_ptr_gray_meta <= {(ADDR_W+1){1'b0}};
            rd_ptr_gray_sync <= {(ADDR_W+1){1'b0}};
        end else begin
            rd_ptr_gray_meta <= rd_ptr_gray;
            rd_ptr_gray_sync <= rd_ptr_gray_meta;

            if (wr_en && !full) begin
                mem[wr_ptr_bin[ADDR_W-1:0]] <= wr_data;
                wr_ptr_bin  <= wr_ptr_bin_next;
                wr_ptr_gray <= wr_ptr_gray_next;
            end
        end
    end

    always @(posedge rclk) begin
        if (!rrst_n) begin
            rd_ptr_bin       <= {(ADDR_W+1){1'b0}};
            rd_ptr_gray      <= {(ADDR_W+1){1'b0}};
            rd_data          <= {WIDTH{1'b0}};
            wr_ptr_gray_meta <= {(ADDR_W+1){1'b0}};
            wr_ptr_gray_sync <= {(ADDR_W+1){1'b0}};
        end else begin
            wr_ptr_gray_meta <= wr_ptr_gray;
            wr_ptr_gray_sync <= wr_ptr_gray_meta;

            if (rd_en && !empty) begin
                rd_data     <= mem[rd_ptr_bin[ADDR_W-1:0]];
                rd_ptr_bin  <= rd_ptr_bin_next;
                rd_ptr_gray <= rd_ptr_gray_next;
            end
        end
    end

endmodule
