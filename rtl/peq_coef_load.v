`default_nettype none
`timescale 1ns / 1ps

// Runtime PEQ coefficient loader: shifts a full coefficient image in over
// ER2 7-bit writes, then commits it atomically into the active register file
// that peq_engine reads.
//
// ER2 write protocol (indices reserved on top of the channel space; note
// 0x70-0x7F belong to the ILA control / auto-rotate and cannot be used):
//   0x6E: start a load -- the NEXT 69 ER2 writes are raw 7-bit data chunks
//         (count-based framing, so data chunks may equal any command value)
//   0x6F: commit -- active <= shift register, filter state KEPT
//   0x6D: commit -- active <= shift register, state clear requested
//   0x6C: abort a partial load
// The image is N_BITS wide (N_BANKS*N_BANDS*5*24 = 480 for 2x2), sent
// MSB-first in ceil(N_BITS/7) = 69 chunks; the first chunk carries
// (69*7 - N_BITS) = 3 zero pad bits.  The host must not start a new image
// until ~1 ms after a commit (the copy takes one core_clk; commit toggles
// are detected level-wise and simply re-copy the same image if they race).
//
// CDC: the shift register lives in the JTCK domain; the copy into `active`
// runs in the sample (core_clk) domain, gated on !engine_busy so a commit
// never lands in the middle of a band update, and retried (level compare
// against req_handled) until the engine is idle.  `clr_sticky` requests a
// state clear and is dropped at the first sample pop after the copy -- the
// engine consumes it at that same pop (pops are guaranteed to hit S_IDLE:
// a band update is 14 of 64 cycles).
//
// POR: active = `defaults` (the compiled-in coefficients), so with no JTAG
// traffic the behavior is identical to the constant-coefficient build.
// Commits are ignored until at least one 0x6E data write has been seen, so
// a stray commit cannot load the POR-zero shift register (which would mute).
module peq_coef_load #(
    parameter integer N_BITS = 480       // N_BANKS*N_BANDS*5*24
)(
    // JTCK domain (from ecp5_jtagg_debug via ecp5_jtagg_ila)
    input  wire                 jclk,
    input  wire                 er2_commit,     // pulse: an ER2 write committed
    input  wire [6:0]           er2_wdata,      // committed 7-bit payload
    // sample (core_clk) domain
    input  wire                 clk,
    input  wire                 reset_n,
    input  wire                 engine_busy,    // peq_engine mid-update
    input  wire                 sample_valid,   // pop pulse (drops clr_sticky)
    input  wire [N_BITS-1:0]    defaults,       // compiled-in coefficients
    output reg  [N_BITS-1:0]    active,         // coefficients the engine reads
    output reg                  clr_sticky,     // level: clear engine state at next pop
    output wire [31:0]          dbg             // TEMP debug: loader state
);

    localparam [6:0] IDX_START      = 7'h6E;
    localparam [6:0] IDX_ABORT      = 7'h6C;
    localparam [6:0] IDX_COMMIT     = 7'h6F;
    localparam [6:0] IDX_COMMIT_CLR = 7'h6D;
    localparam [6:0] N_CHUNKS       = 7'd69;   // ceil(N_BITS/7) for N_BITS=480

    // ---- JTCK domain: shift register + commit request ----------------------
    /* verilator lint_off PROCASSINIT */
    reg [N_BITS-1:0] sr         = {N_BITS{1'b0}};
    reg              in_load    = 1'b0;   // count-based data framing active
    reg [6:0]        cnt        = 7'd0;
    reg              armed      = 1'b0;   // full image shifted, ready to commit
    reg              req_toggle = 1'b0;
    reg              req_clr    = 1'b0;   // commit flavor: clear state
    /* verilator lint_on PROCASSINIT */

    /* verilator lint_off PROCASSINIT */
    reg [7:0] commit_cnt = 8'd0;   // TEMP debug: ER2 commits seen
    reg       commit_d  = 1'b0;    // for edge detection: JUPDATE is a LEVEL

    // JUPDATE is a LEVEL (high for the whole Update-DR state, which the fast
    // path's packet timing can stretch across two jclk edges) -- edge-detect
    // it so each ER2 write counts and shifts EXACTLY ONCE regardless of the
    // pulse width.  With the level fed straight in, every write shifted the
    // chunk TWICE: a zero-filled image survived by luck while real
    // coefficient images arrived bit-shifted into self-oscillation.
    wire commit_edge = er2_commit & ~commit_d;
    always @(posedge jclk) begin
        commit_d  <= er2_commit;
    end

    always @(posedge jclk) begin
        if (commit_edge) begin
            commit_cnt <= commit_cnt + 8'd1;
        end
    end

    always @(posedge jclk) begin
        if (commit_edge) begin
            if (er2_wdata == IDX_START) begin
                in_load <= 1'b1;
                armed   <= 1'b0;
                cnt     <= 7'd0;
            end else if (er2_wdata == IDX_ABORT) begin
                in_load <= 1'b0;
                armed   <= 1'b0;
            end else if (in_load) begin
                // count-based framing: every value is data here
                sr <= {sr[N_BITS-8:0], er2_wdata[6:0]};
                if (cnt == N_CHUNKS - 7'd1) begin
                    in_load <= 1'b0;
                    armed   <= 1'b1;
                end else begin
                    cnt <= cnt + 7'd1;
                end
            end else if (armed && er2_wdata == IDX_COMMIT) begin
                req_toggle <= ~req_toggle;
                req_clr    <= 1'b0;
            end else if (armed && er2_wdata == IDX_COMMIT_CLR) begin
                req_toggle <= ~req_toggle;
                req_clr    <= 1'b1;
            end
        end
    end

    // ---- sample domain: CDC + atomic copy into active ----------------------
    /* verilator lint_off PROCASSINIT */
    reg req_meta    = 1'b0;
    reg req_sync    = 1'b0;
    reg req_handled = 1'b0;
    reg clr_flag    = 1'b0;
    /* verilator lint_on PROCASSINIT */

    always @(posedge clk) begin
        if (!reset_n) begin
            active     <= defaults;
            clr_sticky <= 1'b0;
            req_meta   <= 1'b0;
            req_sync   <= 1'b0;
            req_handled<= 1'b0;
            clr_flag   <= 1'b0;
        end else begin
            req_meta <= req_toggle;
            req_sync <= req_meta;
            clr_flag <= req_clr;
            // level compare (not edge): a commit seen while the engine is
            // busy is retried on the following cycles until it lands idle
            if (req_sync != req_handled && !engine_busy) begin
                active     <= sr;
                clr_sticky <= clr_flag;
                req_handled<= req_sync;
            end
            if (clr_sticky && sample_valid)
                clr_sticky <= 1'b0;    // engine consumed it at this pop
        end
    end

    // TEMP debug: {in_load, armed, clr_sticky, req_toggle, req_sync,
    //               req_meta, req_handled, req_clr, cnt[6:0], 8'h5A}

    // TEMP debug: {in_load, armed, clr_sticky, req_toggle, req_sync,
    //               req_meta, req_handled, req_clr, cnt[6:0], 8'h5A}
    // TEMP debug: ch13 captures dbg[29:24] + dbg[23:8]
    //   [29:24] = {armed, in_load, clr_sticky, commit_cnt[7:5]}
    //   [23:8]  = {commit_cnt[4:0], sr[479:464]}
    assign dbg = {5'b00000, armed, in_load, clr_sticky, commit_cnt, sr[479:464]};

endmodule
