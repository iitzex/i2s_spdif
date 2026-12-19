`default_nettype none
`timescale 1ns / 1ps

// Runtime PEQ coefficient loader: receives a full coefficient image over
// ER2 7-bit writes, then commits it atomically into the active register file
// that peq_engine reads.
//
// ER2 write protocol (indices reserved on top of the channel space; note
// 0x70-0x7F belong to the ILA control / auto-rotate and cannot be used):
//   0x6B: unlock -- commands are ignored until this is seen; any other
//         non-command write re-locks (a stray config-bitstream commit can
//         no longer start a load or commit garbage)
//   0x6E: start a load -- the NEXT 69 ER2 writes are raw 7-bit data chunks
//         (count-based framing): every value is data EXCEPT 0x6E, which
//         restarts the framing at chunk 0 (the host's whole-image retry
//         relies on this; images containing a 0x6E chunk cannot be carried
//         and peq_load.py rejects them up front).  0x6B/0x6C during a load
//         are data -- this is what makes count-based framing hold for
//         arbitrary coefficient bits (2026-12-19 framing bug: the old
//         command-first decode swallowed them, so e.g. the compiled-defaults
//         image, which contains a 0x6C chunk, silently never committed and
//         a bare `peq_load.py --clear-state` kept the previous coefficients)
//   0x6F: commit -- active <= shift register, filter state KEPT
//   0x6D: commit -- active <= shift register, state clear requested
// The image is N_BITS wide (N_BANKS*N_BANDS*5*24 = 480 for 2x2), sent
// MSB-first in ceil(N_BITS/7) = 69 chunks; the first chunk carries
// (69*7 - N_BITS) = 3 zero pad bits.
//
// CDC (2026-12-19 redesign): ALL loader state lives in the core_clk domain.
// The JTCK side is only a 2-FF shim inside ecp5_jtagg_debug (edge-detect of
// the ER2 commit + a toggle flag + the stable 7-bit payload).  Rationale:
// JTDI/JUPDATE/JCE2 are registered outputs of the JTAGG primitive, and the
// fabric FFs that sample them on the same JTCK posedge form hold-critical
// paths that nextpnr's timing analysis does not cover (JTAGG-output clocks
// are not analyzed).  With ~500 jtck-clocked loader FFs placed away from the
// JTAGG, ER2 channel-select writes stopped committing entirely; the loader
// was moved next to the JTAGG as a workaround (4590491) -- this redesign
// removes the large jtck load altogether, so the loader's 480-bit state can
// sit anywhere placement likes.
//
// Crossing contract: `wr_toggle` flips once per committed ER2 write (the
// shim edge-detects the JUPDATE level first, so a stretched Update-DR still
// toggles exactly once).  `wr_data` is stable long before and after the
// toggle (it is captured during Shift-DR, many JTCK cycles earlier).  The
// core domain double-synchronizes the toggle and consumes `wr_data` on the
// detected edge.  A new write cannot overwrite `wr_data` before the core
// consumes the previous one because consecutive ER2 writes are separated by
// a full JTAG scan (microseconds), far more than the 3-cycle sync latency.
//
// Commit / clear semantics (all core domain now): a commit while the engine
// is busy is retried until the engine is idle; `clr_sticky` requests a state
// clear and is dropped at the first sample pop after the copy -- the engine
// consumes it at that same pop (pops are guaranteed to hit S_IDLE: a band
// update is 14 of 64 cycles).
//
// POR: active = `defaults` (the compiled-in coefficients), so with no JTAG
// traffic the behavior is identical to the constant-coefficient build.
// Commits are ignored until at least one 0x6E data write has been seen, so
// a stray commit cannot load the POR-zero shift register (which would mute).
module peq_coef_load #(
    parameter integer N_BITS = 480       // N_BANKS*N_BANDS*5*24
)(
    // core_clk domain; wr_toggle/wr_data come from the jtck shim in
    // ecp5_jtagg_debug (quasi-static handshake, see CDC note above)
    input  wire                 wr_toggle,      // flips once per ER2 write
    input  wire [6:0]           wr_data,        // committed 7-bit payload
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
    localparam [6:0] IDX_COMMIT     = 7'h6F;
    localparam [6:0] IDX_COMMIT_CLR = 7'h6D;
    localparam [6:0] IDX_UNLOCK     = 7'h6B;
    localparam integer N_CHUNKS_I = (N_BITS + 6) / 7;   // ceil(N_BITS/7) = 69
    localparam [6:0]  N_CHUNKS    = N_CHUNKS_I[6:0];

    // ---- toggle synchronizer (core_clk) ------------------------------------
    /* verilator lint_off PROCASSINIT */
    reg wr_meta = 1'b0;
    reg wr_sync = 1'b0;
    reg wr_prev = 1'b0;
    /* verilator lint_on PROCASSINIT */

    always @(posedge clk) begin
        if (!reset_n) begin
            wr_meta <= 1'b0;
            wr_sync <= 1'b0;
            wr_prev <= 1'b0;
        end else begin
            wr_meta <= wr_toggle;
            wr_sync <= wr_meta;
            wr_prev <= wr_sync;
        end
    end

    // one-cycle pulse per committed ER2 write
    wire wr_edge = wr_sync ^ wr_prev;

    // ---- protocol state machine (core_clk domain) --------------------------
    /* verilator lint_off PROCASSINIT */
    reg [N_BITS-1:0] sr       = {N_BITS{1'b0}};
    reg              in_load  = 1'b0;   // count-based data framing active
    reg [6:0]        cnt      = 7'd0;
    reg              armed    = 1'b0;   // full image shifted, ready to commit
    reg              unlocked = 1'b0;   // 0x6B seen; commands require it
    reg              req_pend = 1'b0;   // copy pending (retried while busy)
    reg              req_clr  = 1'b0;   // commit flavor: clear state
    reg [7:0]        commit_cnt = 8'd0; // TEMP debug: ER2 writes consumed
    /* verilator lint_on PROCASSINIT */

    always @(posedge clk) begin
        if (!reset_n) begin
            sr         <= {N_BITS{1'b0}};
            in_load    <= 1'b0;
            cnt        <= 7'd0;
            armed      <= 1'b0;
            unlocked   <= 1'b0;
            req_pend   <= 1'b0;
            req_clr    <= 1'b0;
            commit_cnt <= 8'd0;
            active     <= defaults;
            clr_sticky <= 1'b0;
        end else begin
            // atomic copy, retried while the engine is busy (checked before
            // the decode so a same-cycle new commit wins the req_pend race)
            if (req_pend && !engine_busy) begin
                active     <= sr;
                clr_sticky <= req_clr;
                req_pend   <= 1'b0;
            end
            if (clr_sticky && sample_valid)
                clr_sticky <= 1'b0;    // engine consumed it at this pop

            if (wr_edge) begin
                commit_cnt <= commit_cnt + 8'd1;
                if (in_load) begin
                    // count-based framing: only 0x6E is special here (it
                    // restarts the framing -- the host's whole-image retry
                    // relies on that); every other value, command-looking
                    // or not, is data
                    if (wr_data == IDX_START) begin
                        cnt <= 7'd0;
                    end else begin
                        sr <= {sr[N_BITS-8:0], wr_data};
                        if (cnt == N_CHUNKS - 7'd1) begin
                            in_load <= 1'b0;
                            armed   <= 1'b1;
                        end else begin
                            cnt <= cnt + 7'd1;
                        end
                    end
                end else if (wr_data == IDX_UNLOCK) begin
                    unlocked <= 1'b1;
                end else if (unlocked && wr_data == IDX_START) begin
                    in_load <= 1'b1;
                    armed   <= 1'b0;
                    cnt     <= 7'd0;
                end else if (unlocked && armed && wr_data == IDX_COMMIT) begin
                    unlocked <= 1'b0;
                    req_pend <= 1'b1;
                    req_clr  <= 1'b0;
                end else if (unlocked && armed && wr_data == IDX_COMMIT_CLR) begin
                    unlocked <= 1'b0;
                    req_pend <= 1'b1;
                    req_clr  <= 1'b1;
                end else begin
                    unlocked <= 1'b0;   // any other write: back to locked
                end
            end
        end
    end

    // TEMP debug: ch13 captures dbg[29:24] + dbg[23:8]
    //   [29:24] = {armed, in_load, clr_sticky, commit_cnt[7:5]}
    //   [23:8]  = {commit_cnt[4:0], sr[479:464]}
    assign dbg = {5'b00000, armed, in_load, clr_sticky, commit_cnt, sr[479:464]};

endmodule
