// curve_render.v  -  movement spread over time: straight moves and stored curves.
//
// A step is "move (dx, dy) evenly over dt microseconds".  The renderer plays steps in
// real time and hands the movement out one count at a time as it falls due.  The
// adding-input state (hid_add_input.v) collects the counts, and each report takes what
// has fallen due since the report before it.  A curve therefore takes the same time on
// a mouse polled 1000 times a second as on one polled 8000 times a second; only the
// size of the pieces differs.
//
// Two sources of steps:
//
//   one step given directly (imm_*): a plain move spread over a time, along a straight
//   line.
//
//   a run of steps from the step memory (play_*): a curve.  The memory is block RAM,
//   2^AW steps of 36 bits:  [35:24] dt in microseconds (1..4095, 0 counts as 1),
//   [23:12] dx, [11:0] dy, both signed.  The second PC writes it through the wr_* port
//   and can start any run of steps in it, so several curves can be kept loaded.
//
// A step can also end in a report with no movement in it, which is what a mouse sends
// when its sensor saw motion too small to make a count: a stored step with dx = -2048
// and dy = 0 (a value no move uses), or a direct step of (0, 0) with imm_empty.  It is
// handed out as a movement of (0, 0) when the step's time is up.
//
// Every step ends exactly on its total: whatever the even spread has not handed out by
// the end of the step (rounding, or a step too steep to keep up with) goes out in one
// piece when the step's time is up.
//
// STATUS: simulated (sim/test_curve.py).  Never run on hardware.

`default_nettype none

module curve_render #(
    parameter integer AW   = 11,        // step memory: 2048 steps = 4 block RAMs
    parameter integer T_US = 60         // clocks per microsecond
) (
    input  wire          clk,
    input  wire          rst,

    // step memory, write side
    input  wire          wr_en,
    input  wire [AW-1:0] wr_addr,
    input  wire [35:0]   wr_data,

    // play a run of stored steps (taken when idle; otherwise ignored)
    input  wire          play_go,
    input  wire [AW-1:0] play_addr,
    input  wire [AW:0]   play_cnt,      // number of steps, 1..2^AW
    input  wire          stop,          // drop what is being played; nothing more is handed out

    // one step given directly
    input  wire          imm_valid,
    output wire          imm_ready,
    input  wire [19:0]   imm_dt,        // microseconds
    input  wire [15:0]   imm_dx,        // signed
    input  wire [15:0]   imm_dy,
    input  wire          imm_empty,     // with (0, 0): a report with no movement at the end

    // movement as it falls due.  Never waits: the consumer takes it in the same clock.
    output reg           mv_valid,
    output reg  [15:0]   mv_x,          // signed
    output reg  [15:0]   mv_y,

    output wire          busy,
    output reg  [AW-1:0] pos            // step being played
);
    reg [35:0] mem [0:(1 << AW) - 1];
    reg [35:0] rd_q;
    reg [AW-1:0] rd_addr;
    always @(posedge clk) begin
        if (wr_en) mem[wr_addr] <= wr_data;
        rd_q <= mem[rd_addr];
    end

    localparam [2:0] S_IDLE = 3'd0, S_FETCH = 3'd1, S_LOAD = 3'd2, S_RUN = 3'd3, S_FLUSH = 3'd4;
    reg [2:0]  st;
    reg        from_mem;
    reg        empty_step;              // this step ends in a report with no movement
    wire       rd_empty = rd_q[23:12] == 12'h800 && rd_q[11:0] == 12'd0;
    reg [AW:0] left;

    reg [19:0] dt, t;                   // step length and time gone, microseconds
    reg [15:0] dx, dy;                  // step totals, signed
    reg [15:0] adx, ady;                // their sizes
    reg [15:0] nx, ny;                  // counts handed out so far (sizes)
    reg [23:0] ex, ey;                  // spread: adds |d| every microsecond, a count per dt

    // microsecond tick
    localparam integer TW = (T_US > 1) ? $clog2(T_US) : 1;
    reg [TW-1:0] us_cnt;
    wire         tick = (us_cnt == T_US - 1);
    reg          late;                  // a microsecond ended between two steps
    wire         tk   = tick || late;

    assign busy      = st != S_IDLE;
    assign imm_ready = st == S_IDLE && !play_go;

    function [15:0] mag(input [15:0] v);
        mag = v[15] ? (~v + 16'd1) : v;
    endfunction

    wire [23:0] ex_in  = ex + ((tk && st == S_RUN) ? {8'd0, adx} : 24'd0);
    wire [23:0] ey_in  = ey + ((tk && st == S_RUN) ? {8'd0, ady} : 24'd0);
    wire        unit_x = st == S_RUN && ex_in >= {4'd0, dt} && nx != adx;
    wire        unit_y = st == S_RUN && ey_in >= {4'd0, dt} && ny != ady;
    wire [15:0] rem_x  = adx - nx;
    wire [15:0] rem_y  = ady - ny;

    always @(posedge clk) begin
        mv_valid <= 1'b0;
        us_cnt   <= tick ? {TW{1'b0}} : us_cnt + 1'b1;
        if (st == S_RUN)  late <= 1'b0;
        else if (tick)    late <= 1'b1;

        if (rst || stop) begin
            st <= S_IDLE;
            us_cnt <= {TW{1'b0}};
        end else case (st)
        S_IDLE: begin
            if (play_go && play_cnt != 0) begin
                rd_addr  <= play_addr;
                pos      <= play_addr;
                left     <= play_cnt;
                from_mem <= 1'b1;
                st       <= S_FETCH;
            end else if (imm_valid) begin
                dt  <= (imm_dt == 20'd0) ? 20'd1 : imm_dt;
                dx  <= imm_dx;       dy  <= imm_dy;
                adx <= mag(imm_dx);  ady <= mag(imm_dy);
                from_mem <= 1'b0;
                empty_step <= imm_empty && imm_dx == 16'd0 && imm_dy == 16'd0;
                t <= 20'd0;  nx <= 16'd0;  ny <= 16'd0;  ex <= 24'd0;  ey <= 24'd0;
                us_cnt <= {TW{1'b0}};
                late   <= 1'b0;
                st <= S_RUN;
            end
        end
        S_FETCH: st <= S_LOAD;              // rd_q is valid in S_LOAD
        S_LOAD: begin
            dt  <= (rd_q[35:24] == 12'd0) ? 20'd1 : {8'd0, rd_q[35:24]};
            dx  <= rd_empty ? 16'd0 : {{4{rd_q[23]}}, rd_q[23:12]};
            dy  <= {{4{rd_q[11]}}, rd_q[11:0]};
            adx <= rd_empty ? 16'd0 : mag({{4{rd_q[23]}}, rd_q[23:12]});
            ady <= mag({{4{rd_q[11]}}, rd_q[11:0]});
            empty_step <= rd_empty;
            t <= 20'd0;  nx <= 16'd0;  ny <= 16'd0;  ex <= 24'd0;  ey <= 24'd0;
            // the clock keeps running from the step before, so a curve of many short
            // steps takes exactly the sum of their times
            st <= S_RUN;
        end
        S_RUN: begin
            ex <= unit_x ? ex_in - {4'd0, dt} : ex_in;
            ey <= unit_y ? ey_in - {4'd0, dt} : ey_in;
            if (unit_x) nx <= nx + 16'd1;
            if (unit_y) ny <= ny + 16'd1;
            if (unit_x || unit_y) begin
                mv_valid <= 1'b1;
                mv_x <= unit_x ? (dx[15] ? 16'hFFFF : 16'd1) : 16'd0;
                mv_y <= unit_y ? (dy[15] ? 16'hFFFF : 16'd1) : 16'd0;
            end
            if (tk) begin
                t <= t + 20'd1;
                if (t + 20'd1 == dt) st <= S_FLUSH;
            end
        end
        S_FLUSH: begin
            if (rem_x != 16'd0 || rem_y != 16'd0) begin
                mv_valid <= 1'b1;
                mv_x <= dx[15] ? (~rem_x + 16'd1) : rem_x;
                mv_y <= dy[15] ? (~rem_y + 16'd1) : rem_y;
            end else if (empty_step) begin
                mv_valid <= 1'b1;
                mv_x <= 16'd0;
                mv_y <= 16'd0;
            end
            if (from_mem && left != 1) begin
                left    <= left - 1'b1;
                rd_addr <= rd_addr + 1'b1;
                pos     <= rd_addr + 1'b1;
                st      <= S_FETCH;
            end else
                st <= S_IDLE;
        end
        default: st <= S_IDLE;
        endcase
    end
endmodule

`default_nettype wire
