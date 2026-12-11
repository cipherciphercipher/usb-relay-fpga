// fsls_repeater.v
//
// Full-speed / low-speed USB repeater between two PHYs that are in 6-pin serial mode.
//
// This is the relay for full and low speed.  Nothing is decoded and nothing is
// regenerated from a packet buffer: the line state seen on one PHY is re-driven on the
// other PHY a few fast-clock cycles later, the way the repeater in a USB hub does it.
// Every packet (tokens, data, ACK, NAK, STALL), bus reset, keep-alive and resume
// therefore goes through untouched, and the added delay is small enough that the host's
// 16 bit-time response time-out is never at risk.
//
//   h_*  PHY facing the host (the PC)        - we look like the device
//   d_*  PHY facing the device (the mouse)   - we look like the host port
//
// Data path, per direction (FAST_MULT = 4, 240 MHz):
//   pin -> 2 FF synchroniser -> SE0 glitch filter / matching data delay -> output FF -> pin
//   about 10 fast cycles = 42 ns, with at most one fast period of sampling jitter.
//
// Direction control:
//   IDLE   nobody drives.  Host leaves idle (K = start of packet, or SE0 = reset /
//          keep-alive)  -> DOWN.  Device starts a packet (K) -> UP.
//   DOWN   device-side PHY drives a copy of the host side.
//   UP     host-side PHY drives a copy of the device side.
//   Back to IDLE one bit time after the end-of-packet SE0 has returned to J.
//
// Everything here is clocked by the fast sampling clock, and every decision is
// registered so that no path is longer than two logic levels.

`default_nettype none

// ---------------------------------------------------------------------------------
// Line conditioner for one PHY: synchronise, filter SE0, delay data to match.
// ---------------------------------------------------------------------------------
module fsls_linecond #(
    parameter integer SE0_N = 5,    // SE0 must be seen on this many samples in a row
    parameter integer K_N   = 4     // K must be seen on this many samples in a row to start a packet
) (
    input  wire clk,
    input  wire ls,                 // 1 = low speed (idle J is D- high)
    input  wire rx_dp,              // asynchronous
    input  wire rx_dm,              // asynchronous
    input  wire rx_rcv,             // asynchronous
    output reg  f_se0,              // filtered SE0, delayed SE0_N+2 cycles
    output reg  f_dat,              // differential data, delayed SE0_N+2 cycles
    output reg  e_k,                // early: K, undelayed
    output reg  e_se0               // early: SE0, undelayed
);
    reg [1:0] dp_s, dm_s, rcv_s;

    always @(posedge clk) begin
        dp_s  <= {dp_s[0],  rx_dp};
        dm_s  <= {dm_s[0],  rx_dm};
        rcv_s <= {rcv_s[0], rx_rcv};
    end

    wire x_se0 = ~dp_s[1] & ~dm_s[1];
    wire x_se1 =  dp_s[1] &  dm_s[1];
    wire x_rcv =  rcv_s[1];
    wire x_k   = ~x_se0 & ~x_se1 & (x_rcv == ls);

    reg [SE0_N-1:0] se0_h;          // last SE0_N raw SE0 samples
    reg [SE0_N-1:0] all_h;          // last SE0_N values of "SE0_N in a row"
    reg [SE0_N:0]   dat_h;          // data delay line
    reg [K_N-1:0]   k_h;

    // A differential crossover can look like SE0 for up to 14 ns (USB 2.0, t_FST).
    // SE0 is only passed on once it has lasted SE0_N samples; it is then stretched by
    // the same amount at the far end, so its width is preserved and it stays lined up
    // with the data, which goes through an equally long delay line.
    //
    // No reset: the pipeline holds nothing but the last few samples, and the repeater
    // is not enabled until long after power-up.
    always @(posedge clk) begin
        se0_h <= {se0_h[SE0_N-2:0], x_se0};
        all_h <= {all_h[SE0_N-2:0], &se0_h};
        f_se0 <= |all_h;

        dat_h <= {dat_h[SE0_N-1:0], x_rcv};
        f_dat <= dat_h[SE0_N];

        k_h   <= {k_h[K_N-2:0], x_k};
        e_k   <= &k_h;
        e_se0 <= &se0_h;
    end
endmodule

// ---------------------------------------------------------------------------------
// Burst tracker for one direction: watches the stream being forwarded and says when
// the burst is over.  Held cleared (`clr`) while that direction is not being forwarded.
// ---------------------------------------------------------------------------------
module fsls_tracker #(
    parameter integer BIT_FS = 20,  // one full-speed bit in fast-clock cycles
    parameter integer QT_LS  = 40   // a quarter of a low-speed bit
) (
    input  wire clk,
    input  wire clr,
    input  wire ls,
    input  wire f_se0,
    input  wire f_dat,
    output reg  done,               // SE0 then one bit of J, or J for 16 low-speed bits
    output reg  wake_end,           // K longer than any packet, then J: remote wake-up over
    output reg  se0_long            // SE0 for more than 4 low-speed bits
);
    // Second look at the stream, one cycle behind the data path.
    reg s_se0, s_j, s_k;
    reg s_dat;
    reg chg;                        // first cycle of a new symbol
    reg restart;                    // start timing the symbol afresh
    wire chg_c = (f_se0 != s_se0) | (~f_se0 & (f_dat != s_dat));
    always @(posedge clk) begin
        s_se0   <= f_se0;
        s_dat   <= f_dat;
        s_j     <= ~f_se0 & (f_dat != ls);
        s_k     <= ~f_se0 & (f_dat == ls);
        chg     <= chg_c;
        restart <= clr | chg_c;
    end

    // How long the stream has stayed in its current symbol.
    //   ge1         one bit time of the port's own speed (the J hold after an EOP):
    //               `run` for full speed, four quarter-bit ticks for low speed
    //   tk          quarter low-speed bits.  The "this is not a packet" limits are always
    //               in low-speed bit times, because a full-speed port behind a hub also
    //               carries low-speed packets (after a PRE).
    //
    //
    // Built for 240 MHz: the full-speed bit timer is a shift register, the counters
    // restart from zero by synchronous reset and stop by clock enable, and every flag
    // goes through a register.
    reg [BIT_FS-2:0] run;           // one full-speed bit: ones shift in, top bit = expired
    reg [6:0] pre;                  // quarter low-speed bit prescaler
    reg       tick;
    reg [6:0] tk;                   // quarter low-speed bits, stops at 64
    reg       ge1;                  // >= 1 bit time of the port's own speed
    reg       ge4;                  // >= 4 low-speed bit times

    always @(posedge clk) begin
        if (restart)            run <= {(BIT_FS-1){1'b0}};
        else                    run <= {run[BIT_FS-3:0], 1'b1};

        if (restart || tick)    pre <= 7'd0;
        else                    pre <= pre + 7'd1;
        tick <= ~restart & (pre == QT_LS - 2);

        if (restart)            tk <= 7'd0;
        else if (tick & ~tk[6]) tk <= tk + 7'd1;

        if (restart) begin
            ge1 <= 1'b0;
            ge4 <= 1'b0;
        end else begin
            ge1 <= ls ? (|tk[6:2]) : run[BIT_FS-2];
            ge4 <= |tk[6:4];
        end
    end

    wire ge8  = |tk[6:5];           // >= 8 low-speed bit times
    wire ge16 =  tk[6];             // >= 16 low-speed bit times

    reg saw_se0;                    // SE0 seen, nothing but J since
    reg long_k;                     // K longer than any packet allows: resume signalling

    // The duration flags belong to the previous symbol during `chg`, so they are
    // ignored in that cycle.
    always @(posedge clk) begin
        if (clr) begin
            saw_se0  <= 1'b0;
            long_k   <= 1'b0;
            done     <= 1'b0;
            wake_end <= 1'b0;
            se0_long <= 1'b0;
        end else begin
            if (s_se0)      saw_se0 <= 1'b1;
            else if (s_k)   saw_se0 <= 1'b0;

            if (s_k & ~chg & ge8) long_k <= 1'b1;

            done     <= s_j & ~chg & ((saw_se0 & ge1) | ge16);
            wake_end <= s_j & long_k;
            se0_long <= s_se0 & ~chg & ge4;
        end
    end
endmodule

// ---------------------------------------------------------------------------------
// Repeater
// ---------------------------------------------------------------------------------
module fsls_repeater #(
    parameter integer FAST_MULT = 4     // fast clock = FAST_MULT x 60 MHz
) (
    input  wire clk,
    input  wire rst,

    input  wire en_a,                   // from the 60 MHz domain: both PHYs are in serial mode
    input  wire ls_a,                   // from the 60 MHz domain: low-speed device

    input  wire h_rx_dp,
    input  wire h_rx_dm,
    input  wire h_rx_rcv,
    output reg  h_tx_en,
    output reg  h_tx_dat,
    output reg  h_tx_se0,

    input  wire d_rx_dp,
    input  wire d_rx_dm,
    input  wire d_rx_rcv,
    output reg  d_tx_en,
    output reg  d_tx_dat,
    output reg  d_tx_se0,

    output wire [1:0] state,            // 00 idle, 01 host->device, 10 device->host

    // adding input (fsls_add.v, clk60).  While add_use is high the host gets add_dat /
    // add_se0 instead of the device's line.  Tie add_use to 0 to change nothing.
    input  wire         add_use,
    input  wire         add_dat,
    input  wire         add_se0,
    // the device -> host stream as the device sent it, for the report parser
    output reg          tap_dat,
    output reg          tap_se0
);
    // 14 ns expressed in fast-clock samples, plus margin.
    localparam integer SE0_N = (FAST_MULT * 60 * 14) / 1000 + 2;
    localparam integer K_N   = SE0_N - 1;

    localparam integer BIT_FS = 5 * FAST_MULT;
    localparam integer QT_LS  = 10 * FAST_MULT;

    reg [1:0] en_s, ls_s;
    always @(posedge clk) begin
        en_s <= {en_s[0], en_a};
        ls_s <= {ls_s[0], ls_a};
    end
    wire en = en_s[1];
    wire ls = ls_s[1];

    wire h_f_se0, h_f_dat, h_e_k, h_e_se0;
    wire d_f_se0, d_f_dat, d_e_k, d_e_se0;

    fsls_linecond #(.SE0_N(SE0_N), .K_N(K_N)) u_cond_h (
        .clk(clk), .ls(ls),
        .rx_dp(h_rx_dp), .rx_dm(h_rx_dm), .rx_rcv(h_rx_rcv),
        .f_se0(h_f_se0), .f_dat(h_f_dat), .e_k(h_e_k), .e_se0(h_e_se0)
    );

    fsls_linecond #(.SE0_N(SE0_N), .K_N(K_N)) u_cond_d (
        .clk(clk), .ls(ls),
        .rx_dp(d_rx_dp), .rx_dm(d_rx_dm), .rx_rcv(d_rx_rcv),
        .f_se0(d_f_se0), .f_dat(d_f_dat), .e_k(d_e_k), .e_se0(d_e_se0)
    );

    // One-hot direction state.
    reg st_down, st_up;
    assign state = {st_up, st_down};

    wire h_done, h_wake_end, h_se0_long;
    wire d_done, d_wake_end, d_se0_long;

    fsls_tracker #(.BIT_FS(BIT_FS), .QT_LS(QT_LS)) u_trk_h (
        .clk(clk), .clr(~st_down), .ls(ls),
        .f_se0(h_f_se0), .f_dat(h_f_dat),
        .done(h_done), .wake_end(h_wake_end), .se0_long(h_se0_long)
    );

    // what goes to the host: the device's line, or its report sent again with input added
    reg a_use, a_dat, a_se0;
    always @(posedge clk) begin
        a_use <= add_use;
        a_dat <= add_dat;
        a_se0 <= add_se0;
    end
    wire up_dat = a_use ? a_dat : d_f_dat;
    wire up_se0 = a_use ? a_se0 : d_f_se0;

    fsls_tracker #(.BIT_FS(BIT_FS), .QT_LS(QT_LS)) u_trk_d (
        .clk(clk), .clr(~st_up), .ls(ls),
        .f_se0(up_se0), .f_dat(up_dat),
        .done(d_done), .wake_end(d_wake_end), .se0_long(d_se0_long)
    );

    always @(posedge clk) begin
        if (rst) begin
            st_down <= 1'b0;
            st_up   <= 1'b0;
            h_tx_en <= 1'b0;
            d_tx_en <= 1'b0;
        end else if (st_down) begin
            // A host-side burst ends with SE0 then J (end of packet, end of reset,
            // keep-alive, end of resume).  A reset is simply a very long SE0.
            if (!en || h_done) begin
                st_down <= 1'b0;
                d_tx_en <= 1'b0;
            end
        end else if (st_up) begin
            // Extra exits on the device side:
            //   wake_end   remote wake-up finished.  The host is driving resume by now,
            //              so let go at once and follow it instead.
            //   se0_long   not an end of packet: the device was unplugged mid-burst.
            if (!en || d_done || d_wake_end || d_se0_long) begin
                st_up   <= 1'b0;
                h_tx_en <= 1'b0;
            end
        end else begin
            h_tx_en <= 1'b0;
            d_tx_en <= 1'b0;
            if (en) begin
                if (h_e_k | h_e_se0) begin
                    st_down <= 1'b1;
                    d_tx_en <= 1'b1;
                end else if (d_e_k) begin
                    st_up   <= 1'b1;
                    h_tx_en <= 1'b1;
                end
            end
        end
    end

    // Output registers: each PHY always carries a copy of the other side's stream;
    // tx_en decides whether it is actually driven.
    always @(posedge clk) begin
        d_tx_dat <= h_f_dat;
        d_tx_se0 <= h_f_se0;
        h_tx_dat <= up_dat;
        h_tx_se0 <= up_se0;
        tap_dat  <= d_f_dat;
        tap_se0  <= d_f_se0;
    end
endmodule

`default_nettype wire
