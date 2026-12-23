// relay_ctrl.v
//
// Port controller for the two PHYs.  It never sends or answers a USB packet; it only
// makes each side present the electrical state the other side is in, and decides which
// of the two data paths is active:
//
//   full / low speed   PHYs in serial mode, fsls_repeater copies the line state
//   high speed         PHYs in synchronous mode, hs_channel copies the bytes
//
// Life cycle
//   1. reset both PHYs.  Host side: peripheral, not connected.  Device side: host port
//      (pull-downs, VBUS on).
//   2. wait for a device: D+ high = full speed, D- high = low speed, steady for T_ATTACH.
//   3. full-speed devices only: one bus reset on the device side while the host still
//      sees nothing, to learn whether the device chirps (is high-speed capable).  The
//      chirp is not answered, so the device stays at full speed for now.
//   4. connect to the host with the device's speed (pull-up on D+ or D-) and run the
//      full/low-speed repeater.
//   5. high-speed-capable device and the host resets the bus: chirp to the host as the
//      device would.  If the host chirps back, answer the device's chirp the same way
//      and switch both PHYs to high speed; otherwise carry on at full speed.
//   6. high speed: bus idle for 3 ms means reset or suspend, exactly as for a device:
//      go back to full-speed terminations and look.  SE0 = reset (step 5 again),
//      J = suspend (full-speed repeater until the host resumes or resets).
//   7. device unplugged: disconnect from the host, back to step 2.
//
// 60 MHz ULPI clock domain.  All times are in 60 MHz cycles.

`default_nettype none

module relay_ctrl #(
    parameter         HS_ENABLE   = 1'b1,
    parameter [23:0]  T_PHY_RESET = 24'd6000,       // 100 us  PHY reset pulse
    parameter [23:0]  T_PHY_BOOT  = 24'd600000,     // 10 ms   PHY start-up after reset
    parameter [23:0]  T_SETTLE    = 24'd6000,       // 100 us  quiet time before serial mode
    parameter [23:0]  T_ATTACH    = 24'd6000000,    // 100 ms  attach debounce (USB 2.0 t_ATTDB)
    parameter [23:0]  T_DETACH    = 24'd240,        // 4 us    SE0 on the idle device port
    parameter [23:0]  T_PROBE     = 24'd720000,     // 12 ms   capability-probe reset
    parameter [23:0]  T_UCH       = 24'd63000,      // 1.05 ms our chirp K to the host (>= 1 ms)
    parameter [23:0]  T_WTHS      = 24'd150000,     // 2.5 ms  wait for the host's chirps
    parameter [23:0]  T_DEVCH     = 24'd480000,     // 8 ms    device must have chirped by now
    parameter [23:0]  T_NGMAX     = 24'd6000000,    // 100 ms  negotiation watchdog
    parameter [23:0]  T_CHIRP     = 24'd2520,       // 42 us   each chirp K / J towards the device
    parameter [23:0]  T_HSIDLE    = 24'd180000,     // 3.0 ms  high-speed bus idle = reset or suspend
    parameter [23:0]  T_WTRSTHS   = 24'd12000,      // 200 us  settle before telling reset from suspend
    parameter [12:0]  T_FILT      = 13'd150,        // 2.5 us  line-state filter (t_FILT)
    parameter [12:0]  T_HSQUIET   = 13'd480,        // 8 us    host stopped chirping
    parameter [12:0]  T_RSTDET    = 13'd180,        // 3 us    SE0 from the host = reset
    parameter [12:0]  T_KLONG     = 13'd6000,       // 100 us  K this long is resume, not data
    parameter [7:0]   H_OTG_CTRL  = 8'h00,          // host side: no pull-downs, do not drive VBUS
    parameter [7:0]   D_OTG_CTRL  = 8'h66,          // device side: DrvVbus, DrvVbusExternal, both pull-downs
    parameter         SWAP_DPDM   = 1'b0            // 1: set the PHYs' DP/DM swap bit at start-up, for
                                                    // boards that cross D+ and D- between PHY and connector
) (
    input  wire       clk,
    input  wire       rst,

    output reg        phy_rst,          // resets both PHYs and both ulpi_port instances

    // host-side ulpi_port
    output reg        h_start,
    output reg  [1:0] h_op,
    output reg  [5:0] h_addr,
    output reg  [7:0] h_wdata,
    input  wire       h_done,
    input  wire [1:0] h_ls,             // RXCMD line state (synchronous mode)
    input  wire       h_rx_sop,         // a packet arrived from the host (synchronous mode)
    output reg        h_chirp_en,
    output wire       h_chirp_k,
    input  wire       h_dp_a,           // serial-mode line state (asynchronous)
    input  wire       h_dm_a,

    // device-side ulpi_port
    output reg        d_start,
    output reg  [1:0] d_op,
    output reg  [5:0] d_addr,
    output reg  [7:0] d_wdata,
    input  wire       d_done,
    input  wire [1:0] d_ls,
    input  wire       d_host_disc,      // PHY saw the high-speed device disappear
    output reg        d_chirp_en,
    output reg        d_chirp_k,
    input  wire       d_dp_a,
    input  wire       d_dm_a,
    input  wire       d_driving_a,      // from the repeater: we are driving the device port

    // data paths
    output reg        rep_en,           // full/low-speed repeater
    output reg        ls_mode,
    output reg        hs_en,            // high-speed channels

    output reg        attached,         // a device is present and debounced
    output reg        dev_hs,           // the device is high-speed capable
    // What was learned about the device (endpoints, report layout) is to be dropped:
    // nothing is plugged in, or the host is resetting it.  Not during suspend and
    // resume: the device keeps its address and configuration through those and the
    // host does not read the descriptors again.
    output reg        forget,
    output wire       sus_hs,           // suspended from high speed, on the repeater meanwhile
    output wire [5:0] dbg_state
);
    localparam [1:0] OP_WRITE = 2'd0,
                     OP_ENTER = 2'd1,
                     OP_EXIT  = 2'd2;

    localparam [5:0] REG_FUNC_CTRL = 6'h04,
                     REG_OTG_CTRL  = 6'h0A,
                     REG_SWAP      = 6'h39;   // USB3343 DP/DM swap: boards that cross DP/DM
                                              // between the PHY and the connector (Cynthion r1.4)

    // Function Control values.  [1:0] XcvrSelect, [2] TermSelect, [4:3] OpMode, [6] SuspendM.
    localparam [7:0] FC_FS      = 8'h45,    // FS transceiver, FS termination, normal
                     FC_LS      = 8'h46,    // LS transceiver, FS termination, normal
                     FC_NODRIVE = 8'h49,    // non-driving: no pull-up, no termination
                     FC_HS      = 8'h40,    // HS transceiver, HS termination, normal
                     FC_HCHIRP  = 8'h50,    // host port in reset: HS termination, chirp mode
                     FC_DCHIRP  = 8'h54;    // device in reset: FS termination, chirp mode

    localparam [7:0] SWAP_VAL = 8'h06;      // USB3343 reg 0x39: reset value 0x04 with SwapDP/DM set
    localparam       SWAP_EN  = SWAP_DPDM ? 1'b1 : 1'b0;

    localparam [1:0] LS_SE0 = 2'b00, LS_J = 2'b01, LS_K = 2'b10;

    localparam [5:0] ST_RESET     = 6'd0,
                     ST_BOOT      = 6'd1,
                     ST_H_OTG     = 6'd2,
                     ST_H_OFF     = 6'd3,
                     ST_D_OTG     = 6'd4,
                     ST_D_FS      = 6'd5,
                     ST_D_SETTLE  = 6'd6,
                     ST_D_SER     = 6'd7,
                     ST_ATTACH    = 6'd8,
                     // low-speed device
                     ST_DL_EXIT   = 6'd9,
                     ST_DL_FUNC   = 6'd10,
                     ST_DL_SETTLE = 6'd11,
                     ST_DL_SER    = 6'd12,
                     // connect to the host, run the full/low-speed repeater
                     ST_H_ON      = 6'd13,
                     ST_H_SETTLE  = 6'd14,
                     ST_H_SER     = 6'd15,
                     ST_RUN       = 6'd16,
                     // device unplugged
                     ST_STOP      = 6'd17,
                     ST_H_EXIT    = 6'd18,
                     ST_H_OFF2    = 6'd19,
                     ST_D_EXIT2   = 6'd20,
                     // high-speed capability probe
                     ST_PR_EXIT   = 6'd21,
                     ST_PR_RST    = 6'd22,
                     ST_PR_WAIT   = 6'd23,
                     ST_PR_END    = 6'd24,
                     ST_PR_SETTLE = 6'd25,
                     ST_PR_SER    = 6'd26,
                     // high-speed negotiation during a host reset
                     ST_NG_STOP   = 6'd27,
                     ST_NG_HEXIT  = 6'd28,
                     ST_NG_DEXIT  = 6'd29,
                     ST_NG_DRST   = 6'd30,
                     ST_NG_HCH    = 6'd31,
                     ST_NG_UCH    = 6'd32,
                     ST_NG_WAIT   = 6'd33,
                     ST_NG_HHS    = 6'd34,
                     ST_NG_DWAIT  = 6'd35,
                     ST_NG_DCH    = 6'd36,
                     ST_NG_DCHEND = 6'd37,
                     ST_NG_DHS    = 6'd38,
                     ST_RUN_HS    = 6'd39,
                     // host is full speed only: carry on with the repeater
                     ST_NG_FSH    = 6'd40,
                     ST_NG_FSD    = 6'd41,
                     ST_NG_FSSET  = 6'd42,
                     ST_NG_FSDSER = 6'd43,
                     ST_NG_FSHSER = 6'd44,
                     // high-speed device gone, or negotiation failed
                     ST_HD_HOFF   = 6'd45,
                     ST_HD_DFS    = 6'd46,
                     // high-speed bus idle: reset or suspend?
                     ST_HI_HFS    = 6'd47,
                     ST_HI_WAIT   = 6'd48,
                     ST_SU_DFS    = 6'd49,
                     ST_SU_SET    = 6'd50,
                     ST_SU_DSER   = 6'd51,
                     ST_SU_HSER   = 6'd52,
                     // resume from high-speed suspend
                     ST_RS_STOP   = 6'd53,
                     ST_RS_HEXIT  = 6'd54,
                     ST_RS_HHS    = 6'd55,
                     ST_RS_DEXIT  = 6'd56,
                     ST_RS_DHS    = 6'd57,
                     ST_HI_DFS    = 6'd58,
                     // DP/DM swap: set the PHY swap bit before the link starts (SWAP_EN only)
                     ST_H_SWAP    = 6'd59,
                     ST_D_SWAP    = 6'd60;

    reg [5:0]  st;
    reg [23:0] tmr;                 // time in the current state
    reg [23:0] ng_tmr;              // time since the host reset was noticed
    reg        issued;
    assign dbg_state = st;

    // ---- synchronisers for the serial-mode line state ----
    reg [1:0] ddp_s, ddm_s, drv_s, hdp_s, hdm_s;
    always @(posedge clk) begin
        ddp_s <= {ddp_s[0], d_dp_a};
        ddm_s <= {ddm_s[0], d_dm_a};
        drv_s <= {drv_s[0], d_driving_a};
        hdp_s <= {hdp_s[0], h_dp_a};
        hdm_s <= {hdm_s[0], h_dm_a};
    end
    wire d_dp  = ddp_s[1];
    wire d_dm  = ddm_s[1];
    wire d_drv = drv_s[1];
    wire h_dp  = hdp_s[1];
    wire h_dm  = hdm_s[1];

    wire d_is_fs = d_dp & ~d_dm;
    wire d_is_ls = ~d_dp & d_dm;
    reg  [1:0] line_q;

    // ---- one PHY command per state ----
    reg        c_is_cmd;
    reg        c_port_d;
    reg [1:0]  c_op;
    reg [5:0]  c_addr;
    reg [7:0]  c_data;
    reg [5:0]  c_next;

    always @(*) begin
        c_is_cmd = 1'b1;
        c_port_d = 1'b0;
        c_op     = OP_WRITE;
        c_addr   = REG_FUNC_CTRL;
        c_data   = 8'h00;
        c_next   = ST_RESET;
        case (st)
            ST_H_SWAP:    begin c_addr = REG_SWAP; c_data = SWAP_VAL;              c_next = ST_D_SWAP;   end
            ST_D_SWAP:    begin c_port_d = 1'b1; c_addr = REG_SWAP; c_data = SWAP_VAL; c_next = ST_H_OTG; end
            ST_H_OTG:     begin c_addr = REG_OTG_CTRL; c_data = H_OTG_CTRL;  c_next = ST_H_OFF;     end
            ST_H_OFF:     begin c_data = FC_NODRIVE;                         c_next = ST_D_OTG;     end
            ST_D_OTG:     begin c_port_d = 1'b1; c_addr = REG_OTG_CTRL; c_data = D_OTG_CTRL; c_next = ST_D_FS; end
            ST_D_FS:      begin c_port_d = 1'b1; c_data = FC_FS;             c_next = ST_D_SETTLE;  end
            ST_D_SER:     begin c_port_d = 1'b1; c_op = OP_ENTER;            c_next = ST_ATTACH;    end

            ST_DL_EXIT:   begin c_port_d = 1'b1; c_op = OP_EXIT;             c_next = ST_DL_FUNC;   end
            ST_DL_FUNC:   begin c_port_d = 1'b1; c_data = FC_LS;             c_next = ST_DL_SETTLE; end
            ST_DL_SER:    begin c_port_d = 1'b1; c_op = OP_ENTER;            c_next = ST_H_ON;      end

            ST_H_ON:      begin c_data = ls_mode ? FC_LS : FC_FS;            c_next = ST_H_SETTLE;  end
            ST_H_SER:     begin c_op = OP_ENTER;                             c_next = ST_RUN;       end

            ST_H_EXIT:    begin c_op = OP_EXIT;                              c_next = ST_H_OFF2;    end
            ST_H_OFF2:    begin c_data = FC_NODRIVE;                         c_next = ST_D_EXIT2;   end
            ST_D_EXIT2:   begin c_port_d = 1'b1; c_op = OP_EXIT;             c_next = ST_D_FS;      end

            ST_PR_EXIT:   begin c_port_d = 1'b1; c_op = OP_EXIT;             c_next = ST_PR_RST;    end
            ST_PR_RST:    begin c_port_d = 1'b1; c_data = FC_HCHIRP;         c_next = ST_PR_WAIT;   end
            ST_PR_END:    begin c_port_d = 1'b1; c_data = FC_FS;             c_next = ST_PR_SETTLE; end
            ST_PR_SER:    begin c_port_d = 1'b1; c_op = OP_ENTER;            c_next = ST_H_ON;      end

            ST_NG_HEXIT:  begin c_op = OP_EXIT;                              c_next = ST_NG_DEXIT;  end
            ST_NG_DEXIT:  begin c_port_d = 1'b1; c_op = OP_EXIT;             c_next = ST_NG_DRST;   end
            ST_NG_DRST:   begin c_port_d = 1'b1; c_data = FC_HCHIRP;         c_next = ST_NG_HCH;    end
            ST_NG_HCH:    begin c_data = FC_DCHIRP;                          c_next = ST_NG_UCH;    end
            ST_NG_HHS:    begin c_data = FC_HS;                              c_next = ST_NG_DWAIT;  end
            ST_NG_DHS:    begin c_port_d = 1'b1; c_data = FC_HS;             c_next = ST_RUN_HS;    end

            ST_NG_FSH:    begin c_data = FC_FS;                              c_next = ST_NG_FSD;    end
            ST_NG_FSD:    begin c_port_d = 1'b1; c_data = FC_FS;             c_next = ST_NG_FSSET;  end
            ST_NG_FSDSER: begin c_port_d = 1'b1; c_op = OP_ENTER;            c_next = ST_NG_FSHSER; end
            ST_NG_FSHSER: begin c_op = OP_ENTER;                             c_next = ST_RUN;       end

            ST_HD_HOFF:   begin c_data = FC_NODRIVE;                         c_next = ST_HD_DFS;    end
            ST_HD_DFS:    begin c_port_d = 1'b1; c_data = FC_FS;             c_next = ST_D_SETTLE;  end

            // Both sides go back to full-speed terminations before the look at the
            // line: a device may decide between reset and suspend from 100 us after it
            // has gone back itself, and must not find our high-speed terminations there.
            ST_HI_HFS:    begin c_data = FC_FS;                              c_next = ST_HI_DFS;    end
            ST_HI_DFS:    begin c_port_d = 1'b1; c_data = FC_FS;             c_next = ST_HI_WAIT;   end
            ST_SU_DFS:    begin c_port_d = 1'b1; c_data = FC_FS;             c_next = ST_SU_SET;    end
            ST_SU_DSER:   begin c_port_d = 1'b1; c_op = OP_ENTER;            c_next = ST_SU_HSER;   end
            ST_SU_HSER:   begin c_op = OP_ENTER;                             c_next = ST_RUN;       end

            ST_RS_HEXIT:  begin c_op = OP_EXIT;                              c_next = ST_RS_HHS;    end
            ST_RS_HHS:    begin c_data = FC_HS;                              c_next = ST_RS_DEXIT;  end
            ST_RS_DEXIT:  begin c_port_d = 1'b1; c_op = OP_EXIT;             c_next = ST_RS_DHS;    end
            ST_RS_DHS:    begin c_port_d = 1'b1; c_data = FC_HS;             c_next = ST_RUN_HS;    end

            default:      begin c_is_cmd = 1'b0; end
        endcase
    end

    wire c_done = c_port_d ? d_done : h_done;

    // ---- line-state watchers ----
    // Each watcher is held cleared outside the states that use it, so nothing left over
    // from an earlier device or an earlier reset can be mistaken for news.
    wire mon_en = (st == ST_PR_WAIT) || (st >= ST_NG_HCH && st <= ST_NG_DCHEND);
    wire hc_en  = (st == ST_NG_WAIT);
    wire hw_en  = (st == ST_RUN);

    // Device chirp K on the device side (synchronous mode, RXCMD line state).
    reg [12:0] dk_cnt, dnk_cnt;
    reg        dev_ch_seen, dev_ch_end;

    always @(posedge clk) begin
        if (rst || !mon_en) begin
            dk_cnt      <= 13'd0;
            dnk_cnt     <= 13'd0;
            dev_ch_seen <= 1'b0;
            dev_ch_end  <= 1'b0;
        end else begin
            if (d_ls == LS_K) begin
                dnk_cnt <= 13'd0;
                if (dk_cnt != T_FILT) dk_cnt <= dk_cnt + 13'd1;
                else                  dev_ch_seen <= 1'b1;
            end else begin
                dk_cnt <= 13'd0;
                if (dnk_cnt != T_FILT)  dnk_cnt <= dnk_cnt + 13'd1;
                else if (dev_ch_seen)   dev_ch_end <= 1'b1;
            end
        end
    end

    // Host chirps K-J-K-J-K-J on the host side (synchronous mode, chirp mode).
    reg [12:0] hc_stable;
    reg [2:0]  hc_n;
    wire [1:0] hc_expect = hc_n[0] ? LS_J : LS_K;
    wire       host_hs   = (hc_n == 3'd6);

    always @(posedge clk) begin
        if (rst || !hc_en) begin
            hc_stable <= 13'd0;
            hc_n      <= 3'd0;
        end else if (!host_hs) begin
            if (h_ls != hc_expect) begin
                hc_stable <= 13'd0;
            end else if (hc_stable == T_FILT) begin
                hc_stable <= 13'd0;
                hc_n      <= hc_n + 3'd1;
            end else begin
                hc_stable <= hc_stable + 13'd1;
            end
        end
    end

    // Host side went quiet (high-speed idle) after its chirps.
    reg [12:0] hq_cnt;
    wire       h_quiet = (hq_cnt == T_HSQUIET);
    always @(posedge clk) begin
        if (rst || h_ls != LS_SE0)  hq_cnt <= 13'd0;
        else if (!h_quiet)          hq_cnt <= hq_cnt + 13'd1;
    end

    // Host side in serial mode: J, long K, SE0.
    reg [12:0] hj_cnt, hk_cnt, hse0_cnt;
    reg        h_armed;             // bus has been idle (J) since the repeater started
    reg        h_klong;             // K long enough to be resume signalling
    wire       h_j   = h_dp & ~h_dm;
    wire       h_k   = ~h_dp & h_dm;
    wire       h_se0 = ~h_dp & ~h_dm;

    always @(posedge clk) begin
        if (rst || !hw_en) begin
            hj_cnt   <= 13'd0;
            hk_cnt   <= 13'd0;
            hse0_cnt <= 13'd0;
            h_armed  <= 1'b0;
            h_klong  <= 1'b0;
        end else begin
            if (!h_j)                    hj_cnt <= 13'd0;
            else if (hj_cnt != T_FILT)   hj_cnt <= hj_cnt + 13'd1;
            else begin h_armed <= 1'b1; h_klong <= 1'b0; end

            if (!h_k)                    hk_cnt <= 13'd0;
            else if (hk_cnt != T_KLONG)  hk_cnt <= hk_cnt + 13'd1;
            else                         h_klong <= 1'b1;

            if (!h_se0)                  hse0_cnt <= 13'd0;
            else if (hse0_cnt != T_RSTDET) hse0_cnt <= hse0_cnt + 13'd1;
        end
    end

    // ---- main sequencer ----
    reg [7:0]  empty_cnt;           // device port seen at SE0 for this long while waiting
    reg        hs_blocked;          // negotiation went wrong with this device: stay at full speed
    reg        was_hs;              // suspended from high speed: resume returns to high speed
    reg [3:0]  chirp_n;             // chirps sent to the device (saturating)

    assign h_chirp_k = 1'b1;        // towards the host we only ever chirp K
    assign sus_hs    = was_hs;

    wire hs_ok = HS_ENABLE & dev_hs & ~hs_blocked & ~ls_mode;

    always @(posedge clk) begin
        h_start <= 1'b0;
        d_start <= 1'b0;
        line_q  <= {d_dp, d_dm};
        ng_tmr  <= ng_tmr + 24'd1;

        if (rst) begin
            st         <= ST_RESET;
            tmr        <= 24'd0;
            ng_tmr     <= 24'd0;
            issued     <= 1'b0;
            phy_rst    <= 1'b1;
            rep_en     <= 1'b0;
            hs_en      <= 1'b0;
            ls_mode    <= 1'b0;
            attached   <= 1'b0;
            forget     <= 1'b1;
            dev_hs     <= 1'b0;
            hs_blocked <= 1'b0;
            empty_cnt  <= 8'd0;
            was_hs     <= 1'b0;
            h_chirp_en <= 1'b0;
            d_chirp_en <= 1'b0;
            d_chirp_k  <= 1'b1;
            chirp_n    <= 4'd0;
            h_op       <= OP_WRITE;
            h_addr     <= 6'd0;
            h_wdata    <= 8'd0;
            d_op       <= OP_WRITE;
            d_addr     <= 6'd0;
            d_wdata    <= 8'd0;
        end else if (c_is_cmd) begin
            // issue the command for this state, wait for it, move on
            tmr <= 24'd0;
            if (!issued) begin
                issued <= 1'b1;
                if (c_port_d) begin
                    d_start <= 1'b1; d_op <= c_op; d_addr <= c_addr; d_wdata <= c_data;
                end else begin
                    h_start <= 1'b1; h_op <= c_op; h_addr <= c_addr; h_wdata <= c_data;
                end
            end else if (c_done) begin
                issued <= 1'b0;
                st     <= c_next;
                case (st)
                    ST_SU_HSER:            was_hs <= 1'b1;
                    // also when a reset ends at full speed: the next resume is then
                    // a full-speed one
                    ST_NG_DHS, ST_RS_DHS, ST_NG_FSHSER:  was_hs <= 1'b0;
                    default: ;
                endcase
            end
        end else begin
            tmr <= tmr + 24'd1;
            case (st)
                ST_RESET: begin
                    phy_rst    <= 1'b1;
                    rep_en     <= 1'b0;
                    hs_en      <= 1'b0;
                    attached   <= 1'b0;
                    forget     <= 1'b1;
                    h_chirp_en <= 1'b0;
                    d_chirp_en <= 1'b0;
                    if (tmr == T_PHY_RESET) begin
                        phy_rst <= 1'b0;
                        tmr     <= 24'd0;
                        st      <= ST_BOOT;
                    end
                end

                ST_BOOT: begin
                    if (tmr == T_PHY_BOOT) begin
                        tmr <= 24'd0;
                        st  <= SWAP_EN ? ST_H_SWAP : ST_H_OTG;
                    end
                end

                ST_D_SETTLE:  if (tmr == T_SETTLE) begin tmr <= 24'd0; st <= ST_D_SER;     end
                ST_DL_SETTLE: if (tmr == T_SETTLE) begin tmr <= 24'd0; st <= ST_DL_SER;    end
                ST_PR_SETTLE: if (tmr == T_SETTLE) begin tmr <= 24'd0; st <= ST_PR_SER;    end
                ST_H_SETTLE:  if (tmr == T_SETTLE) begin tmr <= 24'd0; st <= ST_H_SER;     end
                ST_NG_FSSET:  if (tmr == T_SETTLE) begin tmr <= 24'd0; st <= ST_NG_FSDSER; end
                ST_SU_SET:    if (tmr == T_SETTLE) begin tmr <= 24'd0; st <= ST_SU_DSER;   end

                // Debounce: the same single-ended J for T_ATTACH without a break.
                ST_ATTACH: begin
                    attached <= 1'b0;
                    forget   <= 1'b1;
                    rep_en   <= 1'b0;
                    hs_en    <= 1'b0;
                    was_hs   <= 1'b0;
                    // nothing plugged in for 4 us: forget what was learned about the last device
                    if (d_dp | d_dm)                 empty_cnt <= 8'd0;
                    else if (empty_cnt != 8'd255)    empty_cnt <= empty_cnt + 8'd1;
                    else begin
                        dev_hs     <= 1'b0;
                        hs_blocked <= 1'b0;
                    end
                    if (!(d_is_fs | d_is_ls) || line_q != {d_dp, d_dm}) begin
                        tmr <= 24'd0;
                    end else if (tmr == T_ATTACH) begin
                        tmr      <= 24'd0;
                        ls_mode  <= d_is_ls;
                        attached <= 1'b1;
                        if (d_is_ls)                           st <= ST_DL_EXIT;
                        else if (HS_ENABLE && !hs_blocked)     st <= ST_PR_EXIT;
                        else                                   st <= ST_H_ON;
                    end
                end

                // Capability probe: the device is held in reset; a chirp K means it can
                // do high speed.  We do not answer, so it falls back to full speed.
                ST_PR_WAIT: begin
                    if (dev_ch_seen) dev_hs <= 1'b1;
                    if (tmr == T_PROBE) begin
                        tmr <= 24'd0;
                        st  <= ST_PR_END;
                    end
                end

                // Full/low-speed repeater running.
                ST_RUN: begin
                    rep_en <= 1'b1;
                    hs_en  <= 1'b0;
                    forget <= 1'b0;
                    // unplug: the device port is at SE0 and it is not us driving it there
                    // (a forwarded bus reset is SE0 too, but then d_drv is set)
                    if (d_drv | d_dp | d_dm) begin
                        tmr <= 24'd0;
                    end else if (tmr == T_DETACH) begin
                        tmr      <= 24'd0;
                        rep_en   <= 1'b0;
                        attached <= 1'b0;
                        st       <= ST_STOP;
                    end
                    if (hs_ok) begin
                        if (was_hs && h_klong && hse0_cnt == 13'd12) begin
                            // resume from high-speed suspend ends with K -> high-speed idle
                            tmr    <= 24'd0;
                            rep_en <= 1'b0;
                            st     <= ST_RS_STOP;
                        end else if (h_armed && !h_klong && hse0_cnt == T_RSTDET) begin
                            // host reset: try for high speed
                            tmr    <= 24'd0;
                            ng_tmr <= 24'd0;
                            rep_en <= 1'b0;
                            st     <= ST_NG_STOP;
                        end
                    end
                end

                // Let the repeater release both ports before the pins change role.
                ST_STOP:    begin rep_en <= 1'b0; if (tmr == 24'd15) begin tmr <= 24'd0; st <= ST_H_EXIT;   end end
                ST_NG_STOP: begin rep_en <= 1'b0; forget <= 1'b1; if (tmr == 24'd5)  begin tmr <= 24'd0; st <= ST_NG_HEXIT; end end
                ST_RS_STOP: begin rep_en <= 1'b0; if (tmr == 24'd3)  begin tmr <= 24'd0; st <= ST_RS_HEXIT; end end

                // Our chirp K to the host.
                ST_NG_UCH: begin
                    h_chirp_en <= 1'b1;
                    if (tmr == T_UCH) begin
                        h_chirp_en <= 1'b0;
                        tmr        <= 24'd0;
                        st         <= ST_NG_WAIT;
                    end
                end

                // Did the host chirp back?
                ST_NG_WAIT: begin
                    h_chirp_en <= 1'b0;
                    if (host_hs) begin
                        tmr <= 24'd0;
                        st  <= ST_NG_HHS;
                    end else if (tmr == T_WTHS) begin
                        tmr <= 24'd0;
                        st  <= ST_NG_FSH;
                    end
                end

                // Host is at high speed.  Wait for the device to finish its own chirp K.
                ST_NG_DWAIT: begin
                    chirp_n   <= 4'd0;
                    d_chirp_k <= 1'b1;
                    if (dev_ch_end) begin
                        tmr <= 24'd0;
                        st  <= ST_NG_DCH;
                    end else if ((ng_tmr >= T_DEVCH && !dev_ch_seen) || ng_tmr >= T_NGMAX) begin
                        // the device did not chirp this time (or never stopped): host
                        // and device would disagree about the speed.  Drop off the bus
                        // and start over at full speed.
                        hs_blocked <= 1'b1;
                        tmr        <= 24'd0;
                        st         <= ST_HD_HOFF;
                    end
                end

                // Answer the device: K-J-K-J... until the host stops chirping.
                ST_NG_DCH: begin
                    d_chirp_en <= 1'b1;
                    if (tmr == T_CHIRP) begin
                        tmr       <= 24'd0;
                        d_chirp_k <= ~d_chirp_k;
                        if (chirp_n != 4'd15) chirp_n <= chirp_n + 4'd1;
                    end
                    if (h_quiet && chirp_n >= 4'd8) begin
                        d_chirp_en <= 1'b0;
                        tmr        <= 24'd0;
                        st         <= ST_NG_DCHEND;
                    end else if (ng_tmr >= T_NGMAX) begin
                        // the host never went quiet: give up and start over
                        d_chirp_en <= 1'b0;
                        hs_blocked <= 1'b1;
                        tmr        <= 24'd0;
                        st         <= ST_HD_HOFF;
                    end
                end

                ST_NG_DCHEND: begin
                    d_chirp_en <= 1'b0;
                    if (tmr == 24'd5) begin tmr <= 24'd0; st <= ST_NG_DHS; end
                end

                // High speed running.
                ST_RUN_HS: begin
                    hs_en  <= 1'b1;
                    rep_en <= 1'b0;
                    forget <= 1'b0;
                    if (h_rx_sop) tmr <= 24'd0;
                    if (d_host_disc) begin
                        hs_en    <= 1'b0;
                        attached <= 1'b0;
                        tmr      <= 24'd0;
                        st       <= ST_HD_HOFF;
                    end else if (tmr == T_HSIDLE) begin
                        hs_en <= 1'b0;
                        tmr   <= 24'd0;
                        st    <= ST_HI_HFS;
                    end
                end

                // Back on full-speed terminations: SE0 is a reset, J is a suspend.
                ST_HI_WAIT: begin
                    hs_en <= 1'b0;
                    if (tmr == T_WTRSTHS) begin
                        tmr <= 24'd0;
                        if (h_ls == LS_SE0) begin
                            ng_tmr <= 24'd0;
                            forget <= 1'b1;
                            st     <= ST_NG_DRST;
                        end else begin
                            st     <= ST_SU_DFS;
                        end
                    end
                end

                default: begin
                    st <= ST_RESET;
                end
            endcase
        end
    end
endmodule

`default_nettype wire
