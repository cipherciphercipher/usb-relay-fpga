// usb_relay_core.v
//
// USB relay: host (PC) <-> PHY H <-> FPGA <-> PHY D <-> device (mouse, hub, ...).
//
// Technology-independent core.  Two ULPI PHYs, tri-states split into i / o / oe so the
// same file is used for simulation and for the FPGA wrapper.
//
//   clk60     ULPI clock, 60 MHz, common to both PHYs
//   clk_fast  FAST_MULT x 60 MHz, used only to resample the USB lines at full/low speed
//
//   full / low speed   fsls_repeater   line state copied PHY to PHY (serial mode)
//   high speed         hs_channel x 2  bytes copied PHY to PHY (synchronous mode), each on
//                                      the clock edge that samples it
//   relay_ctrl         makes each side present the speed and state of the other
//
// Nothing in here generates, answers or alters a USB packet.  usb_sniffer only listens.

`default_nettype none

module usb_relay_core #(
    parameter integer FAST_MULT   = 4,
    parameter         HS_ENABLE   = 1'b1,
    parameter integer HS_WAIT     = 0,
    parameter [23:0]  T_PHY_RESET = 24'd6000,
    parameter [23:0]  T_PHY_BOOT  = 24'd600000,
    parameter [23:0]  T_SETTLE    = 24'd6000,
    parameter [23:0]  T_ATTACH    = 24'd6000000,
    parameter [23:0]  T_DETACH    = 24'd240,
    parameter [23:0]  T_PROBE     = 24'd720000,
    parameter [23:0]  T_UCH       = 24'd63000,
    parameter [23:0]  T_WTHS      = 24'd150000,
    parameter [23:0]  T_DEVCH     = 24'd480000,
    parameter [23:0]  T_CHIRP     = 24'd2520,
    parameter [23:0]  T_HSIDLE    = 24'd180000,
    parameter [23:0]  T_WTRSTHS   = 24'd12000,
    parameter [7:0]   H_OTG_CTRL  = 8'h00,
    parameter [7:0]   D_OTG_CTRL  = 8'h66,
    parameter         SWAP_DPDM   = 1'b0,           // relay_ctrl: set the PHYs' DP/DM swap bit
    parameter         CLOCK_SUSPEND_M = 1'b1
) (
    input  wire       clk60,
    input  wire       rst60,            // synchronous to clk60
    input  wire       clk_fast,
    input  wire       rst_fast,         // synchronous to clk_fast

    // PHY H: faces the host
    input  wire [7:0] h_data_i,
    output wire [7:0] h_data_o,
    output wire [7:0] h_data_oe,
    input  wire       h_dir,
    input  wire       h_nxt,
    output wire       h_stp,

    // PHY D: faces the device
    input  wire [7:0] d_data_i,
    output wire [7:0] d_data_o,
    output wire [7:0] d_data_oe,
    input  wire       d_dir,
    input  wire       d_nxt,
    output wire       d_stp,

    output wire       phy_rst,          // 1 = hold both PHYs in reset

    // status, for LEDs / debug
    output wire       st_attached,      // device present
    output wire       st_running,       // relay active (any speed)
    output wire       st_low_speed,     // device is low speed
    output wire       st_high_speed,    // relaying at high speed
    output wire       st_dev_hs,        // device is high-speed capable
    output wire [1:0] st_dir,           // full/low speed: 00 idle, 01 host->device, 10 device->host
    output wire [5:0] st_ctrl,
`ifdef DEBUG_LEDS
    output wire [3:0] st_lines,         // serial-mode line state: {device D+, D-, host D+, D-}
`endif
    output wire [7:0] st_drop_down,     // high-speed packets not passed on whole, host -> device
    output wire [7:0] st_drop_up,       //                                   device -> host

    // report parser (usb_parser.v): watches the packets above, never drives anything
    output wire         p_rpt_byte,     // live report byte (payload only)
    output wire [7:0]   p_rpt_data,
    output wire [5:0]   p_rpt_idx,
    output wire [1:0]   p_rpt_kind,     // 1 keyboard, 2 mouse, 3 other HID
    output wire [2:0]   p_rpt_slot,
    output wire         p_rpt_end,      // end of that report packet
    output wire         p_rpt_ok,       //   CRC good and not a repeat
    output wire [6:0]   p_rpt_len,
    output wire [127:0] p_mouse_rpt,    // last good mouse report, byte 0 in [7:0]
    output wire [6:0]   p_mouse_len,
    output wire [15:0]  p_mouse_cnt,
    output wire [127:0] p_kbd_rpt,      // last good keyboard report
    output wire [6:0]   p_kbd_len,
    output wire [15:0]  p_kbd_cnt,
    output wire [191:0] p_ep_table,     // 8 x 24 bits, see usb_parser
    output wire [39:0]  p_stats,        // {FIFO overflow, NAKs[6:0], repeats[7:0], bad[7:0], packets[15:0]}
    output wire         p_desc_valid,   // strobe: p_mouse_map was (re)written
    output wire [53:0]  p_mouse_map,    // mouse report layout from its HID report descriptor,
                                        //   see usb_sniffer
    output wire         p_desc_k_valid, // the same for the keyboard
    output wire [47:0]  p_kbd_map,
    output wire [6:0]   p_pan_map,      // {byte[5:0], present}: the mouse's horizontal scroll field

    // adding input (hid_add_input.v; bit layouts there).  Tie a_cmd to 0 for a relay
    // that changes nothing.
    input  wire [100:0] a_cmd,
    output wire [29:0]  a_stat,
    // high-speed reports as the host gets them, for the report stream (app_stream.v):
    // x_ev as in hid_add_input.v, x_data the byte that goes with its "byte" bit
    output wire [52:0]  x_ev,
    output wire [7:0]   x_data
);
    // ---- port H ----
    wire        h_start, h_done, h_busy, h_serial;
    wire [1:0]  h_op;
    wire [5:0]  h_addr;
    wire [7:0]  h_wdata;
    wire [1:0]  h_ls;
    wire        h_host_disc;
    wire        h_rx_sop, h_rxn_sop, h_rxn_valid, h_rxn_eop, h_rxn_err;
    wire [7:0]  h_rxn_data;
    wire        h_tx_start, h_tx_avail, h_tx_abort, h_tx_req, h_tx_pop, h_tx_done, h_tx_fail;
    wire [3:0]  h_tx_pid;
    wire [7:0]  h_tx_data;
    wire        h_chirp_en, h_chirp_k;
    wire        h_ser_en, h_ser_dat, h_ser_se0, h_rx_dp, h_rx_dm, h_rx_rcv;

    // ---- port D ----
    wire        d_start, d_done, d_busy, d_serial;
    wire [1:0]  d_op;
    wire [5:0]  d_addr;
    wire [7:0]  d_wdata;
    wire [1:0]  d_ls;
    wire        d_host_disc;
    wire        d_rx_sop, d_rxn_sop, d_rxn_valid, d_rxn_eop, d_rxn_err;
    wire [7:0]  d_rxn_data;
    wire        d_tx_start, d_tx_avail, d_tx_abort, d_tx_req, d_tx_pop, d_tx_done, d_tx_fail;
    wire [3:0]  d_tx_pid;
    wire [7:0]  d_tx_data;
    wire        d_chirp_en, d_chirp_k;
    wire        d_ser_en, d_ser_dat, d_ser_se0, d_rx_dp, d_rx_dm, d_rx_rcv;

    wire        rep_en, ls_mode, hs_en, forget, sus_hs;

    ulpi_port #(.CLOCK_SUSPEND_M(CLOCK_SUSPEND_M)) u_port_h (
        .clk(clk60), .rst(rst60 | phy_rst),
        .data_i(h_data_i), .data_o(h_data_o), .data_oe(h_data_oe),
        .dir(h_dir), .nxt(h_nxt), .stp(h_stp),
        .cmd_start(h_start), .cmd_op(h_op), .cmd_addr(h_addr), .cmd_wdata(h_wdata),
        .cmd_busy(h_busy), .cmd_done(h_done),
        .serial(h_serial),
        .ser_tx_en(h_ser_en), .ser_tx_dat(h_ser_dat), .ser_tx_se0(h_ser_se0),
        .ser_rx_dp(h_rx_dp), .ser_rx_dm(h_rx_dm), .ser_rx_rcv(h_rx_rcv),
        .linestate(h_ls), .host_disc(h_host_disc),
        .rxn_sop(h_rxn_sop), .rxn_valid(h_rxn_valid), .rxn_data(h_rxn_data),
        .rxn_eop(h_rxn_eop), .rxn_err(h_rxn_err), .rx_sop(h_rx_sop),
        .tx_start(h_tx_start), .tx_pid(h_tx_pid), .tx_data(h_tx_data),
        .tx_avail(h_tx_avail), .tx_abort(h_tx_abort),
        .tx_req(h_tx_req), .tx_pop(h_tx_pop), .tx_done(h_tx_done), .tx_fail(h_tx_fail),
        .chirp_en(h_chirp_en), .chirp_k(h_chirp_k)
    );

    ulpi_port #(.CLOCK_SUSPEND_M(CLOCK_SUSPEND_M)) u_port_d (
        .clk(clk60), .rst(rst60 | phy_rst),
        .data_i(d_data_i), .data_o(d_data_o), .data_oe(d_data_oe),
        .dir(d_dir), .nxt(d_nxt), .stp(d_stp),
        .cmd_start(d_start), .cmd_op(d_op), .cmd_addr(d_addr), .cmd_wdata(d_wdata),
        .cmd_busy(d_busy), .cmd_done(d_done),
        .serial(d_serial),
        .ser_tx_en(d_ser_en), .ser_tx_dat(d_ser_dat), .ser_tx_se0(d_ser_se0),
        .ser_rx_dp(d_rx_dp), .ser_rx_dm(d_rx_dm), .ser_rx_rcv(d_rx_rcv),
        .linestate(d_ls), .host_disc(d_host_disc),
        .rxn_sop(d_rxn_sop), .rxn_valid(d_rxn_valid), .rxn_data(d_rxn_data),
        .rxn_eop(d_rxn_eop), .rxn_err(d_rxn_err), .rx_sop(d_rx_sop),
        .tx_start(d_tx_start), .tx_pid(d_tx_pid), .tx_data(d_tx_data),
        .tx_avail(d_tx_avail), .tx_abort(d_tx_abort),
        .tx_req(d_tx_req), .tx_pop(d_tx_pop), .tx_done(d_tx_done), .tx_fail(d_tx_fail),
        .chirp_en(d_chirp_en), .chirp_k(d_chirp_k)
    );

    relay_ctrl #(
        .HS_ENABLE(HS_ENABLE),
        .T_PHY_RESET(T_PHY_RESET), .T_PHY_BOOT(T_PHY_BOOT), .T_SETTLE(T_SETTLE),
        .T_ATTACH(T_ATTACH), .T_DETACH(T_DETACH), .T_PROBE(T_PROBE), .T_UCH(T_UCH),
        .T_WTHS(T_WTHS), .T_DEVCH(T_DEVCH), .T_CHIRP(T_CHIRP), .T_HSIDLE(T_HSIDLE),
        .T_WTRSTHS(T_WTRSTHS),
        .H_OTG_CTRL(H_OTG_CTRL), .D_OTG_CTRL(D_OTG_CTRL), .SWAP_DPDM(SWAP_DPDM)
    ) u_ctrl (
        .clk(clk60), .rst(rst60),
        .phy_rst(phy_rst),
        .h_start(h_start), .h_op(h_op), .h_addr(h_addr), .h_wdata(h_wdata), .h_done(h_done),
        .h_ls(h_ls), .h_rx_sop(h_rx_sop), .h_chirp_en(h_chirp_en), .h_chirp_k(h_chirp_k),
        .h_dp_a(h_rx_dp), .h_dm_a(h_rx_dm),
        .d_start(d_start), .d_op(d_op), .d_addr(d_addr), .d_wdata(d_wdata), .d_done(d_done),
        .d_ls(d_ls), .d_host_disc(d_host_disc), .d_chirp_en(d_chirp_en), .d_chirp_k(d_chirp_k),
        .d_dp_a(d_rx_dp), .d_dm_a(d_rx_dm), .d_driving_a(d_ser_en),
        .rep_en(rep_en), .ls_mode(ls_mode), .hs_en(hs_en),
        .attached(st_attached), .dev_hs(st_dev_hs), .forget(forget), .sus_hs(sus_hs),
        .dbg_state(st_ctrl)
    );
`ifdef DEBUG_LEDS
    assign st_lines = {d_rx_dp, d_rx_dm, h_rx_dp, h_rx_dm};
`endif

    // full / low speed
    wire [151:0] fs_cfg;
    wire [2:0]   fs_ev;
    wire         fs_tap_dat, fs_tap_se0;
    wire         fs_use, fs_dat, fs_se0;
    fsls_repeater #(.FAST_MULT(FAST_MULT)) u_rep (
        .clk(clk_fast), .rst(rst_fast),
        .en_a(rep_en), .ls_a(ls_mode),
        .h_rx_dp(h_rx_dp), .h_rx_dm(h_rx_dm), .h_rx_rcv(h_rx_rcv),
        .h_tx_en(h_ser_en), .h_tx_dat(h_ser_dat), .h_tx_se0(h_ser_se0),
        .d_rx_dp(d_rx_dp), .d_rx_dm(d_rx_dm), .d_rx_rcv(d_rx_rcv),
        .d_tx_en(d_ser_en), .d_tx_dat(d_ser_dat), .d_tx_se0(d_ser_se0),
        .state(st_dir),
        .add_use(fs_use), .add_dat(fs_dat), .add_se0(fs_se0),
        .tap_dat(fs_tap_dat), .tap_se0(fs_tap_se0)
    );
    // d_ser_dat / d_ser_se0 are the repeater's copy of the host's line
    fsls_add u_fs_add (
        .clk(clk60), .rst(rst60 | ~rep_en), .ls(ls_mode),
        .st_down(st_dir[0]), .st_up(st_dir[1]),
        .h_dat(d_ser_dat), .h_se0(d_ser_se0), .d_dat(fs_tap_dat), .d_se0(fs_tap_se0),
        .cfg(fs_cfg), .ev(fs_ev),
        .use_o(fs_use), .o_dat(fs_dat), .o_se0(fs_se0)
    );

    // high speed: host -> device
    hs_channel #(.WAIT(HS_WAIT)) u_hs_down (
        .clk(clk60), .rst(rst60), .en(hs_en),
        .s_sop(h_add_sop), .s_valid(h_rxn_valid), .s_data(h_add_data), .s_eop(h_rxn_eop), .s_err(h_rxn_err),
        .t_start(d_tx_start), .t_pid(d_tx_pid), .t_data(d_tx_data), .t_avail(d_tx_avail),
        .t_abort(d_tx_abort), .t_req(d_tx_req), .t_pop(d_tx_pop), .t_done(d_tx_done), .t_fail(d_tx_fail),
        .n_dropped(st_drop_down)
    );

    // adding input: device -> host reports are changed in place when there is something
    // to add, and a report is made when the device has none; the host -> device stream
    // loses the ACKs of made reports.  With nothing to add, both streams are the PHYs'
    // own, in the same clock.
    //
    // The device -> host stream goes through two registers on the way, one in front of
    // the rewrite (inside hid_add_input) and one behind it (two 60 MHz clocks, 16
    // high-speed bit times): the rewrite adds to the report bytes as they pass, and
    // that does not fit in the same clock as the PHY in front of it and the channel
    // behind it.
    wire [7:0] d_add_data, h_add_data;
    wire       d_add_sop, d_add_valid, d_add_eop, d_add_err, h_add_sop;
    reg  [7:0] db_data;
    reg        db_sop, db_valid, db_eop, db_err;
    always @(posedge clk60) begin
        db_data <= d_add_data;
        if (rst60) begin
            {db_sop, db_valid, db_eop, db_err} <= 4'd0;
        end else begin
            {db_sop, db_valid, db_eop, db_err} <= {d_add_sop, d_add_valid, d_add_eop, d_add_err};
        end
    end
    wire [2:0] use_m_slot, use_k_slot;      // endpoint-table entries input is added to
    hid_add_input u_add (
        .clk(clk60), .rst(rst60), .clear(forget), .hs_en(hs_en), .fs_off(sus_hs),
        .a_cmd(a_cmd), .a_stat(a_stat), .x_ev(x_ev),
        .use_m_slot(use_m_slot), .use_k_slot(use_k_slot),
        .mouse_rpt(p_mouse_rpt), .ep_table(p_ep_table),
        .desc_valid(p_desc_valid), .mouse_map(p_mouse_map), .pan_map(p_pan_map),
        .desc_k_valid(p_desc_k_valid), .kbd_map(p_kbd_map),
        .rpt_end(p_rpt_end), .rpt_ok(p_rpt_ok), .rpt_slot(p_rpt_slot),
        .h_sop(h_rxn_sop), .h_valid(h_rxn_valid), .h_data(h_rxn_data),
        .d_sop(d_rxn_sop), .d_valid(d_rxn_valid), .d_data(d_rxn_data),
        .d_eop(d_rxn_eop), .d_err(d_rxn_err),
        .d_sop_o(d_add_sop), .d_valid_o(d_add_valid), .d_data_o(d_add_data),
        .d_eop_o(d_add_eop), .d_err_o(d_add_err),
        .h_sop_o(h_add_sop), .h_data_o(h_add_data),
        .mouse_len(p_mouse_len), .fs_cfg(fs_cfg), .fs_ev(fs_ev)
    );

    assign x_data = db_data;

    // high speed: device -> host
    hs_channel #(.WAIT(HS_WAIT)) u_hs_up (
        .clk(clk60), .rst(rst60), .en(hs_en),
        .s_sop(db_sop), .s_valid(db_valid), .s_data(db_data), .s_eop(db_eop), .s_err(db_err),
        .t_start(h_tx_start), .t_pid(h_tx_pid), .t_data(h_tx_data), .t_avail(h_tx_avail),
        .t_abort(h_tx_abort), .t_req(h_tx_req), .t_pop(h_tx_pop), .t_done(h_tx_done), .t_fail(h_tx_fail),
        .n_dropped(st_drop_up)
    );

    // report parser: a read-only tap on both speeds' data paths
    wire [15:0] p_n_pkt;
    wire [7:0]  p_n_bad, p_n_repeat, p_n_nak;
    wire        p_ovf;
    usb_sniffer #(.FAST_MULT(FAST_MULT)) u_sniff (
        .clk60(clk60), .rst60(rst60), .clk_fast(clk_fast), .rst_fast(rst_fast),
        .rep_en(rep_en), .ls_mode(ls_mode), .hs_en(hs_en), .forget(forget),
        .d_ser_en(d_ser_en), .d_ser_dat(d_ser_dat), .d_ser_se0(d_ser_se0),
        .h_ser_en(h_ser_en), .h_ser_dat(fs_tap_dat), .h_ser_se0(fs_tap_se0),
        .h_rxn_sop(h_rxn_sop), .h_rxn_valid(h_rxn_valid), .h_rxn_data(h_rxn_data),
        .h_rxn_eop(h_rxn_eop), .h_rxn_err(h_rxn_err),
        .d_rxn_sop(d_rxn_sop), .d_rxn_valid(d_rxn_valid), .d_rxn_data(d_rxn_data),
        .d_rxn_eop(d_rxn_eop), .d_rxn_err(d_rxn_err),
        .rpt_byte(p_rpt_byte), .rpt_data(p_rpt_data), .rpt_idx(p_rpt_idx), .rpt_kind(p_rpt_kind),
        .rpt_slot(p_rpt_slot), .rpt_end(p_rpt_end), .rpt_ok(p_rpt_ok), .rpt_len(p_rpt_len),
        .mouse_rpt(p_mouse_rpt), .mouse_len(p_mouse_len), .mouse_cnt(p_mouse_cnt), .mouse_slot(),
        .kbd_rpt(p_kbd_rpt), .kbd_len(p_kbd_len), .kbd_cnt(p_kbd_cnt), .kbd_slot(),
        .ep_table(p_ep_table),
        .n_pkt(p_n_pkt), .n_bad(p_n_bad), .n_repeat(p_n_repeat), .n_nak(p_n_nak), .fifo_ovf(p_ovf),
        .desc_valid(p_desc_valid), .mouse_map(p_mouse_map), .pan_map(p_pan_map),
        .desc_k_valid(p_desc_k_valid), .kbd_map(p_kbd_map),
        .sel_m_slot(use_m_slot), .sel_k_slot(use_k_slot)
    );
    assign p_stats = {p_ovf, p_n_nak[6:0], p_n_repeat, p_n_bad, p_n_pkt};

    assign st_running    = rep_en | hs_en;
    assign st_low_speed  = ls_mode;
    assign st_high_speed = hs_en;
endmodule

`default_nettype wire
