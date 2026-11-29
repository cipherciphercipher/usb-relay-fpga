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
//   high speed         hs_channel x 2  bytes copied PHY to PHY (synchronous mode)
//   relay_ctrl         makes each side present the speed and state of the other
//
// Nothing in here generates, answers or alters a USB packet.

`default_nettype none

module usb_relay_core #(
    parameter integer FAST_MULT   = 4,
    parameter         HS_ENABLE   = 1'b1,
    parameter integer HS_CUSHION  = 2,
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
    output wire [7:0] st_drop_down,     // high-speed packets not forwarded, host -> device
    output wire [7:0] st_drop_up        //                                   device -> host
);
    // ---- port H ----
    wire        h_start, h_done, h_busy, h_serial;
    wire [1:0]  h_op;
    wire [5:0]  h_addr;
    wire [7:0]  h_wdata;
    wire [1:0]  h_ls;
    wire        h_host_disc;
    wire        h_rx_sop, h_rx_valid, h_rx_eop, h_rx_err;
    wire [7:0]  h_rx_data;
    wire        h_tx_start, h_tx_avail, h_tx_abort, h_tx_pop, h_tx_done, h_tx_fail;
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
    wire        d_rx_sop, d_rx_valid, d_rx_eop, d_rx_err;
    wire [7:0]  d_rx_data;
    wire        d_tx_start, d_tx_avail, d_tx_abort, d_tx_pop, d_tx_done, d_tx_fail;
    wire [3:0]  d_tx_pid;
    wire [7:0]  d_tx_data;
    wire        d_chirp_en, d_chirp_k;
    wire        d_ser_en, d_ser_dat, d_ser_se0, d_rx_dp, d_rx_dm, d_rx_rcv;

    wire        rep_en, ls_mode, hs_en;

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
        .rx_sop(h_rx_sop), .rx_valid(h_rx_valid), .rx_data(h_rx_data),
        .rx_eop(h_rx_eop), .rx_err(h_rx_err),
        .tx_start(h_tx_start), .tx_pid(h_tx_pid), .tx_data(h_tx_data),
        .tx_avail(h_tx_avail), .tx_abort(h_tx_abort),
        .tx_pop(h_tx_pop), .tx_done(h_tx_done), .tx_fail(h_tx_fail),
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
        .rx_sop(d_rx_sop), .rx_valid(d_rx_valid), .rx_data(d_rx_data),
        .rx_eop(d_rx_eop), .rx_err(d_rx_err),
        .tx_start(d_tx_start), .tx_pid(d_tx_pid), .tx_data(d_tx_data),
        .tx_avail(d_tx_avail), .tx_abort(d_tx_abort),
        .tx_pop(d_tx_pop), .tx_done(d_tx_done), .tx_fail(d_tx_fail),
        .chirp_en(d_chirp_en), .chirp_k(d_chirp_k)
    );

    relay_ctrl #(
        .HS_ENABLE(HS_ENABLE),
        .T_PHY_RESET(T_PHY_RESET), .T_PHY_BOOT(T_PHY_BOOT), .T_SETTLE(T_SETTLE),
        .T_ATTACH(T_ATTACH), .T_DETACH(T_DETACH), .T_PROBE(T_PROBE), .T_UCH(T_UCH),
        .T_WTHS(T_WTHS), .T_DEVCH(T_DEVCH), .T_CHIRP(T_CHIRP), .T_HSIDLE(T_HSIDLE),
        .T_WTRSTHS(T_WTRSTHS),
        .H_OTG_CTRL(H_OTG_CTRL), .D_OTG_CTRL(D_OTG_CTRL)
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
        .attached(st_attached), .dev_hs(st_dev_hs), .dbg_state(st_ctrl)
    );

    // full / low speed
    fsls_repeater #(.FAST_MULT(FAST_MULT)) u_rep (
        .clk(clk_fast), .rst(rst_fast),
        .en_a(rep_en), .ls_a(ls_mode),
        .h_rx_dp(h_rx_dp), .h_rx_dm(h_rx_dm), .h_rx_rcv(h_rx_rcv),
        .h_tx_en(h_ser_en), .h_tx_dat(h_ser_dat), .h_tx_se0(h_ser_se0),
        .d_rx_dp(d_rx_dp), .d_rx_dm(d_rx_dm), .d_rx_rcv(d_rx_rcv),
        .d_tx_en(d_ser_en), .d_tx_dat(d_ser_dat), .d_tx_se0(d_ser_se0),
        .state(st_dir)
    );

    // high speed: host -> device
    hs_channel #(.CUSHION(HS_CUSHION)) u_hs_down (
        .clk(clk60), .rst(rst60), .en(hs_en),
        .s_sop(h_rx_sop), .s_valid(h_rx_valid), .s_data(h_rx_data), .s_eop(h_rx_eop), .s_err(h_rx_err),
        .t_start(d_tx_start), .t_pid(d_tx_pid), .t_data(d_tx_data), .t_avail(d_tx_avail),
        .t_abort(d_tx_abort), .t_pop(d_tx_pop), .t_done(d_tx_done), .t_fail(d_tx_fail),
        .n_dropped(st_drop_down)
    );

    // high speed: device -> host
    hs_channel #(.CUSHION(HS_CUSHION)) u_hs_up (
        .clk(clk60), .rst(rst60), .en(hs_en),
        .s_sop(d_rx_sop), .s_valid(d_rx_valid), .s_data(d_rx_data), .s_eop(d_rx_eop), .s_err(d_rx_err),
        .t_start(h_tx_start), .t_pid(h_tx_pid), .t_data(h_tx_data), .t_avail(h_tx_avail),
        .t_abort(h_tx_abort), .t_pop(h_tx_pop), .t_done(h_tx_done), .t_fail(h_tx_fail),
        .n_dropped(st_drop_up)
    );

    assign st_running    = rep_en | hs_en;
    assign st_low_speed  = ls_mode;
    assign st_high_speed = hs_en;
endmodule

`default_nettype wire
