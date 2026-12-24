// km_cmd.v  -  MAKCU- and Medius-compatible command decoder for the adding-input lane.
//
// One byte stream in (PC to FPGA), one byte stream out (FPGA to PC). Three formats are
// told apart by their first byte and may be mixed on the same stream:
//
//   MAKCU text     km.move(10,-5)  .move(1,1,)  move(1,1)  - a command ends at ')';
//                  CR, LF and spaces between commands are ignored.
//   MAKCU binary   DE AD <len LE16> <payload>  - the baud frame (payload A5 + baud LE32)
//                  is handled by the serial port.  The port tells the decoder the rate it
//                  switched to on link_baud, and that is what km.baud() reads back.  A DE
//                  AD frame reaching the decoder here is consumed with no effect.
//   Medius binary  A5 <type> <seq> <len LE16> <payload> <crc16 LE>  (CRC-16/CCITT-FALSE
//                  over type..payload). Frames with a bad CRC are dropped.
//
// What the decoder does with a command is turned into four outputs for the adding-input
// engine (docs/ADDING-INPUT-DESIGN.md, sections 2 to 6), which is not built yet:
//
//   mv_*     relative motion events (x/y, wheel, pan, or "discard pending motion"),
//            valid/ready handshake
//   key_*    keyboard and media key events (press, soft release, forced release,
//            block on/off, release all), valid/ready handshake
//   btn_*    added button state and button blocks, as levels
//   axis_lock  axis blocks per direction, as levels
//
// and it needs from the report parser (also not built yet) only phys_btn (the buttons
// the real mouse reports right now), dev_attached and add_moving. These are inputs so
// the decoder can be tested on its own. docs/KM-COMMANDS.md lists every command.

`default_nettype none

module km_cmd #(
    parameter integer T_US       = 60,      // clock cycles per microsecond (60 MHz)
    parameter integer US_PER_MS  = 1000,    // microseconds per millisecond (smaller in tests)
    parameter integer SILENCE_MS = 1000,    // Medius: release everything after this much silence
    parameter integer TYPE_MS    = 5,       // km.string: key held this long, then this long up
    parameter         MEDIUS     = 1,       // 0 = leave the Medius binary format out: an A5
                                            // is skipped like any other byte that starts nothing
    parameter integer BAUD_RESET = 115200   // km.baud() value held at reset
) (
    input  wire        clk,
    input  wire        rst,

    input  wire [7:0]  rx_data,
    input  wire        rx_valid,
    output wire        rx_ready,

    output reg  [7:0]  tx_data,
    output reg         tx_valid,
    input  wire        tx_ready,

    output reg         mv_valid,
    input  wire        mv_ready,
    output reg  [1:0]  mv_kind,     // 0 x/y, 1 wheel (mv_x), 2 pan (mv_x), 3 discard pending
    output reg         mv_now,      // emit on the next report, do not spread
    output reg  [15:0] mv_x,        // signed
    output reg  [15:0] mv_y,        // signed

    output reg  [4:0]  btn_force_on,   // added press: L R M S1 S2
    output reg  [4:0]  btn_force_off,  // forced release, masks a physical press too
    output reg  [4:0]  btn_lock,       // physical button blocked
    output reg  [5:0]  axis_lock,      // physical motion blocked: mw- mw+ my- my+ mx- mx+

    output reg         key_valid,
    input  wire        key_ready,
    output reg  [1:0]  key_class,      // 1 keyboard (HID page 7), 2 media (consumer page)
    output reg  [15:0] key_usage,
    output reg  [2:0]  key_action,     // 0 soft release, 1 press, 2 forced release,
                                       // 3 block on, 4 block off, 5 release all presses,
                                       // 6 clear all blocks

    input  wire [4:0]  phys_btn,
    input  wire        dev_attached,
    input  wire        add_moving,

    // the serial port's current line rate, for km.baud() (uart_link drives these)
    input  wire        link_baud_set,     // one-clock pulse: the rate just changed
    input  wire [31:0] link_baud,         // the rate now in use, bit/s

    // curve renderer (curve_render.v)
    output reg  [15:0] mv_spread,      // with an x/y mv event: spread it over this many
                                       // milliseconds along a straight line; 0 = at once
    output reg         mv_us,          // mv_spread is in microseconds (km.step)
    output reg         mv_empty,       // with a spread move of (0, 0): a report with no
                                       // movement at its end (km.step(dt_us, 0, 0))
    output reg         cv_we,          // km.curve(index, dt_us, dx, dy): write one step
    output reg  [10:0] cv_addr,
    output reg  [35:0] cv_data,        // {dt[11:0], dx[11:0], dy[11:0]}
    output reg         play_go,        // km.play(first, count): play stored steps
    output reg  [10:0] play_addr,
    output reg  [11:0] play_cnt,
    output reg         play_stop,      // km.stop()
    input  wire        play_busy,      // km.play() answers 1 while something is playing

    // which device and endpoint to add input to (several can sit behind a hub)
    input  wire [191:0] ep_table,      // usb_parser: 8 entries of 24 bits
    output reg  [3:0]  sel_m,          // {chosen, entry}: mouse reports to change
    output reg  [3:0]  sel_k,          //   and keyboard reports.  Not chosen = first found
    input  wire        sel_set,        // the same choice of mouse, made on the app0 lane
    input  wire [3:0]  sel_val,
    output wire        rx_idle         // between commands: the next byte starts one
);

// ---- BEGIN GENERATED by sim/gen_km_names.py, do not edit ----
localparam [6:0] C_UNKNOWN = 7'd0;
localparam [6:0] C_NOTYET = 7'd1;
localparam [6:0] C_VERSION = 7'd2;
localparam [6:0] C_ECHO = 7'd3;
localparam [6:0] C_APIVER = 7'd4;
localparam [6:0] C_BUTTON = 7'd5;
localparam [6:0] C_CLICK = 7'd6;
localparam [6:0] C_MOVE = 7'd7;
localparam [6:0] C_MOVENOW = 7'd8;
localparam [6:0] C_WHEEL = 7'd9;
localparam [6:0] C_PAN = 7'd10;
localparam [6:0] C_MO = 7'd11;
localparam [6:0] C_MOVETO = 7'd12;
localparam [6:0] C_GETPOS = 7'd13;
localparam [6:0] C_SCREEN = 7'd14;
localparam [6:0] C_SILENT = 7'd15;
localparam [6:0] C_MOVING = 7'd16;
localparam [6:0] C_LOCK = 7'd17;
localparam [6:0] C_MOVEMASK = 7'd18;
localparam [6:0] C_WHEELMASK = 7'd19;
localparam [6:0] C_BUTTONS = 7'd20;
localparam [6:0] C_BAUD = 7'd21;
localparam [6:0] C_AUTOREL = 7'd22;
localparam [6:0] C_HEARTBEAT = 7'd23;
localparam [6:0] C_DOWN = 7'd24;
localparam [6:0] C_UP = 7'd25;
localparam [6:0] C_PRESS = 7'd26;
localparam [6:0] C_INIT = 7'd27;
localparam [6:0] C_ISDOWN = 7'd28;
localparam [6:0] C_MULTIDOWN = 7'd29;
localparam [6:0] C_MULTIUP = 7'd30;
localparam [6:0] C_MULTIPRESS = 7'd31;
localparam [6:0] C_STRING = 7'd32;
localparam [6:0] C_MASK = 7'd33;
localparam [6:0] C_CURVE = 7'd34;
localparam [6:0] C_PLAY = 7'd35;
localparam [6:0] C_STOP = 7'd36;
localparam [6:0] C_EP = 7'd37;
localparam [6:0] C_USE = 7'd38;
localparam [6:0] C_STEP = 7'd39;
function [11:0] km_lookup;   // {cmd[6:0], sub[4:0]} from a name hash
    input [31:0] h;
    begin
        case (h)
        32'he7f56538: km_lookup = {C_APIVER, 5'd0};   // api_version
        32'h1e1c6963: km_lookup = {C_AUTOREL, 5'd0};   // autorelease
        32'h7c6df006: km_lookup = {C_NOTYET, 5'd0};   // axis
        32'h7c704637: km_lookup = {C_BAUD, 5'd0};   // baud
        32'ha7537f20: km_lookup = {C_BUTTONS, 5'd0};   // buttons
        32'h5b3e1e2f: km_lookup = {C_NOTYET, 5'd0};   // bypass
        32'hf2bd05e6: km_lookup = {C_NOTYET, 5'd0};   // catch_ml
        32'hf2bd05e7: km_lookup = {C_NOTYET, 5'd0};   // catch_mm
        32'hf2bd05f8: km_lookup = {C_NOTYET, 5'd0};   // catch_mr
        32'h4a5dc528: km_lookup = {C_NOTYET, 5'd0};   // catch_ms1
        32'h4a5dc52b: km_lookup = {C_NOTYET, 5'd0};   // catch_ms2
        32'h0a8b6cab: km_lookup = {C_CLICK, 5'd0};   // click
        32'h417d4a59: km_lookup = {C_NOTYET, 5'd0};   // controller
        32'h1ee360a9: km_lookup = {C_NOTYET, 5'd0};   // controller_axes
        32'hd9b6ae23: km_lookup = {C_NOTYET, 5'd0};   // controller_buttons
        32'hfb66b2ff: km_lookup = {C_NOTYET, 5'd0};   // controller_clear
        32'h1ee532b2: km_lookup = {C_NOTYET, 5'd0};   // controller_mask
        32'hc82382d3: km_lookup = {C_NOTYET, 5'd0};   // controller_physical
        32'hfc7b0291: km_lookup = {C_NOTYET, 5'd0};   // controller_state
        32'h0a8f1872: km_lookup = {C_CURVE, 5'd0};   // curve
        32'h42d9933d: km_lookup = {C_NOTYET, 5'd0};   // device
        32'ha7907691: km_lookup = {C_MASK, 5'd0};   // disable
        32'h7c6b0637: km_lookup = {C_DOWN, 5'd0};   // down
        32'h7c6b6fa4: km_lookup = {C_ECHO, 5'd0};   // echo
        32'h00596db0: km_lookup = {C_EP, 5'd0};   // ep
        32'h0a30cd6f: km_lookup = {C_NOTYET, 5'd0};   // fault
        32'h529ea3df: km_lookup = {C_GETPOS, 5'd0};   // getpos
        32'h216b1f5d: km_lookup = {C_HEARTBEAT, 5'd0};   // heartbeat
        32'h7c715c94: km_lookup = {C_NOTYET, 5'd0};   // help
        32'h00596f1e: km_lookup = {C_NOTYET, 5'd0};   // hs
        32'h7c71b3eb: km_lookup = {C_NOTYET, 5'd0};   // info
        32'h7c71b41f: km_lookup = {C_INIT, 5'd0};   // init
        32'h297a10b0: km_lookup = {C_NOTYET, 5'd0};   // invert_x
        32'h297a10b1: km_lookup = {C_NOTYET, 5'd0};   // invert_y
        32'h621ec5cd: km_lookup = {C_ISDOWN, 5'd0};   // isdown
        32'h08245e68: km_lookup = {C_NOTYET, 5'd0};   // keyboard
        32'h7c751301: km_lookup = {C_NOTYET, 5'd0};   // keys
        32'h0b874068: km_lookup = {C_NOTYET, 5'd0};   // led
        32'h7c6f4dde: km_lookup = {C_BUTTON, 5'd0};   // left
        32'h3f2d1155: km_lookup = {C_LOCK, 5'd0};   // left_mask
        32'hed9ea6d0: km_lookup = {C_LOCK, 5'd0};   // lock_ml
        32'hed9ea6d1: km_lookup = {C_LOCK, 5'd2};   // lock_mm
        32'hed9ea6ce: km_lookup = {C_LOCK, 5'd1};   // lock_mr
        32'ha173809e: km_lookup = {C_LOCK, 5'd3};   // lock_ms1
        32'ha173809d: km_lookup = {C_LOCK, 5'd4};   // lock_ms2
        32'hed9ea6cb: km_lookup = {C_LOCK, 5'd7};   // lock_mw
        32'ha1738000: km_lookup = {C_LOCK, 5'd12};   // lock_mw+
        32'ha1738006: km_lookup = {C_LOCK, 5'd13};   // lock_mw-
        32'hed9ea6c4: km_lookup = {C_LOCK, 5'd5};   // lock_mx
        32'ha1737f6f: km_lookup = {C_LOCK, 5'd8};   // lock_mx+
        32'ha1737f69: km_lookup = {C_LOCK, 5'd9};   // lock_mx-
        32'hed9ea6c5: km_lookup = {C_LOCK, 5'd6};   // lock_my
        32'ha1737f4e: km_lookup = {C_LOCK, 5'd10};   // lock_my+
        32'ha1737f48: km_lookup = {C_LOCK, 5'd11};   // lock_my-
        32'h0b873f21: km_lookup = {C_NOTYET, 5'd0};   // log
        32'h7c6fba91: km_lookup = {C_MASK, 5'd0};   // mask
        32'h56b1e0a8: km_lookup = {C_BUTTON, 5'd2};   // middle
        32'h3e448fe3: km_lookup = {C_LOCK, 5'd2};   // middle_mask
        32'h00596ea7: km_lookup = {C_MO, 5'd0};   // mo
        32'h0a680a04: km_lookup = {C_NOTYET, 5'd0};   // mouse
        32'h7c6fc274: km_lookup = {C_MOVE, 5'd0};   // move
        32'h2c38e6bf: km_lookup = {C_MOVEMASK, 5'd0};   // move_mask
        32'hda8d60dd: km_lookup = {C_MOVENOW, 5'd0};   // move_now
        32'h576a20ef: km_lookup = {C_MOVETO, 5'd0};   // moveto
        32'h576a33b1: km_lookup = {C_MOVING, 5'd0};   // moving
        32'h0b87462a: km_lookup = {C_BUTTON, 5'd3};   // ms1
        32'h0b874629: km_lookup = {C_BUTTON, 5'd4};   // ms2
        32'h14f0e21e: km_lookup = {C_MULTIDOWN, 5'd0};   // multidown
        32'hb46c8b6b: km_lookup = {C_MULTIPRESS, 5'd0};   // multipress
        32'h6d187109: km_lookup = {C_MULTIUP, 5'd0};   // multiup
        32'h0b8772fa: km_lookup = {C_PAN, 5'd0};   // pan
        32'h7c75de21: km_lookup = {C_PLAY, 5'd0};   // play
        32'h0b2596a2: km_lookup = {C_PRESS, 5'd0};   // press
        32'h7e9baee4: km_lookup = {C_NOTYET, 5'd0};   // reboot
        32'h534d8fec: km_lookup = {C_AUTOREL, 5'd0};   // release
        32'h0b98628e: km_lookup = {C_NOTYET, 5'd0};   // remap
        32'heb22ad12: km_lookup = {C_NOTYET, 5'd0};   // remap_axis
        32'h49dc8ee7: km_lookup = {C_NOTYET, 5'd0};   // remap_button
        32'h0b9ebae5: km_lookup = {C_BUTTON, 5'd1};   // right
        32'hfa44d94e: km_lookup = {C_LOCK, 5'd1};   // right_mask
        32'h810f3109: km_lookup = {C_SCREEN, 5'd0};   // screen
        32'h80a2e105: km_lookup = {C_NOTYET, 5'd0};   // serial
        32'h0baeb80f: km_lookup = {C_BUTTON, 5'd3};   // side1
        32'hdc422ca4: km_lookup = {C_LOCK, 5'd3};   // side1_mask
        32'h0baeb80c: km_lookup = {C_BUTTON, 5'd4};   // side2
        32'hdebd95c7: km_lookup = {C_LOCK, 5'd4};   // side2_mask
        32'h8181612c: km_lookup = {C_SILENT, 5'd0};   // silent
        32'h7c793657: km_lookup = {C_STEP, 5'd0};   // step
        32'h7c79369d: km_lookup = {C_STOP, 5'd0};   // stop
        32'h7fa3d459: km_lookup = {C_NOTYET, 5'd0};   // stream
        32'h7fa3e570: km_lookup = {C_STRING, 5'd0};   // string
        32'h7524704e: km_lookup = {C_NOTYET, 5'd0};   // swap_xy
        32'h7c73c100: km_lookup = {C_NOTYET, 5'd0};   // tilt
        32'h0ae159bb: km_lookup = {C_NOTYET, 5'd0};   // turbo
        32'h00596fa0: km_lookup = {C_UP, 5'd0};   // up
        32'h8ffe2934: km_lookup = {C_USE, 5'd1};   // use_kbd
        32'h880edb38: km_lookup = {C_USE, 5'd0};   // use_mouse
        32'h2fb2d3bf: km_lookup = {C_VERSION, 5'd0};   // version
        32'h0b66f776: km_lookup = {C_WHEEL, 5'd0};   // wheel
        32'h5c654bfd: km_lookup = {C_WHEELMASK, 5'd0};   // wheel_mask
        default: km_lookup = {C_UNKNOWN, 5'd0};
        endcase
    end
endfunction
function [8:0] key_lookup;   // {found, usage[7:0]} from a key-name hash
    input [31:0] h;
    begin
        case (h)
        32'h0b87335c: key_lookup = {1'b1, 8'he2};   // alt
        32'h8f7c1f6a: key_lookup = {1'b1, 8'h2a};   // backspace
        32'hfaeeb1cf: key_lookup = {1'b1, 8'h39};   // capslock
        32'hdd8b8a42: key_lookup = {1'b1, 8'he0};   // control
        32'h7c70f52c: key_lookup = {1'b1, 8'he0};   // ctrl
        32'h0b871e68: key_lookup = {1'b1, 8'h4c};   // del
        32'h42d1e79c: key_lookup = {1'b1, 8'h4c};   // delete
        32'h7c6b0637: key_lookup = {1'b1, 8'h51};   // down
        32'h0b87230a: key_lookup = {1'b1, 8'h4d};   // end
        32'h09dc4e6d: key_lookup = {1'b1, 8'h28};   // enter
        32'h0b872470: key_lookup = {1'b1, 8'h29};   // esc
        32'h46207c04: key_lookup = {1'b1, 8'h29};   // escape
        32'h00596e12: key_lookup = {1'b1, 8'h3a};   // f1
        32'h0b873062: key_lookup = {1'b1, 8'h43};   // f10
        32'h0b873063: key_lookup = {1'b1, 8'h44};   // f11
        32'h0b873060: key_lookup = {1'b1, 8'h45};   // f12
        32'h00596e11: key_lookup = {1'b1, 8'h3b};   // f2
        32'h00596e10: key_lookup = {1'b1, 8'h3c};   // f3
        32'h00596e17: key_lookup = {1'b1, 8'h3d};   // f4
        32'h00596e16: key_lookup = {1'b1, 8'h3e};   // f5
        32'h00596e15: key_lookup = {1'b1, 8'h3f};   // f6
        32'h00596e14: key_lookup = {1'b1, 8'h40};   // f7
        32'h00596e1b: key_lookup = {1'b1, 8'h41};   // f8
        32'h00596e1a: key_lookup = {1'b1, 8'h42};   // f9
        32'h0b873d3e: key_lookup = {1'b1, 8'he3};   // gui
        32'h7c71356a: key_lookup = {1'b1, 8'h4a};   // home
        32'h5fb45412: key_lookup = {1'b1, 8'h49};   // insert
        32'h7c6f3c10: key_lookup = {1'b1, 8'he2};   // lalt
        32'h0a5618e0: key_lookup = {1'b1, 8'he0};   // lctrl
        32'h7c6f4dde: key_lookup = {1'b1, 8'h50};   // left
        32'h7c6f47f2: key_lookup = {1'b1, 8'he3};   // lgui
        32'h562bbe49: key_lookup = {1'b1, 8'he1};   // lshift
        32'h7c6f8979: key_lookup = {1'b1, 8'he3};   // lwin
        32'h7c6fc8f6: key_lookup = {1'b1, 8'h65};   // menu
        32'h7c6fcb38: key_lookup = {1'b1, 8'he3};   // meta
        32'hedd43198: key_lookup = {1'b1, 8'h53};   // numlock
        32'h78904604: key_lookup = {1'b1, 8'h4e};   // pagedown
        32'h712ee793: key_lookup = {1'b1, 8'h4b};   // pageup
        32'h0b2fbdd7: key_lookup = {1'b1, 8'h48};   // pause
        32'h7d6daa58: key_lookup = {1'b1, 8'h46};   // printscreen
        32'h7c790b4e: key_lookup = {1'b1, 8'he6};   // ralt
        32'h0b96d9fe: key_lookup = {1'b1, 8'he4};   // rctrl
        32'h7e985a8f: key_lookup = {1'b1, 8'h28};   // return
        32'h7c78df2c: key_lookup = {1'b1, 8'he7};   // rgui
        32'h0b9ebae5: key_lookup = {1'b1, 8'h4f};   // right
        32'h7d5f6717: key_lookup = {1'b1, 8'he5};   // rshift
        32'h7c789da7: key_lookup = {1'b1, 8'he7};   // rwin
        32'hd00f2a03: key_lookup = {1'b1, 8'h47};   // scrolllock
        32'h0baf2585: key_lookup = {1'b1, 8'he1};   // shift
        32'h0ba21f21: key_lookup = {1'b1, 8'h2c};   // space
        32'h0b8761f2: key_lookup = {1'b1, 8'h2b};   // tab
        32'h00596fa0: key_lookup = {1'b1, 8'h52};   // up
        32'h0b877fb5: key_lookup = {1'b1, 8'he3};   // win
        default: key_lookup = 9'd0;
        endcase
    end
endfunction
function [8:0] asc2hid;      // {shift, usage[7:0]} for one ASCII byte, US layout
    input [7:0] c;
    begin
        case (c)
        8'h09: asc2hid = {1'b0, 8'h2b};
        8'h0a: asc2hid = {1'b0, 8'h28};
        8'h0d: asc2hid = {1'b0, 8'h28};
        8'h20: asc2hid = {1'b0, 8'h2c};
        8'h21: asc2hid = {1'b1, 8'h1e};
        8'h22: asc2hid = {1'b1, 8'h34};
        8'h23: asc2hid = {1'b1, 8'h20};
        8'h24: asc2hid = {1'b1, 8'h21};
        8'h25: asc2hid = {1'b1, 8'h22};
        8'h26: asc2hid = {1'b1, 8'h24};
        8'h27: asc2hid = {1'b0, 8'h34};
        8'h28: asc2hid = {1'b1, 8'h26};
        8'h29: asc2hid = {1'b1, 8'h27};
        8'h2a: asc2hid = {1'b1, 8'h25};
        8'h2b: asc2hid = {1'b1, 8'h2e};
        8'h2c: asc2hid = {1'b0, 8'h36};
        8'h2d: asc2hid = {1'b0, 8'h2d};
        8'h2e: asc2hid = {1'b0, 8'h37};
        8'h2f: asc2hid = {1'b0, 8'h38};
        8'h30: asc2hid = {1'b0, 8'h27};
        8'h31: asc2hid = {1'b0, 8'h1e};
        8'h32: asc2hid = {1'b0, 8'h1f};
        8'h33: asc2hid = {1'b0, 8'h20};
        8'h34: asc2hid = {1'b0, 8'h21};
        8'h35: asc2hid = {1'b0, 8'h22};
        8'h36: asc2hid = {1'b0, 8'h23};
        8'h37: asc2hid = {1'b0, 8'h24};
        8'h38: asc2hid = {1'b0, 8'h25};
        8'h39: asc2hid = {1'b0, 8'h26};
        8'h3a: asc2hid = {1'b1, 8'h33};
        8'h3b: asc2hid = {1'b0, 8'h33};
        8'h3c: asc2hid = {1'b1, 8'h36};
        8'h3d: asc2hid = {1'b0, 8'h2e};
        8'h3e: asc2hid = {1'b1, 8'h37};
        8'h3f: asc2hid = {1'b1, 8'h38};
        8'h40: asc2hid = {1'b1, 8'h1f};
        8'h41: asc2hid = {1'b1, 8'h04};
        8'h42: asc2hid = {1'b1, 8'h05};
        8'h43: asc2hid = {1'b1, 8'h06};
        8'h44: asc2hid = {1'b1, 8'h07};
        8'h45: asc2hid = {1'b1, 8'h08};
        8'h46: asc2hid = {1'b1, 8'h09};
        8'h47: asc2hid = {1'b1, 8'h0a};
        8'h48: asc2hid = {1'b1, 8'h0b};
        8'h49: asc2hid = {1'b1, 8'h0c};
        8'h4a: asc2hid = {1'b1, 8'h0d};
        8'h4b: asc2hid = {1'b1, 8'h0e};
        8'h4c: asc2hid = {1'b1, 8'h0f};
        8'h4d: asc2hid = {1'b1, 8'h10};
        8'h4e: asc2hid = {1'b1, 8'h11};
        8'h4f: asc2hid = {1'b1, 8'h12};
        8'h50: asc2hid = {1'b1, 8'h13};
        8'h51: asc2hid = {1'b1, 8'h14};
        8'h52: asc2hid = {1'b1, 8'h15};
        8'h53: asc2hid = {1'b1, 8'h16};
        8'h54: asc2hid = {1'b1, 8'h17};
        8'h55: asc2hid = {1'b1, 8'h18};
        8'h56: asc2hid = {1'b1, 8'h19};
        8'h57: asc2hid = {1'b1, 8'h1a};
        8'h58: asc2hid = {1'b1, 8'h1b};
        8'h59: asc2hid = {1'b1, 8'h1c};
        8'h5a: asc2hid = {1'b1, 8'h1d};
        8'h5b: asc2hid = {1'b0, 8'h2f};
        8'h5c: asc2hid = {1'b0, 8'h31};
        8'h5d: asc2hid = {1'b0, 8'h30};
        8'h5e: asc2hid = {1'b1, 8'h23};
        8'h5f: asc2hid = {1'b1, 8'h2d};
        8'h60: asc2hid = {1'b0, 8'h35};
        8'h61: asc2hid = {1'b0, 8'h04};
        8'h62: asc2hid = {1'b0, 8'h05};
        8'h63: asc2hid = {1'b0, 8'h06};
        8'h64: asc2hid = {1'b0, 8'h07};
        8'h65: asc2hid = {1'b0, 8'h08};
        8'h66: asc2hid = {1'b0, 8'h09};
        8'h67: asc2hid = {1'b0, 8'h0a};
        8'h68: asc2hid = {1'b0, 8'h0b};
        8'h69: asc2hid = {1'b0, 8'h0c};
        8'h6a: asc2hid = {1'b0, 8'h0d};
        8'h6b: asc2hid = {1'b0, 8'h0e};
        8'h6c: asc2hid = {1'b0, 8'h0f};
        8'h6d: asc2hid = {1'b0, 8'h10};
        8'h6e: asc2hid = {1'b0, 8'h11};
        8'h6f: asc2hid = {1'b0, 8'h12};
        8'h70: asc2hid = {1'b0, 8'h13};
        8'h71: asc2hid = {1'b0, 8'h14};
        8'h72: asc2hid = {1'b0, 8'h15};
        8'h73: asc2hid = {1'b0, 8'h16};
        8'h74: asc2hid = {1'b0, 8'h17};
        8'h75: asc2hid = {1'b0, 8'h18};
        8'h76: asc2hid = {1'b0, 8'h19};
        8'h77: asc2hid = {1'b0, 8'h1a};
        8'h78: asc2hid = {1'b0, 8'h1b};
        8'h79: asc2hid = {1'b0, 8'h1c};
        8'h7a: asc2hid = {1'b0, 8'h1d};
        8'h7b: asc2hid = {1'b1, 8'h2f};
        8'h7c: asc2hid = {1'b1, 8'h31};
        8'h7d: asc2hid = {1'b1, 8'h30};
        8'h7e: asc2hid = {1'b1, 8'h35};
        default: asc2hid = 9'd0;
        endcase
    end
endfunction
// ---- END GENERATED ----

    // ------------------------------------------------------------------------------
    // helpers
    // ------------------------------------------------------------------------------
    function [31:0] hstep;                 // name hash, lower-cased
        input [31:0] h;
        input [7:0]  c;
        reg   [7:0]  l;
        begin
            l = (c >= "A" && c <= "Z") ? c + 8'd32 : c;
            hstep = ((h << 5) + h) ^ {24'd0, l};
        end
    endfunction

    function [15:0] crc16;                 // CRC-16/CCITT-FALSE, one byte
        input [15:0] c;
        input [7:0]  d;
        integer i;
        reg [15:0] x;
        begin
            x = c ^ {d, 8'h00};
            for (i = 0; i < 8; i = i + 1)
                x = x[15] ? ((x << 1) ^ 16'h1021) : (x << 1);
            crc16 = x;
        end
    endfunction

    function [15:0] sat16;                 // clamp a signed 32-bit value to 16 bits
        input [31:0] v;
        begin
            if ($signed(v) > 32'sd32767)       sat16 = 16'h7fff;
            else if ($signed(v) < -32'sd32768) sat16 = 16'h8000;
            else                               sat16 = v[15:0];
        end
    endfunction

    function [31:0] pow10;
        input [3:0] p;
        begin
            case (p)
            4'd0: pow10 = 32'd1;          4'd1: pow10 = 32'd10;
            4'd2: pow10 = 32'd100;        4'd3: pow10 = 32'd1000;
            4'd4: pow10 = 32'd10000;      4'd5: pow10 = 32'd100000;
            4'd6: pow10 = 32'd1000000;    4'd7: pow10 = 32'd10000000;
            4'd8: pow10 = 32'd100000000;  default: pow10 = 32'd1000000000;
            endcase
        end
    endfunction

    localparam [3:0] S_MAKCU = 4'd0, S_ERR = 4'd1, S_GETPOS = 4'd2, S_SCREEN = 4'd3,
                     S_PROMPT = 4'd4, S_KMDOT = 4'd5;
    function [7:0] str_byte;               // 0 ends the string
        input [3:0] s;
        input [3:0] i;
        begin                               // a table: one case per character
            str_byte = 8'd0;
            case (s)
            S_MAKCU:  case (i)              // "km.MAKCU"
                      4'd0: str_byte = "k"; 4'd1: str_byte = "m"; 4'd2: str_byte = ".";
                      4'd3: str_byte = "M"; 4'd4: str_byte = "A"; 4'd5: str_byte = "K";
                      4'd6: str_byte = "C"; 4'd7: str_byte = "U"; default: str_byte = 8'd0;
                      endcase
            S_ERR:    case (i)              // "ERR"
                      4'd0: str_byte = "E"; 4'd1: str_byte = "R"; 4'd2: str_byte = "R";
                      default: str_byte = 8'd0;
                      endcase
            S_GETPOS: case (i)              // "km.getpos("
                      4'd0: str_byte = "k"; 4'd1: str_byte = "m"; 4'd2: str_byte = ".";
                      4'd3: str_byte = "g"; 4'd4: str_byte = "e"; 4'd5: str_byte = "t";
                      4'd6: str_byte = "p"; 4'd7: str_byte = "o"; 4'd8: str_byte = "s";
                      4'd9: str_byte = "("; default: str_byte = 8'd0;
                      endcase
            S_SCREEN: case (i)              // "km.screen("
                      4'd0: str_byte = "k"; 4'd1: str_byte = "m"; 4'd2: str_byte = ".";
                      4'd3: str_byte = "s"; 4'd4: str_byte = "c"; 4'd5: str_byte = "r";
                      4'd6: str_byte = "e"; 4'd7: str_byte = "e"; 4'd8: str_byte = "n";
                      4'd9: str_byte = "("; default: str_byte = 8'd0;
                      endcase
            S_PROMPT: case (i)              // ">>> "
                      4'd0: str_byte = ">"; 4'd1: str_byte = ">"; 4'd2: str_byte = ">";
                      4'd3: str_byte = " "; default: str_byte = 8'd0;
                      endcase
            default:  case (i)              // "km."
                      4'd0: str_byte = "k"; 4'd1: str_byte = "m"; 4'd2: str_byte = ".";
                      default: str_byte = 8'd0;
                      endcase
            endcase
        end
    endfunction

    function [2:0] nth_set;                // index of the j-th set bit of a 5-bit mask
        input [4:0] m;
        input [2:0] j;
        integer k;
        reg [2:0] n;
        begin
            nth_set = 3'd0;
            n = 3'd0;
            for (k = 0; k < 5; k = k + 1)
                if (m[k]) begin
                    if (n == j) nth_set = k;
                    n = n + 3'd1;
                end
        end
    endfunction

    function [2:0] popc5;
        input [4:0] m;
        begin
            popc5 = m[0] + m[1] + m[2] + m[3] + m[4];
        end
    endfunction

    // ------------------------------------------------------------------------------
    // time base: microsecond and millisecond ticks, a free-running microsecond clock
    // ------------------------------------------------------------------------------
    reg [7:0]  us_div;
    reg [15:0] ms_div;
    reg        us_tick, ms_tick;
    reg [31:0] ts_us;
    reg [15:0] lfsr;
    always @(posedge clk) begin
        us_tick <= 1'b0;
        ms_tick <= 1'b0;
        lfsr <= {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
        if (rst) begin
            us_div <= 0; ms_div <= 0; ts_us <= 0; lfsr <= 16'hace1;
        end else if (us_div == T_US - 1) begin
            us_div <= 0;
            us_tick <= 1'b1;
            ts_us <= ts_us + 32'd1;
            if (ms_div == US_PER_MS - 1) begin
                ms_div <= 0;
                ms_tick <= 1'b1;
            end else
                ms_div <= ms_div + 16'd1;
        end else
            us_div <= us_div + 8'd1;
    end
    wire [6:0] rnd = (lfsr[5:0] >= 6'd41) ? 7'd35 + lfsr[5:0] - 7'd41 : 7'd35 + lfsr[5:0];   // 35..75

    // ------------------------------------------------------------------------------
    // line buffer: every byte of a text command, for the echo and for km.string
    // ------------------------------------------------------------------------------
    reg  [7:0] lb [0:511];
    reg  [8:0] lb_waddr;
    reg  [7:0] lb_wdata;
    reg        lb_we;
    reg  [8:0] lb_raddr;
    reg  [7:0] lb_q;
    reg  [7:0] lb_qq;                   // lb_q one clock later, for the executor
    reg        lb_w;
    wire [8:0] lb_ra;                 // composer while echoing, else the executor
    always @(posedge clk) begin
        if (lb_we) lb[lb_waddr] <= lb_wdata;
        lb_q <= lb[lb_ra];
    end

    // ------------------------------------------------------------------------------
    // TX FIFO
    // ------------------------------------------------------------------------------
    reg  [7:0] txf [0:511];
    reg  [8:0] txf_w, txf_r;
    reg        txf_we;
    reg  [7:0] txf_wd;
    reg  [7:0] txf_q;
    reg        txf_pend;
    wire [8:0] txf_used = txf_w - txf_r;
    wire       tx_full  = txf_used >= 9'd508;      // room for the cycle in flight
    // A PC that has stopped reading replies must not hold commands back: a MAKCU's serial
    // line never does, what nobody reads is lost.  So a reply is started only while there
    // is room for an ordinary one, and otherwise is not sent at all.  One that has been
    // started is written whole (a longer one waits for room, as before).
    wire       tx_room  = txf_used < 9'd448;
    always @(posedge clk) begin
        if (txf_we) txf[txf_w] <= txf_wd;
        txf_q <= txf[txf_r];
    end
    always @(posedge clk) begin
        if (rst) begin
            txf_w <= 0; txf_r <= 0; txf_pend <= 0; tx_valid <= 0; tx_data <= 0;
        end else begin
            if (txf_we) txf_w <= txf_w + 9'd1;
            if (tx_valid && tx_ready) tx_valid <= 1'b0;
            if (txf_pend) begin
                tx_data  <= txf_q;
                tx_valid <= 1'b1;
                txf_pend <= 1'b0;
                txf_r    <= txf_r + 9'd1;
            end else if ((!tx_valid || tx_ready) && txf_used != 9'd0)
                txf_pend <= 1'b1;      // txf_q holds txf[txf_r] on the next cycle
        end
    end

    // ------------------------------------------------------------------------------
    // parser: bytes in, one decoded record out (rec_valid until the executor is done)
    // ------------------------------------------------------------------------------
    localparam [3:0] P_IDLE = 4'd0, P_NAME = 4'd1, P_ARGS = 4'd2, P_QUOTE = 4'd3,
                     P_BARE = 4'd4, P_MHDR = 4'd5, P_MPAY = 4'd6, P_MCRC = 4'd7,
                     P_DE1  = 4'd8, P_DELEN = 4'd9, P_DEPAY = 4'd10;
    reg  [3:0]  ps;
    reg         rec_valid;            // a record waits for (or is being run by) the executor
    reg         rec_src;              // 0 MAKCU text, 1 Medius frame
    wire        rec_done;             // pulse from the executor
    assign rx_ready = !rec_valid && !rst;
    assign rx_idle  = ps == P_IDLE;
    wire        rx_go = rx_valid && rx_ready;

    // text record
    reg  [31:0] name_h;
    reg  [9:0]  lb_len;               // bytes stored (stops at 511)
    reg         lb_ovf;
    reg  [3:0]  nargs;
    reg  [31:0] a [0:7];
    reg  [7:0]  kf;                   // arg i was a key token (quoted or bare word)
    reg  [7:0]  big;                  // arg i is a numeric key out of the 0..255 range
    reg         bad;                  // malformed argument somewhere
    reg  [8:0]  str_start;            // first quoted token of arg 0
    reg  [8:0]  str_len;
    // the argument being read
    reg  [1:0]  tk;                   // 0 empty, 1 number, 2 key/string token
    reg         tneg;
    reg  [31:0] tacc;
    reg  [31:0] th;
    reg  [7:0]  tc0;
    reg  [8:0]  tlen;
    reg  [8:0]  tstart;
    reg  [7:0]  tquote;
    // medius / DE AD record
    reg  [7:0]  mtype, mseq;
    reg  [15:0] mlen, mcnt;
    reg  [15:0] mcrc;
    reg  [7:0]  mp [0:7];
    reg  [7:0]  mcrc_lo;
    reg         med_ok;               // pulse: a valid Medius frame arrived

    wire [7:0] b = rx_data;
    wire is_alpha = (b >= "a" && b <= "z") || (b >= "A" && b <= "Z");
    wire is_digit = (b >= "0" && b <= "9");
    wire is_namec = is_alpha || is_digit || b == "_" || b == "+" || b == "-";

    // value of the argument being read, if it ended now
    wire [8:0]  t_keyname = key_lookup(th);
    wire [8:0]  t_asc     = asc2hid(tc0);
    wire [31:0] t_val = (tk == 2'd1) ? (tneg ? (~tacc + 32'd1) : tacc)
                      : (tlen == 9'd1) ? {23'd0, t_asc} : {24'd0, t_keyname[7:0]};
    wire        t_bad = (tk == 2'd2) && ((tlen == 9'd1) ? (t_asc[7:0] == 8'd0)
                                                        : !t_keyname[8]);

    integer gi;
    always @(posedge clk) begin
        lb_we    <= 1'b0;
        med_ok   <= 1'b0;
        if (rec_done) rec_valid <= 1'b0;
        if (rst) begin
            ps <= P_IDLE; rec_valid <= 1'b0; rec_src <= 1'b0;
            lb_len <= 0; lb_ovf <= 0; nargs <= 0; kf <= 0; big <= 0; bad <= 0; tk <= 0;
        end else if (rx_go) begin
            // every byte of a text command goes into the line buffer
            if (ps == P_NAME || ps == P_ARGS || ps == P_QUOTE || ps == P_BARE ||
                (ps == P_IDLE && (is_alpha || b == "."))) begin
                if (ps == P_IDLE) begin
                    lb_waddr <= 9'd0; lb_wdata <= b; lb_we <= 1'b1; lb_len <= 10'd1; lb_ovf <= 1'b0;
                end else if (lb_len < 10'd511) begin
                    lb_waddr <= lb_len[8:0]; lb_wdata <= b; lb_we <= 1'b1; lb_len <= lb_len + 10'd1;
                end else
                    lb_ovf <= 1'b1;
            end
            case (ps)
            P_IDLE: begin
                if (MEDIUS && b == 8'ha5) begin
                    ps <= P_MHDR; mcnt <= 0; mcrc <= 16'hffff;
                end else if (b == 8'hde) begin
                    ps <= P_DE1; mcnt <= 0;
                end else if (b == ".") begin
                    ps <= P_NAME; name_h <= 32'd5381;
                end else if (is_alpha) begin
                    ps <= P_NAME; name_h <= hstep(32'd5381, b);
                end
            end
            P_NAME: begin
                if (b == ".")
                    name_h <= 32'd5381;              // "km." prefix
                else if (is_namec)
                    name_h <= hstep(name_h, b);
                else if (b == "(") begin
                    ps <= P_ARGS; nargs <= 0; kf <= 0; big <= 0; bad <= 0;
                    tk <= 0; tneg <= 0; tacc <= 0; str_len <= 0; str_start <= 0;
                end else
                    ps <= P_IDLE;                    // not a command
            end
            P_ARGS, P_BARE: begin
                if (b == "," || b == ")") begin
                    if (tk != 2'd0) begin
                        if (nargs < 4'd8) begin
                            a[nargs[2:0]] <= t_val;
                            kf[nargs[2:0]] <= (tk == 2'd2);
                            // a numeric key argument that will not fit in 0..255
                            big[nargs[2:0]] <= (tk == 2'd1) &&
                                (tacc[31:8] != 24'd0 || (tneg && tacc[7:0] != 8'd0));
                        end
                        if (nargs == 4'd0 && tk == 2'd2) begin
                            str_start <= tstart; str_len <= tlen;
                        end
                        if (t_bad) bad <= 1'b1;
                        if (nargs != 4'd15) nargs <= nargs + 4'd1;
                    end
                    tk <= 0; tneg <= 0; tacc <= 0;
                    if (b == ")") begin
                        ps <= P_IDLE; rec_valid <= 1'b1; rec_src <= 1'b0;
                    end else
                        ps <= P_ARGS;
                end else if (ps == P_BARE && (is_namec)) begin
                    th <= hstep(th, b); tlen <= tlen + 9'd1;
                end else if (b == " " || b == 8'h09) begin
                    if (ps == P_BARE) ps <= P_ARGS;
                end else if (b == 8'h0d || b == 8'h0a)
                    ps <= P_IDLE;                    // line ended without ')': dropped
                else if (ps == P_BARE || tk == 2'd2)
                    bad <= 1'b1;
                else if (is_digit) begin
                    tk <= 2'd1;
                    // refuse a number that would not fit in 32 bits (it would wrap)
                    if (tacc[31:27] != 5'd0) bad <= 1'b1;
                    tacc <= (tacc << 3) + (tacc << 1) + {28'd0, b[3:0]};
                end else if ((b == "-" || b == "+") && tk == 2'd0) begin
                    tk <= 2'd1; tneg <= (b == "-");
                end else if ((b == 8'h22 || b == 8'h27) && tk == 2'd0) begin
                    ps <= P_QUOTE; tquote <= b; tk <= 2'd2; th <= 32'd5381; tlen <= 0;
                    tstart <= lb_len[8:0] + 9'd1;
                end else if ((is_alpha || b == "_") && tk == 2'd0) begin
                    ps <= P_BARE; tk <= 2'd2; th <= hstep(32'd5381, b); tc0 <= b; tlen <= 9'd1;
                    tstart <= lb_len[8:0];
                end else
                    bad <= 1'b1;
            end
            P_QUOTE: begin
                if (b == tquote)
                    ps <= P_ARGS;
                else if (lb_ovf && (b == 8'h0d || b == 8'h0a))
                    ps <= P_IDLE;            // over-long line, can only ERR: drop at line end
                else begin
                    if (tlen == 9'd0) tc0 <= b;
                    th <= hstep(th, b);
                    if (tlen != 9'd511) tlen <= tlen + 9'd1;
                end
            end
            // ---- Medius frame ----
            P_MHDR: begin
                mcrc <= crc16(mcrc, b);
                mcnt <= mcnt + 16'd1;
                case (mcnt[1:0])
                2'd0: mtype <= b;
                2'd1: mseq <= b;
                2'd2: mlen[7:0] <= b;
                default: begin
                    mlen[15:8] <= b;
                    mcnt <= 0;
                    if ({b, mlen[7:0]} > 16'd512) ps <= P_IDLE;
                    else if ({b, mlen[7:0]} == 16'd0) ps <= P_MCRC;
                    else ps <= P_MPAY;
                end
                endcase
            end
            P_MPAY: begin
                mcrc <= crc16(mcrc, b);
                if (mcnt < 16'd8) mp[mcnt[2:0]] <= b;
                mcnt <= mcnt + 16'd1;
                if (mcnt + 16'd1 == mlen) begin
                    ps <= P_MCRC; mcnt <= 0;
                end
            end
            P_MCRC: begin
                if (mcnt == 16'd0) begin
                    mcrc_lo <= b; mcnt <= 16'd1;
                end else begin
                    ps <= P_IDLE;
                    if (MEDIUS && {b, mcrc_lo} == mcrc) begin
                        rec_valid <= 1'b1; rec_src <= 1'b1; med_ok <= 1'b1;
                    end
                end
            end
            // ---- MAKCU binary frame (DE AD len payload) ----
            P_DE1:   ps <= (b == 8'had) ? P_DELEN : P_IDLE;
            P_DELEN: begin
                if (mcnt == 16'd0) begin
                    mlen[7:0] <= b; mcnt <= 16'd1;
                end else begin
                    mlen[15:8] <= b; mcnt <= 0;
                    ps <= ({b, mlen[7:0]} == 16'd0) ? P_IDLE : P_DEPAY;
                end
            end
            P_DEPAY: begin
                // the serial port removes the baud frame before it reaches here, so a DE
                // AD frame on this stream is simply consumed (see the header)
                if (mcnt < 16'd8) mp[mcnt[2:0]] <= b;
                mcnt <= mcnt + 16'd1;
                if (mcnt + 16'd1 == mlen) begin
                    ps <= P_IDLE; mcnt <= 0;
                end
            end
            default: ps <= P_IDLE;
            endcase
        end else if (ps == P_IDLE && !rec_valid)
            mcnt <= 0;
    end

    // ------------------------------------------------------------------------------
    // executor: runs one record, drives the adding-input outputs, asks for a reply
    // ------------------------------------------------------------------------------
    localparam [2:0] X_IDLE = 3'd0, X_RUN = 3'd1, X_MV = 3'd2, X_KEY = 3'd3, X_WAIT = 3'd4,
                     X_REPLY = 3'd5, X_DONE = 3'd6, X_LB = 3'd7;
    reg  [2:0]  xs;
    reg  [4:0]  st;                   // step within a command
    reg  [9:0]  xi;                   // loop counter
    reg  [15:0] tmr;                  // milliseconds left in X_WAIT
    reg         internal;             // running a release, not a record
    reg  [1:0]  rel_kind;             // 1 Medius full release, 2 MAKCU autorelease
    reg         rec_done_r;
    assign rec_done = rec_done_r;

    wire [11:0] lk  = km_lookup(name_h);
    reg  [6:0]  cmd;
    reg  [4:0]  sub;
    wire        getter = (nargs == 4'd0);

    // state kept for the commands
    reg         echo_en;
    reg  [1:0]  stream_mode;          // km.buttons
    reg  [31:0] baud;
    reg  [18:0] autorel_ms;
    reg  [18:0] ar_cnt;
    reg  [15:0] scr_w, scr_h, pos_x, pos_y;
    // Keyboard usages pressed by us: 256 bits as 16 words of 16 in a small memory.
    // kd_nz[w] = word w holds a key; a word whose kd_nz is 0 counts as all zero, which
    // is how "release everything" clears the lot in one clock.
    reg  [15:0] kd [0:15];
    reg  [15:0] kd_nz;
    wire        kdown_any = kd_nz != 16'd0;
    reg  [4:0]  catch_btn;            // Medius CATCH subscriptions for buttons
    reg         med_active, hello_done, hello_now;
    reg  [10:0] sil_cnt;
    reg  [15:0] session, reset_count;
    reg  [31:0] emits;
    reg         rel_med, rel_mk;      // release requests: Medius silence, MAKCU autorelease

    // reply request to the composer
    reg         rep_req;              // set here, cleared by the composer when written
    wire        rep_ack;              // pulse from the composer
    reg         rep_bin;              // 0 MAKCU text, 1 Medius RESP frame
    reg         rep_echo;
    reg  [1:0]  rep_vk;               // text value: 0 none, 1 number, 2 string, 3 pair
    reg  [3:0]  rep_sid;
    reg  [31:0] rep_n1, rep_n2;
    reg         rep_prompt;
    reg  [7:0]  rep_what, rep_seq;

    // text arguments and helpers
    wire [31:0] a0 = a[0], a1 = a[1], a2 = a[2], a3 = a[3], a4 = a[4];
    wire [23:0] ep_e   = ep_table[24*a0[2:0] +: 24];    // [23] valid [22] configured [21:20] kind
    // kind * 100000 + address * 100 + endpoint, without a multiplier (the multiplier
    // block was the slowest path of the whole design): 100 = 64 + 32 + 4
    wire [18:0] ep_k100k = (ep_e[21:20] == 2'd0) ? 19'd0 : (ep_e[21:20] == 2'd1) ? 19'd100000 :
                           (ep_e[21:20] == 2'd2) ? 19'd200000 : 19'd300000;
    wire [13:0] ep_a100  = {1'b0, ep_e[19:13], 6'd0} + {2'b0, ep_e[19:13], 5'd0}
                           + {5'd0, ep_e[19:13], 2'd0};
    wire [31:0] ep_num = (ep_e[23] && ep_e[22])         // [19:13] address [12:9] endpoint
                         ? {13'd0, ep_k100k} + {18'd0, ep_a100} + {28'd0, ep_e[12:9]}
                         : 32'd0;
    wire [31:0] ax = a[xi[2:0]];
    wire [8:0]  key0 = kf[0] ? a0[8:0] : {1'b0, a0[7:0]};      // {shift, usage}
    wire [8:0]  keyx = kf[xi[2:0]] ? ax[8:0] : {1'b0, ax[7:0]};
    wire [5:0]  lock_bits = (sub == 5'd5) ? 6'b000011 : (sub == 5'd6) ? 6'b001100 :
                            (sub == 5'd7) ? 6'b110000 : (6'b1 << (sub - 5'd8));
    wire [4:0]  cbtn = a0[2:0] - 3'd1;                          // click button 1..5 -> 0..4
    // absolute position helpers (km.moveto / km.getpos / km.screen)
    wire signed [17:0] mvx_s = $signed({{2{mv_x[15]}}, mv_x});
    wire signed [17:0] mvy_s = $signed({{2{mv_y[15]}}, mv_y});
    wire signed [17:0] npx = $signed({2'b00, pos_x}) + mvx_s;
    wire signed [17:0] npy = $signed({2'b00, pos_y}) + mvy_s;
    wire [15:0] cpx = (npx < 0) ? 16'd0 : (npx >= $signed({2'b00, scr_w})) ? scr_w - 16'd1 : npx[15:0];
    wire [15:0] cpy = (npy < 0) ? 16'd0 : (npy >= $signed({2'b00, scr_h})) ? scr_h - 16'd1 : npy[15:0];
    wire [15:0] tgx = ($signed(a0) < 0) ? 16'd0 : (a0 >= {16'd0, scr_w}) ? scr_w - 16'd1 : a0[15:0];
    wire [15:0] tgy = ($signed(a1) < 0) ? 16'd0 : (a1 >= {16'd0, scr_h}) ? scr_h - 16'd1 : a1[15:0];
    // Medius payload fields
    wire [15:0] m_id  = {mp[2], mp[1]};
    wire [15:0] m_s45 = {mp[5], mp[4]};

    // pressed keys: the word of the key being pressed or released (in X_KEY), else of
    // the key km.isdown asks about
    wire [3:0]  kd_ra  = (xs == X_KEY) ? key_usage[7:4] : key0[7:4];
    wire [15:0] kd_q   = kd_nz[kd_ra] ? kd[kd_ra] : 16'd0;
    wire [15:0] kd_bit = 16'd1 << key_usage[3:0];
    wire [15:0] kd_new = (key_action == 3'd1) ? (kd_q | kd_bit) : (kd_q & ~kd_bit);
    wire        kd_isdown = kd_q[key0[3:0]];

    task emit_mv;
        input [1:0] kind;
        input [15:0] x;
        input [15:0] y;
        input now;
        begin
            mv_kind <= kind; mv_x <= x; mv_y <= y; mv_now <= now; mv_valid <= 1'b1;
            mv_spread <= 16'd0;
            mv_us <= 1'b0;
            mv_empty <= 1'b0;
            xs <= X_MV;
        end
    endtask

    task emit_key;
        input [1:0] cls;
        input [15:0] usage;
        input [2:0] act;
        begin
            key_class <= cls; key_usage <= usage; key_action <= act; key_valid <= 1'b1;
            xs <= X_KEY;            // the pressed keys follow in X_KEY, when it is taken
        end
    endtask

    task wait_ms;
        input [15:0] ms;
        begin
            tmr <= ms; xs <= X_WAIT;
        end
    endtask

    task step_next;          // go on with the next step
        begin
            st <= st + 5'd1;
        end
    endtask

    task reply_text;    // vk: 0 none (setter), 1 number, 2 string, 3 pair
        input [1:0] vk;
        input [3:0] sid;
        input [31:0] n1;
        input [31:0] n2;
        begin
            rep_bin <= 1'b0;
            rep_vk <= vk; rep_sid <= sid; rep_n1 <= n1; rep_n2 <= n2;
            rep_echo <= echo_en && (cmd != C_VERSION);
            rep_prompt <= 1'b1;
            if (vk == 2'd0 && !echo_en)
                xs <= X_DONE;           // setter with echo off: silent
            else begin
                rep_req <= 1'b1; xs <= X_REPLY;
            end
        end
    endtask

    task reply_err;
        begin
            reply_text(2'd2, S_ERR, 32'd0, 32'd0);
        end
    endtask

    task reply_med;
        input [7:0] what;
        input [7:0] seq;
        begin
            rep_bin <= 1'b1; rep_what <= what; rep_seq <= seq;
            rep_req <= 1'b1; xs <= X_REPLY;
        end
    endtask

    always @(posedge clk) begin
        rec_done_r <= 1'b0;
        cv_we <= 1'b0; play_go <= 1'b0; play_stop <= 1'b0;
        if (mv_valid && mv_ready && xs != X_MV) mv_valid <= 1'b0;
        if (key_valid && key_ready && xs != X_KEY) key_valid <= 1'b0;
        if (rep_ack) rep_req <= 1'b0;
        if (link_baud_set) baud <= link_baud;

        if (rst) begin
            xs <= X_IDLE; st <= 0; xi <= 0; internal <= 0;
            mv_valid <= 0; key_valid <= 0; mv_kind <= 0; mv_now <= 0; mv_x <= 0; mv_y <= 0;
            mv_spread <= 0; sel_m <= 0; sel_k <= 0;
            mv_us <= 1'b0; mv_empty <= 1'b0;
            key_class <= 0; key_usage <= 0; key_action <= 0;
            btn_force_on <= 0; btn_force_off <= 0; btn_lock <= 0; axis_lock <= 0;
            echo_en <= 1'b1; stream_mode <= 0; baud <= BAUD_RESET; autorel_ms <= 0; ar_cnt <= 0;
            scr_w <= 16'd1920; scr_h <= 16'd1080; pos_x <= 16'd960; pos_y <= 16'd540;
            kd_nz <= 0; catch_btn <= 0; med_active <= 0; hello_done <= 0; hello_now <= 0; sil_cnt <= 0;
            session <= 0; reset_count <= 0; emits <= 0; rel_med <= 0; rel_mk <= 0;
            rep_req <= 0; rep_bin <= 0; rep_echo <= 0; rep_vk <= 0; rep_prompt <= 0;
        end else case (xs)
        X_IDLE: begin
            st <= 0; xi <= 0;
            if (rel_med) begin
                rel_med <= 1'b0; rel_mk <= 1'b0; internal <= 1'b1; rel_kind <= 2'd1; xs <= X_RUN;
            end else if (rel_mk) begin
                rel_mk <= 1'b0; internal <= 1'b1; rel_kind <= 2'd2; xs <= X_RUN;
            end else if (rec_valid && !rec_done_r) begin
                internal <= 1'b0; xs <= X_RUN;
                cmd <= lk[11:5]; sub <= lk[4:0];
                if (!rec_src) ar_cnt <= 0;
            end
        end
        X_MV: if (mv_ready) begin
            mv_valid <= 1'b0; emits <= emits + 32'd1; step_next; xs <= X_RUN;
        end
        X_KEY: if (key_ready) begin
            key_valid <= 1'b0; emits <= emits + 32'd1; step_next; xs <= X_RUN;
            // The one place the pressed keys are written.  (Written from every
            // emit_key call they cost a 256-bit shifter and selector per call: several
            // thousand cells.)  Nothing reads them while the executor waits here.
            if (key_class == 2'd1 && key_usage[15:8] == 8'd0 && key_action <= 3'd2) begin
                kd[key_usage[7:4]]    <= kd_new;
                kd_nz[key_usage[7:4]] <= kd_new != 16'd0;
            end
            if (key_action == 3'd5) kd_nz <= 16'd0;
        end
        X_WAIT: begin
            if (tmr == 16'd0) begin
                step_next; xs <= X_RUN;
            end else if (ms_tick)
                tmr <= tmr - 16'd1;
        end
        X_LB: begin             // line-buffer read: two clocks, then lb_qq holds the byte
            lb_w <= 1'b1;
            if (lb_w) begin lb_qq <= lb_q; step_next; xs <= X_RUN; end
        end
        X_REPLY: if (!rep_req) begin
            if (hello_now) begin hello_now <= 1'b0; st <= 0; xs <= X_RUN; end
            else xs <= X_DONE;
        end
        X_DONE: begin
            if (!internal) rec_done_r <= 1'b1;
            xs <= X_IDLE;
        end

        X_RUN: if (internal) begin
            // ---------------- release (Medius silence / MAKCU autorelease) ----------------
            case (st)
            5'd0: begin
                btn_force_on <= 0; btn_force_off <= 0;
                if (rel_kind == 2'd1) begin
                    btn_lock <= 0; axis_lock <= 0; catch_btn <= 0; session <= session + 16'd1;
                end
                emit_key(2'd1, 16'd0, 3'd5);
            end
            5'd1: if (rel_kind == 2'd1) emit_key(2'd1, 16'd0, 3'd6); else step_next;
            5'd2: if (rel_kind == 2'd1) emit_mv(2'd3, 16'd0, 16'd0, 1'b0); else step_next;
            default: xs <= X_DONE;
            endcase
        end else if (rec_src) begin
            // ---------------- Medius frame ----------------
            if (!hello_done) begin
                // first valid frame after power-up: unsolicited RESP(VERSION) with SEQ 0,
                // then the frame itself (X_REPLY comes back to X_RUN)
                hello_done <= 1'b1; hello_now <= 1'b1;
                reply_med(8'd0, 8'd0);
            end else case (mtype)
            8'h01: begin        // MOVE
                if (st == 0) begin
                    if (mp[0] == 8'd0 && mlen >= 16'd6 && mp[5][2:1] != 2'b11)
                        emit_mv(2'd0, {mp[2], mp[1]}, {mp[4], mp[3]}, mp[5][0]);
                    else if ((mp[0] == 8'd1 || mp[0] == 8'd2) && mlen >= 16'd4 && mp[3][2:1] != 2'b11)
                        emit_mv(mp[0][1:0], {mp[2], mp[1]}, 16'd0, mp[3][0]);
                    else
                        xs <= X_DONE;
                end else
                    xs <= X_DONE;
            end
            8'h03: begin        // ADD INPUT
                if (st == 0 && mlen >= 16'd4 && mp[3] <= 8'd2) begin
                    if (mp[0] == 8'd0) begin
                        if (m_id < 16'd5) begin
                            btn_force_on[m_id[2:0]]  <= (mp[3] == 8'd1);
                            btn_force_off[m_id[2:0]] <= (mp[3] == 8'd2);
                        end
                        xs <= X_DONE;
                    end else if (mp[0] == 8'd1 || mp[0] == 8'd2)
                        emit_key(mp[0][1:0], m_id, mp[3][2:0]);
                    else
                        xs <= X_DONE;
                end else
                    xs <= X_DONE;
            end
            8'h04: begin        // RESET: release everything we hold
                if (mlen == 16'd0 || mp[0] > 8'd1)
                    xs <= X_DONE;
                else case (st)
                5'd0: begin
                    btn_force_on <= 0; btn_force_off <= 0; btn_lock <= 0; axis_lock <= 0;
                    catch_btn <= 0; session <= session + 16'd1; reset_count <= reset_count + 16'd1;
                    emit_key(2'd1, 16'd0, 3'd5);
                end
                5'd1: emit_key(2'd1, 16'd0, 3'd6);
                5'd2: emit_mv(2'd3, 16'd0, 16'd0, 1'b0);
                default: xs <= X_DONE;
                endcase
            end
            8'h05: begin        // QUERY
                if (mlen >= 16'd1 && (mp[0] == 8'd0 || mp[0] == 8'd1 || mp[0] == 8'd3 ||
                                      mp[0] == 8'd4 || mp[0] == 8'd5))
                    reply_med(mp[0], mseq);
                else
                    xs <= X_DONE;
            end
            8'h0a: begin        // LOCK: only block (scale 0) and pass (scale 100)
                if (st != 0 || mlen < 16'd6 || (m_s45 != 16'd0 && m_s45 != 16'd100))
                    xs <= X_DONE;
                else if (mp[0] == 8'd0) begin                   // button
                    if (mp[3] == 8'd0) begin
                        if (m_id == 16'hffff) btn_lock <= (m_s45 == 0) ? 5'h1f : 5'h00;
                        else if (m_id < 16'd5) btn_lock[m_id[2:0]] <= (m_s45 == 0);
                    end
                    xs <= X_DONE;
                end else if (mp[0] == 8'd3) begin               // axis
                    if ((m_id < 16'd3 || m_id == 16'hffff) && mp[3] <= 8'd2) begin : axl
                        reg [5:0] m;
                        m = (m_id == 16'hffff) ? 6'b111111 : (6'b000011 << (2 * m_id[1:0]));
                        if (mp[3] == 8'd1) m = m & 6'b010101;
                        if (mp[3] == 8'd2) m = m & 6'b101010;
                        if (m_s45 == 0) axis_lock <= axis_lock | m;
                        else            axis_lock <= axis_lock & ~m;
                    end
                    xs <= X_DONE;
                end else if ((mp[0] == 8'd1 || mp[0] == 8'd2) && m_id != 16'hffff && mp[3] == 8'd0)
                    emit_key(mp[0][1:0], m_id, (m_s45 == 0) ? 3'd3 : 3'd4);
                else
                    xs <= X_DONE;
            end
            8'h0b: begin        // CATCH: physical button events only
                if (mlen >= 16'd6) begin
                    if (mp[0] == 8'hff && m_id == 16'hffff && mp[4] == 8'd0)
                        catch_btn <= 0;
                    else if (mp[0] == 8'd0 && m_id == 16'hffff)
                        catch_btn <= mp[4][0] ? 5'h1f : 5'h00;
                    else if (mp[0] == 8'd0 && m_id < 16'd5)
                        catch_btn[m_id[2:0]] <= mp[4][0];
                end
                xs <= X_DONE;
            end
            default: xs <= X_DONE;   // LED, REBOOT, OPTION, CLIP, ...: accepted, no effect
            endcase
        // km.string takes free text: its argument need not be a key name
        end else if ((bad && !(cmd == C_STRING && nargs == 4'd1)) || lb_ovf) begin
            reply_err;
        end else begin
            // ---------------- MAKCU text command ----------------
            case (cmd)
            C_VERSION: reply_text(2'd2, S_MAKCU, 0, 0);
            C_APIVER:  reply_text(2'd1, 0, 32'd1, 0);
            C_ECHO: begin
                if (getter) reply_text(2'd1, 0, {31'd0, echo_en}, 0);
                else begin
                    echo_en <= (a0 != 0);
                    if (a0 != 0) begin
                        rep_bin <= 1'b0; rep_vk <= 0; rep_echo <= 1'b1; rep_prompt <= 1'b1;
                        rep_req <= 1'b1; xs <= X_REPLY;
                    end else
                        xs <= X_DONE;
                end
            end
            C_BUTTON: begin
                if (getter)
                    reply_text(2'd1, 0, {30'd0, btn_force_on[sub[2:0]], phys_btn[sub[2:0]]}, 0);
                else if (a0 <= 32'd2) begin
                    btn_force_on[sub[2:0]]  <= (a0 == 32'd1);
                    btn_force_off[sub[2:0]] <= 1'b0;
                    reply_text(0, 0, 0, 0);
                end else
                    reply_err;
            end
            C_CLICK: begin
                if (getter || a0 < 32'd1 || a0 > 32'd5 ||
                    (nargs >= 4'd2 && (a1 < 32'd1 || a1 > 32'd255)) ||
                    (nargs >= 4'd3 && (a2 < 32'd1 || a2 > 32'd5000)))
                    reply_err;
                else case (st)
                5'd0: begin
                    btn_force_on[cbtn[2:0]] <= 1'b1;
                    wait_ms((nargs >= 4'd3) ? a2[15:0] : {9'd0, rnd});
                end
                5'd1: begin
                    btn_force_on[cbtn[2:0]] <= 1'b0;
                    wait_ms((nargs >= 4'd3) ? a2[15:0] : {9'd0, rnd});
                end
                default: begin
                    if (xi + 10'd1 < ((nargs >= 4'd2) ? a1[9:0] : 10'd1)) begin
                        xi <= xi + 10'd1; st <= 0;
                    end else
                        reply_text(0, 0, 0, 0);
                end
                endcase
            end
            C_MOVE, C_MOVENOW: begin
                if (nargs < 4'd2) reply_err;
                else if (st == 0) begin
                    emit_mv(2'd0, sat16(a0), sat16(a1), cmd == C_MOVENOW);
                    // km.move(x, y, n): MAKCU spreads the move over n reports; here it
                    // is spread over n milliseconds, whatever the mouse's report rate
                    if (cmd == C_MOVE && nargs >= 4'd3 && !a2[31] && a2 != 32'd0)
                        mv_spread <= (a2 > 32'd1000) ? 16'd1000 : a2[15:0];
                end
                else begin
                    pos_x <= cpx; pos_y <= cpy;
                    reply_text(0, 0, 0, 0);
                end
            end
            C_STEP: begin              // km.step(dt_us [, dx, dy]): a timed step
                // Steps run one after another in the renderer, so their timing comes from
                // dt and not from when the commands arrive.  (0, 0) ends in a report with
                // no movement; one argument only waits.
                if ((nargs != 4'd1 && nargs != 4'd3) || a0 == 32'd0 || a0 > 32'd65535) reply_err;
                else if (st == 0) begin
                    emit_mv(2'd0, (nargs == 4'd3) ? sat16(a1) : 16'd0,
                            (nargs == 4'd3) ? sat16(a2) : 16'd0, 1'b0);
                    mv_spread <= a0[15:0];
                    mv_us     <= 1'b1;
                    mv_empty  <= nargs == 4'd3 && a1 == 32'd0 && a2 == 32'd0;
                end
                else begin
                    pos_x <= cpx; pos_y <= cpy;
                    reply_text(0, 0, 0, 0);
                end
            end
            C_WHEEL, C_PAN: begin
                if (getter) reply_err;
                else if (st == 0) emit_mv((cmd == C_WHEEL) ? 2'd1 : 2'd2, sat16(a0), 16'd0, 1'b0);
                else reply_text(0, 0, 0, 0);
            end
            C_MO: begin
                if (getter) reply_err;
                else case (st)
                5'd0: begin btn_force_on <= a0[4:0]; btn_force_off <= 0; step_next; end
                5'd1: if (nargs >= 4'd3 && (a1 != 0 || a2 != 0)) emit_mv(2'd0, sat16(a1), sat16(a2), 1'b0); else st <= 5'd3;
                5'd2: begin pos_x <= cpx; pos_y <= cpy; step_next; end
                5'd3: if (nargs >= 4'd4 && a3 != 0) emit_mv(2'd1, sat16(a3), 16'd0, 1'b0); else step_next;
                5'd4: if (nargs >= 4'd5 && a4 != 0) emit_mv(2'd2, sat16(a4), 16'd0, 1'b0); else step_next;
                default: reply_text(0, 0, 0, 0);
                endcase
            end
            C_MOVETO: begin
                if (nargs < 4'd2) reply_err;
                else if (st == 0) emit_mv(2'd0, tgx - pos_x, tgy - pos_y, 1'b0);
                else begin
                    pos_x <= tgx; pos_y <= tgy;
                    reply_text(0, 0, 0, 0);
                end
            end
            C_GETPOS: reply_text(2'd3, S_GETPOS, {16'd0, pos_x}, {16'd0, pos_y});
            C_SCREEN: begin
                if (getter) reply_text(2'd3, S_SCREEN, {16'd0, scr_w}, {16'd0, scr_h});
                else if (nargs < 4'd2 || a0 < 32'd1 || a0 > 32'd32767 || a1 < 32'd1 || a1 > 32'd32767)
                    reply_err;
                else begin
                    scr_w <= a0[15:0]; scr_h <= a1[15:0];
                    pos_x <= a0[16:1]; pos_y <= a1[16:1];
                    reply_text(0, 0, 0, 0);
                end
            end
            C_SILENT: begin
                if (nargs < 4'd2) reply_err;
                else case (st)
                5'd0: emit_mv(2'd0, sat16(a0), sat16(a1), 1'b0);
                5'd1: begin btn_force_on[0] <= 1'b1; wait_ms({9'd0, rnd}); end
                5'd2: begin btn_force_on[0] <= 1'b0; step_next; end
                5'd3: emit_mv(2'd0, sat16(~a0 + 32'd1), sat16(~a1 + 32'd1), 1'b0);
                default: reply_text(0, 0, 0, 0);
                endcase
            end
            C_MOVING: reply_text(2'd1, 0, {31'd0, add_moving}, 0);
            C_LOCK: begin
                if (getter)
                    reply_text(2'd1, 0, {31'd0, (sub < 5'd5) ? btn_lock[sub[2:0]]
                                                             : ((axis_lock & lock_bits) == lock_bits)}, 0);
                else if (a0 > 32'd1) reply_err;
                else begin
                    if (sub < 5'd5) btn_lock[sub[2:0]] <= a0[0];
                    else if (a0[0]) axis_lock <= axis_lock | lock_bits;
                    else            axis_lock <= axis_lock & ~lock_bits;
                    reply_text(0, 0, 0, 0);
                end
            end
            C_MOVEMASK: begin
                if (nargs < 4'd4) reply_err;
                else begin      // (left, right, down, up)
                    axis_lock[1] <= a0 != 0; axis_lock[0] <= a1 != 0;
                    axis_lock[2] <= a2 != 0; axis_lock[3] <= a3 != 0;
                    reply_text(0, 0, 0, 0);
                end
            end
            C_WHEELMASK: begin
                if (nargs < 4'd2) reply_err;
                else begin      // (down, up)
                    axis_lock[5] <= a0 != 0; axis_lock[4] <= a1 != 0;
                    reply_text(0, 0, 0, 0);
                end
            end
            C_BUTTONS: begin
                if (getter) reply_text(2'd1, 0, {30'd0, stream_mode}, 0);
                else if (a0 > 32'd3) reply_err;
                else begin stream_mode <= a0[1:0]; reply_text(0, 0, 0, 0); end
            end
            C_BAUD: begin
                if (getter) reply_text(2'd1, 0, baud, 0);
                else if (a0 != 0 && (a0 < 32'd115200 || a0 > 32'd4000000)) reply_err;
                else begin baud <= (a0 == 0) ? 32'd115200 : a0; reply_text(0, 0, 0, 0); end
            end
            C_AUTOREL: begin
                if (getter) reply_text(2'd1, 0, {13'd0, autorel_ms}, 0);
                else if (a0 > 32'd300000) reply_err;
                else begin autorel_ms <= a0[18:0]; ar_cnt <= 0; reply_text(0, 0, 0, 0); end
            end
            C_HEARTBEAT: xs <= X_DONE;          // timer restarted in X_IDLE; silent
            C_DOWN, C_UP: begin
                if (getter || big[0]) reply_err;
                else case (st)
                5'd0: if (key0[8] && cmd == C_DOWN) emit_key(2'd1, 16'h00e1, 3'd1); else step_next;
                5'd1: emit_key(2'd1, {8'd0, key0[7:0]}, (cmd == C_DOWN) ? 3'd1 : 3'd0);
                5'd2: if (key0[8] && cmd == C_UP) emit_key(2'd1, 16'h00e1, 3'd0); else step_next;
                default: reply_text(0, 0, 0, 0);
                endcase
            end
            C_PRESS: begin
                if (getter || big[0] || (nargs >= 4'd2 && a1 > 32'd5000)) reply_err;
                else case (st)
                5'd0: if (key0[8]) emit_key(2'd1, 16'h00e1, 3'd1); else step_next;
                5'd1: emit_key(2'd1, {8'd0, key0[7:0]}, 3'd1);
                5'd2: wait_ms((nargs >= 4'd2) ? a1[15:0] : {9'd0, rnd});
                5'd3: emit_key(2'd1, {8'd0, key0[7:0]}, 3'd0);
                5'd4: if (key0[8]) emit_key(2'd1, 16'h00e1, 3'd0); else step_next;
                default: reply_text(0, 0, 0, 0);
                endcase
            end
            C_INIT: begin
                if (st == 0) emit_key(2'd1, 16'd0, 3'd5);
                else reply_text(0, 0, 0, 0);
            end
            C_ISDOWN: begin
                if (getter || big[0]) reply_err;
                else reply_text(2'd1, 0, {31'd0, kd_isdown}, 0);
            end
            C_MULTIDOWN, C_MULTIUP, C_MULTIPRESS: begin
                // st 0..3: press each key in turn (release, for multiup);
                // multipress then waits (st 4) and releases each key (st 5..7)
                if (getter || big != 8'd0) reply_err;
                else case (st)
                5'd0: if (keyx[8] && cmd != C_MULTIUP) emit_key(2'd1, 16'h00e1, 3'd1); else step_next;
                5'd1: emit_key(2'd1, {8'd0, keyx[7:0]}, (cmd == C_MULTIUP) ? 3'd0 : 3'd1);
                5'd2: if (keyx[8] && cmd == C_MULTIUP) emit_key(2'd1, 16'h00e1, 3'd0); else step_next;
                5'd3: begin
                    if (xi[2:0] != 3'd7 && {1'b0, xi[2:0]} + 4'd1 < nargs) begin
                        xi <= xi + 10'd1; st <= 5'd0;
                    end else if (cmd == C_MULTIPRESS) begin
                        xi <= 0; st <= 5'd4;
                    end else
                        st <= 5'd8;
                end
                5'd4: wait_ms({9'd0, rnd});
                5'd5: emit_key(2'd1, {8'd0, keyx[7:0]}, 3'd0);
                5'd6: if (keyx[8]) emit_key(2'd1, 16'h00e1, 3'd0); else step_next;
                5'd7: begin
                    if (xi[2:0] != 3'd7 && {1'b0, xi[2:0]} + 4'd1 < nargs) begin
                        xi <= xi + 10'd1; st <= 5'd5;
                    end else
                        st <= 5'd8;
                end
                default: reply_text(0, 0, 0, 0);
                endcase
            end
            C_STRING: begin
                // types each character of the quoted argument: shift if needed, key down,
                // TYPE_MS, key up, shift up, TYPE_MS
                if (getter || !kf[0]) reply_err;
                else case (st)
                5'd0: begin
                    if (xi[8:0] >= str_len) st <= 5'd8;
                    else begin lb_raddr <= str_start + xi[8:0]; lb_w <= 1'b0; xs <= X_LB; end
                end
                5'd1: begin                        // lb_qq valid
                    rep_n1[8:0] <= asc2hid(lb_qq);
                    step_next;
                end
                5'd2: if (rep_n1[8:0] == 9'd0) begin xi <= xi + 10'd1; st <= 0; end  // no key for it
                      else if (rep_n1[8]) emit_key(2'd1, 16'h00e1, 3'd1); else step_next;
                5'd3: emit_key(2'd1, {8'd0, rep_n1[7:0]}, 3'd1);
                5'd4: wait_ms(TYPE_MS);
                5'd5: emit_key(2'd1, {8'd0, rep_n1[7:0]}, 3'd0);
                5'd6: if (rep_n1[8]) emit_key(2'd1, 16'h00e1, 3'd0); else step_next;
                5'd7: begin
                    if (TYPE_MS > 0) begin tmr <= TYPE_MS; xs <= X_WAIT; end
                    xi <= xi + 10'd1; st <= 5'd31;    // X_WAIT then advances 31 -> 0
                end
                5'd31: st <= 0;
                default: reply_text(0, 0, 0, 0);
                endcase
            end
            C_MASK: begin
                if (nargs < 4'd2 || big[0]) reply_err;
                else if (st == 0) emit_key(2'd1, {8'd0, key0[7:0]}, (a1 != 0) ? 3'd3 : 3'd4);
                else reply_text(0, 0, 0, 0);
            end
            C_CURVE: begin             // km.curve(index, dt_us, dx, dy [, 1])
                // a fifth argument of 1, with dx = dy = 0: the step ends in a report with
                // no movement.  It is stored as dx = -2048, which a move may not use.
                if ((nargs != 4'd4 && nargs != 4'd5) || a0 > 32'd2047 || a1 == 32'd0 || a1 > 32'd4095 ||
                    $signed(a2) < -32'sd2047 || $signed(a2) > 32'sd2047 ||
                    $signed(a3) < -32'sd2048 || $signed(a3) > 32'sd2047 ||
                    (nargs == 4'd5 && (a4 != 32'd1 || a2 != 32'd0 || a3 != 32'd0)))
                    reply_err;
                else begin
                    cv_we <= 1'b1; cv_addr <= a0[10:0];
                    cv_data <= (nargs == 4'd5) ? {a1[11:0], 12'h800, 12'h000}
                                               : {a1[11:0], a2[11:0], a3[11:0]};
                    reply_text(0, 0, 0, 0);
                end
            end
            C_PLAY: begin              // km.play(first, count); km.play() -> 1 while playing
                if (getter) reply_text(2'd1, 0, {31'd0, play_busy}, 0);
                // (13 bits are enough for the sum: both terms are in range by then)
                // play_busy: something is still playing, so this request would be dropped
                else if (play_busy || nargs < 4'd2 || a0 > 32'd2047 || a1 == 32'd0 || a1 > 32'd2048 ||
                         {1'b0, a0[11:0]} + {1'b0, a1[11:0]} > 13'd2048)
                    reply_err;
                else begin
                    play_go <= 1'b1; play_addr <= a0[10:0]; play_cnt <= a1[11:0];
                    reply_text(0, 0, 0, 0);
                end
            end
            C_STOP: begin
                play_stop <= 1'b1;
                reply_text(0, 0, 0, 0);
            end
            C_EP: begin                // km.ep(i) -> kind*100000 + address*100 + endpoint
                if (nargs != 4'd1 || a0 > 32'd7) reply_err;      // kind 1 keyboard, 2 mouse,
                else reply_text(2'd1, 0, ep_num, 0);             // 3 other; 0 = entry empty
            end
            C_USE: begin               // km.use_mouse(i) / km.use_kbd(i); (-1) = first found
                if (getter)
                    reply_text(2'd1, 0, (sub[0] ? sel_k[3] : sel_m[3])
                                        ? {29'd0, sub[0] ? sel_k[2:0] : sel_m[2:0]} : 32'd8, 0);
                else if (a0 == 32'hFFFFFFFF) begin
                    if (sub[0]) sel_k <= 4'd0; else sel_m <= 4'd0;
                    reply_text(0, 0, 0, 0);
                end else if (a0 > 32'd7 || !ep_e[23] || !ep_e[22] ||
                             ep_e[21:20] != (sub[0] ? 2'd1 : 2'd2))
                    reply_err;                                   // not a mouse / keyboard entry
                else begin
                    if (sub[0]) sel_k <= {1'b1, a0[2:0]}; else sel_m <= {1'b1, a0[2:0]};
                    reply_text(0, 0, 0, 0);
                end
            end
            default: reply_err;        // unknown or not supported yet
            endcase
        end
        default: xs <= X_IDLE;
        endcase

        // Medius silence and MAKCU autorelease timers (after the case: a request set
        // here is never lost to the X_IDLE clear in the same cycle)
        if (!rst) begin
            if (sel_set) sel_m <= sel_val;
            if (med_ok) begin
                sil_cnt <= 0; med_active <= 1'b1;
            end else if (ms_tick && med_active) begin
                if (sil_cnt >= SILENCE_MS - 1) begin
                    med_active <= 1'b0; sil_cnt <= 0; rel_med <= 1'b1;
                end else
                    sil_cnt <= sil_cnt + 11'd1;
            end
            if (ms_tick && autorel_ms != 0 && xs == X_IDLE && !rec_valid) begin
                if (ar_cnt + 19'd1 >= autorel_ms) begin
                    ar_cnt <= 0;
                    if (btn_force_on != 0 || btn_force_off != 0 || kdown_any) rel_mk <= 1'b1;
                end else
                    ar_cnt <= ar_cnt + 19'd1;
            end
        end
    end

    // ------------------------------------------------------------------------------
    // composer: writes replies and events into the TX FIFO
    // ------------------------------------------------------------------------------
    localparam [3:0] K_IDLE = 4'd0, K_ECHO_A = 4'd1, K_ECHO_D = 4'd2, K_ECRLF = 4'd3,
                     K_VAL = 4'd4, K_VCRLF = 4'd5, K_PROMPT = 4'd6, K_BIN = 4'd7,
                     K_STREAM = 4'd8;
    reg  [3:0]  ks;
    reg  [9:0]  ki;
    reg  [2:0]  kv;                   // pair sub-phase: 0 prefix, 1 n1, 2 ',', 3 n2, 4 ')'
    reg         rep_ack_r;
    assign rep_ack = rep_ack_r;
    // decimal printer
    reg         dz_act, dz_started, dz_sign;
    reg  [31:0] dz_mag;
    reg  [3:0]  dz_p, dz_d;
    // binary frame
    reg  [7:0]  fb_type, fb_seq, fb_what;
    reg  [15:0] fb_len, fb_crc;
    reg         fb_is_event;
    reg  [4:0]  fb_mask, fb_old;      // event snapshot being written
    reg  [31:0] fb_ts;
    // events
    reg  [4:0]  phys_last;
    reg         mk_pend, uev_pend;
    reg  [4:0]  mk_mask, uev_mask, uev_old;
    reg  [31:0] uev_ts;
    reg  [7:0]  ev_seq;

    function [15:0] resp_len;
        input [7:0] what;
        begin
            case (what)
            8'd0: resp_len = 16'd20;     // what, proto, fw x3, mac x6, "usb-relay"
            8'd1: resp_len = 16'd3;
            8'd3: resp_len = 16'd7;
            8'd4: resp_len = 16'd6;
            default: resp_len = 16'd33;  // 5: STATS
            endcase
        end
    endfunction

    // payload byte i of the frame being written
    reg [7:0] pb;
    wire [15:0] health = {5'd0, 1'b0, 1'b0, 1'b0, 1'b0, (catch_btn != 0),
                          (btn_lock != 0 || axis_lock != 0),
                          1'b0, (btn_force_on != 0 || btn_force_off != 0 || kdown_any),
                          dev_attached, dev_attached, 1'b1};
    wire [9:0] pi = ki - 10'd5;
    always @* begin
        pb = 8'd0;
        if (fb_is_event) begin           // USAGE_EVENT
            case (pi)
            10'd0: pb = fb_ts[7:0];   10'd1: pb = fb_ts[15:8];
            10'd2: pb = fb_ts[23:16]; 10'd3: pb = fb_ts[31:24];
            10'd4: pb = 8'd0;         10'd5: pb = 8'd0;
            10'd6: pb = ((fb_mask & ~fb_old) != 0) ? 8'd1 : 8'd2;
            10'd7: pb = {5'd0, popc5(fb_mask)};
            // entries of 3 bytes: class 0, id lo, id hi
            10'd9:  pb = {5'd0, nth_set(fb_mask, 3'd0)};
            10'd12: pb = {5'd0, nth_set(fb_mask, 3'd1)};
            10'd15: pb = {5'd0, nth_set(fb_mask, 3'd2)};
            10'd18: pb = {5'd0, nth_set(fb_mask, 3'd3)};
            10'd21: pb = {5'd0, nth_set(fb_mask, 3'd4)};
            default: pb = 8'd0;
            endcase
        end else case (fb_what)
        8'd0: case (pi)                  // VERSION
            10'd0: pb = 8'd0;  10'd1: pb = 8'd10;
            10'd2: pb = 8'd3;  10'd3: pb = 8'd5;  10'd4: pb = 8'd0;
            10'd11: pb = "u"; 10'd12: pb = "s"; 10'd13: pb = "b"; 10'd14: pb = "-";
            10'd15: pb = "r"; 10'd16: pb = "e"; 10'd17: pb = "l"; 10'd18: pb = "a";
            10'd19: pb = "y";
            default: pb = 8'd0;          // MAC: zeros
            endcase
        8'd1: case (pi)                  // HEALTH
            10'd0: pb = 8'd1; 10'd1: pb = health[7:0]; default: pb = health[15:8];
            endcase
        8'd3: case (pi)                  // CAPS (fixed until the report parser supplies them)
            10'd0: pb = 8'd3; 10'd1: pb = 8'd5; 10'd2: pb = 8'h17; 10'd3: pb = 8'd1;
            10'd4: pb = 8'd6; 10'd5: pb = 8'h02; default: pb = 8'h02;
            endcase
        8'd4: pb = (pi == 10'd0) ? 8'd4 : 8'd0;      // RATE: not learned
        default: case (pi)               // STATS
            10'd0: pb = 8'd5;
            10'd1: pb = emits[7:0];   10'd2: pb = emits[15:8];
            10'd3: pb = emits[23:16]; 10'd4: pb = emits[31:24];
            10'd13: pb = reset_count[7:0]; 10'd14: pb = reset_count[15:8];
            10'd29: pb = session[7:0];     10'd30: pb = session[15:8];
            default: pb = 8'd0;
            endcase
        endcase
    end
    wire [7:0] fbyte = (ki == 10'd0) ? 8'ha5 : (ki == 10'd1) ? fb_type : (ki == 10'd2) ? fb_seq :
                       (ki == 10'd3) ? fb_len[7:0] : (ki == 10'd4) ? fb_len[15:8] :
                       (ki < fb_len[9:0] + 10'd5) ? pb :
                       (ki == fb_len[9:0] + 10'd5) ? fb_crc[7:0] : fb_crc[15:8];

    // the decimal printer's next character
    wire [31:0] dz_pw  = pow10(dz_p);
    wire        dz_sub = dz_mag >= dz_pw;

    task put;
        input [7:0] c;
        begin
            txf_we <= 1'b1; txf_wd <= c;
        end
    endtask

    task start_num;
        input [31:0] n;
        begin
            dz_act <= 1'b1; dz_started <= 1'b0; dz_sign <= n[31];
            dz_mag <= n[31] ? ~n + 32'd1 : n; dz_p <= 4'd9; dz_d <= 4'd0;
        end
    endtask

    always @(posedge clk) begin
        txf_we <= 1'b0;
        rep_ack_r <= 1'b0;
        if (rst) begin
            ks <= K_IDLE; ki <= 0; kv <= 0; dz_act <= 0;
            phys_last <= 0; mk_pend <= 0; uev_pend <= 0; ev_seq <= 0;
        end else begin
            case (ks)
            K_IDLE: begin
                ki <= 0; kv <= 0;
                if (rep_req && !rep_ack_r) begin
                    if (!tx_room)
                        rep_ack_r <= 1'b1;        // nobody is reading: this reply is not sent
                    else if (rep_bin) begin
                        ks <= K_BIN; fb_is_event <= 1'b0; fb_type <= 8'h06; fb_seq <= rep_seq;
                        fb_what <= rep_what; fb_len <= resp_len(rep_what); fb_crc <= 16'hffff;
                    end else if (rep_echo)
                        ks <= K_ECHO_A;
                    else if (rep_vk != 2'd0)
                        ks <= K_VAL;
                    else
                        ks <= K_PROMPT;
                end else if (uev_pend && tx_room) begin
                    uev_pend <= 1'b0;
                    ks <= K_BIN; fb_is_event <= 1'b1; fb_type <= 8'h0f; fb_seq <= ev_seq;
                    ev_seq <= ev_seq + 8'd1;
                    fb_mask <= uev_mask; fb_old <= uev_old; fb_ts <= uev_ts;
                    fb_len <= 16'd8 + 3 * popc5(uev_mask); fb_crc <= 16'hffff;
                end else if (mk_pend && tx_room) begin     // else it waits: the latest state wins
                    mk_pend <= 1'b0; ks <= K_STREAM;
                end
            end
            K_ECHO_A: begin                       // address the next echoed byte
                if (ki >= lb_len) begin
                    ki <= 0; ks <= K_ECRLF;
                end else
                    ks <= K_ECHO_D;
            end
            K_ECHO_D: if (!tx_full) begin         // lb_q holds lb[ki] now
                put(lb_q); ki <= ki + 10'd1; ks <= K_ECHO_A;
            end
            K_ECRLF: if (!tx_full) begin
                put(ki == 0 ? 8'h0d : 8'h0a);
                if (ki == 0) ki <= 10'd1;
                else begin
                    ki <= 0;
                    ks <= (rep_vk != 2'd0) ? K_VAL : K_PROMPT;
                end
            end
            K_VAL: if (!tx_full) begin
                if (dz_act) begin                      // printing a number
                    if (dz_sign) begin
                        put("-"); dz_sign <= 1'b0;
                    end else if (dz_sub) begin
                        dz_mag <= dz_mag - dz_pw; dz_d <= dz_d + 4'd1;
                    end else begin
                        if (dz_d != 0 || dz_started || dz_p == 0) begin
                            put("0" + {4'd0, dz_d}); dz_started <= 1'b1;
                        end
                        dz_d <= 0;
                        if (dz_p == 0) begin dz_act <= 1'b0; kv <= kv + 3'd1; end
                        else dz_p <= dz_p - 4'd1;
                    end
                end else case (rep_vk)
                2'd1: begin
                    if (kv == 0) start_num(rep_n1);
                    else begin ks <= K_VCRLF; ki <= 0; end
                end
                2'd2: begin
                    if (str_byte(rep_sid, ki[3:0]) == 8'd0) begin ks <= K_VCRLF; ki <= 0; end
                    else begin put(str_byte(rep_sid, ki[3:0])); ki <= ki + 10'd1; end
                end
                default: case (kv)                   // pair: prefix n1 , n2 )
                    3'd0: begin
                        if (str_byte(rep_sid, ki[3:0]) == 8'd0) begin kv <= 3'd1; start_num(rep_n1); end
                        else begin put(str_byte(rep_sid, ki[3:0])); ki <= ki + 10'd1; end
                    end
                    3'd2: begin put(","); kv <= 3'd3; start_num(rep_n2); end
                    3'd4: begin put(")"); kv <= 3'd5; end
                    default: begin ks <= K_VCRLF; ki <= 0; end
                    endcase
                endcase
            end
            K_VCRLF: if (!tx_full) begin
                put(ki == 0 ? 8'h0d : 8'h0a);
                if (ki == 0) ki <= 10'd1;
                else begin ki <= 0; ks <= K_PROMPT; end
            end
            K_PROMPT: if (!tx_full) begin
                if (!rep_prompt || ki == 10'd4) begin
                    ks <= K_IDLE; rep_ack_r <= 1'b1;
                end else begin
                    put(str_byte(S_PROMPT, ki[3:0])); ki <= ki + 10'd1;
                end
            end
            K_BIN: if (!tx_full) begin
                put(fbyte);
                if (ki >= 10'd1 && ki < fb_len[9:0] + 10'd5) fb_crc <= crc16(fb_crc, fbyte);
                if (ki == fb_len[9:0] + 10'd6) begin
                    ks <= K_IDLE;
                    if (!fb_is_event) rep_ack_r <= 1'b1;
                end else
                    ki <= ki + 10'd1;
            end
            K_STREAM: if (!tx_full) begin       // km.buttons stream
                if (stream_mode == 2'd3) begin
                    put({3'd0, mk_mask}); ks <= K_IDLE;
                end else begin
                    case (ki)
                    10'd0: put("k"); 10'd1: put("m"); 10'd2: put(".");
                    10'd3: put({3'd0, mk_mask}); 10'd4: put(8'h0d); default: put(8'h0a);
                    endcase
                    if (ki == 10'd5) ks <= K_IDLE; else ki <= ki + 10'd1;
                end
            end
            default: ks <= K_IDLE;
            endcase
            // physical button changes -> pending events (latest state wins; after the
            // case so a change in the cycle an event is taken is not lost)
            if (phys_btn != phys_last) begin
                phys_last <= phys_btn;
                if (stream_mode != 2'd0) begin
                    mk_pend <= 1'b1; mk_mask <= phys_btn;
                end
                if (((phys_btn ^ phys_last) & catch_btn) != 0) begin
                    if (!uev_pend) uev_old <= phys_last;
                    uev_pend <= 1'b1; uev_mask <= phys_btn; uev_ts <= ts_us;
                end
            end
        end
    end

    // The line buffer has one read port. The composer uses it while it echoes, the
    // executor for km.string; they never overlap (the executor waits in X_REPLY while
    // the composer echoes, and km.string reads only before it asks for a reply).
    assign lb_ra = (ks == K_ECHO_A || ks == K_ECHO_D) ? ki[8:0] : lb_raddr;

endmodule
