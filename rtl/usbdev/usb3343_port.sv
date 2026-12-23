`timescale 1ns/1ps

// USB3343 in 60 MHz input-clock mode.
//
// The port brings one PHY out of reset, configures its role (peripheral on
// the upstream side, host on the downstream side) and selects either the
// synchronous ULPI interface (high speed) or the 6-pin FS/LS serial mode.
// Speed is the ULPI XcvrSelect value: 0 = HS, 1 = FS, 2 = LS.
//
// force_serial enters the serial mode even when speed selects HS; it is used
// by the ALT_HS_HANDSHAKE path, which relays the HS chirp through the serial
// drivers.  serial_exit leaves the serial mode again: the PHY is signalled
// with STP for one ULPI clock (USB334x section 6.6), then the port waits for
// the synchronous interface before accepting register writes.
module usb3343_port #(
    parameter DOWNSTREAM = 0,
    // Boards that cross DP/DM between the PHY and the connector need the
    // ULPI SwapDP/DM bit set before the link starts using the bus.
    parameter SWAP_DPDM = 0
) (
    input  wire       clk,
    input  wire       reset_n,
    input  wire [1:0] speed,
    input  wire       dir,
    input  wire       nxt,
    // DATA split into in / out / output-enable (this project keeps the tri-state
    // buffers at the top level; the original had one inout bus here)
    input  wire [7:0] data_i,
    output wire [7:0] data_o,
    output wire [7:0] data_oe,
    output wire       stp,
    output wire       ready,
    output reg        dir_previous,
    input  wire [7:0] hs_tx,
    input  wire       hs_stp,
    input  wire [2:0] serial_tx,
    // Enter the 6-pin serial mode even for the HS speed setting.
    input  wire       force_serial,
    // One-cycle request to leave the 6-pin serial mode.
    input  wire       serial_exit,
    // The PHY is in (or leaving) serial mode.
    output wire       serial_active,
    // Dynamic ULPI register write, used by the bus reset/chirp bridge once
    // the port is ready.  ctl_wr is a one-cycle strobe; ctl_done pulses when
    // the write has been accepted by the PHY.
    input  wire       ctl_wr,
    input  wire [5:0] ctl_reg,
    input  wire [7:0] ctl_val,
    output reg        ctl_done,
    // RX CMD bytes observed on the ULPI bus (DIR high, NXT low).
    output reg  [1:0] line_state,
    output reg  [1:0] rx_event,
    output reg        rx_cmd_valid
);
    localparam [2:0] COMMAND = 0, VALUE = 1, STOP = 2, SERIAL_WAIT = 3,
                     HS_READY = 4, SERIAL_READY = 5, SERIAL_EXIT = 6;
    localparam [2:0] OTG = 0, FUNCTION = 1, SWAP = 2, CLOCK = 3, SERIAL = 4;

    reg [2:0] state, step;
    reg [3:0] serial_wait;
    reg [3:0] serial_exit_wait;
    reg       serial_exit_stp;
    reg [7:0] command_byte, value_byte;
    reg       dyn_busy;
    reg [5:0] dyn_reg;
    reg [7:0] dyn_val;

    // Neither end drives in the first cycle after a change of DIR.  Serial
    // modes own DATA, so the ULPI command path stays off there even when the
    // PHY leaves DIR deasserted (ClockSuspendM keeps the clock running).
    wire in_serial   = state == SERIAL_WAIT || state == SERIAL_READY ||
                       state == SERIAL_EXIT;
    wire ulpi_drive  = reset_n && !dir && !dir_previous && !in_serial;
    wire serial_drive = reset_n && (state == SERIAL_READY ||
                                    (state == SERIAL_EXIT && serial_exit_stp));
    wire serial_waiting = reset_n && state == SERIAL_WAIT;
    wire [7:0] command_tx = dyn_busy ? {2'b10, dyn_reg} : command_byte;
    wire [7:0] value_tx   = dyn_busy ? dyn_val : value_byte;
    wire [7:0] ulpi_tx = state == COMMAND ? command_tx :
                        state == VALUE   ? value_tx :
                        state == HS_READY ? hs_tx : 8'h00;

    assign serial_active = in_serial;

    assign data_o[7:3]  = ulpi_tx[7:3];
    assign data_oe[7:3] = {5{ulpi_drive}};
    assign data_o[2:0]  = serial_drive   ? serial_tx :
                          serial_waiting ? 3'b000 : ulpi_tx[2:0];
    assign data_oe[2:0] = {3{serial_drive | serial_waiting | ulpi_drive}};
    // Leaving serial mode is signalled with STP for one clock; the PHY
    // clears FsLsSerialMode and resumes synchronous ULPI operation.
    assign stp = serial_exit_stp ||
                 (ulpi_drive && (state == STOP ||
                                 (state == HS_READY && hs_stp)));
    // Ready must not drop while a dynamic register write or chirp is in
    // progress: the bridge that requested it is gated by this signal.
    assign ready = reset_n && (state == HS_READY || state == SERIAL_READY ||
                               state == SERIAL_EXIT || dyn_busy);

    always @(*) begin
        case (step)
            OTG: begin
                // Host mode owns both 15k pull-downs; peripheral mode owns
                // neither.  ID pull-up stays off (no OTG cable here).
                command_byte = 8'h8a;
                value_byte   = DOWNSTREAM ? 8'h06 : 8'h00;
            end
            FUNCTION: begin
                // Function Control: SuspendM = 1, TermSelect and XcvrSelect
                // follow the selected speed (0 = HS, 1 = FS, 2 = LS).  The
                // serial handshake path always uses the FS transceiver with
                // the peripheral pull-up / host pull-downs.
                command_byte = 8'h84;
                value_byte   = force_serial ? 8'h45 :
                               {5'b01000, speed != 2'b00, speed};
            end
            SWAP: begin
                // ULPI register 0x39: SwapDP/DM for boards with crossed
                // DP/DM wiring between the PHY and the connector.
                command_byte = 8'hb9;
                value_byte   = 8'h06;
            end
            CLOCK: begin
                // Interface Control SET: ClockSuspendM keeps the 60 MHz
                // clock alive while the PHY is in serial mode.
                command_byte = 8'h88;
                value_byte   = 8'h08;
            end
            default: begin
                command_byte = 8'h88;
                value_byte   = 8'h01;   // 6-pin FsLsSerialMode
            end
        endcase
    end

    always @(posedge clk) begin
        dir_previous <= dir;
        ctl_done     <= 1'b0;
        if (!reset_n) begin
            dir_previous    <= 1'b1;
            state           <= COMMAND;
            step            <= OTG;
            serial_wait     <= 0;
            serial_exit_wait <= 0;
            serial_exit_stp <= 1'b0;
            dyn_busy        <= 1'b0;
        end else begin
            case (state)
                COMMAND: if (ulpi_drive && nxt) state <= VALUE;
                VALUE: begin
                    if (dir)
                        state <= COMMAND;
                    else if (nxt)
                        state <= STOP;
                end
                STOP: begin
                    if (dir) begin
                        state <= COMMAND;
                    end else if (dyn_busy) begin
                        // Dynamic register write: STP terminates the write.
                        // The PHY applies the value on that cycle and does
                        // not have to assert NXT here.
                        dyn_busy <= 1'b0;
                        ctl_done <= 1'b1;
                        state    <= HS_READY;
                    end else if (step == FUNCTION && SWAP_DPDM) begin
                        step  <= SWAP;
                        state <= COMMAND;
                    end else if (step == FUNCTION && speed == 2'b00 &&
                                 !force_serial) begin
                        state <= HS_READY;
                    end else if (step == FUNCTION) begin
                        step  <= CLOCK;
                        state <= COMMAND;
                    end else if (step == SWAP && speed == 2'b00 &&
                                 !force_serial) begin
                        state <= HS_READY;
                    end else if (step == SWAP) begin
                        step  <= CLOCK;
                        state <= COMMAND;
                    end else if (step == CLOCK) begin
                        step  <= SERIAL;
                        state <= COMMAND;
                    end else if (step == SERIAL) begin
                        state <= SERIAL_WAIT;
                    end else begin
                        step  <= FUNCTION;
                        state <= COMMAND;
                    end
                end
                SERIAL_WAIT: begin
                    // Data-bus turnaround after serial mode is entered.
                    if (serial_wait != 8)
                        serial_wait <= serial_wait + 1'b1;
                    else
                        state <= SERIAL_READY;
                end
                SERIAL_READY: begin
                    if (serial_exit) begin
                        serial_exit_stp  <= 1'b1;
                        serial_exit_wait <= 0;
                        state            <= SERIAL_EXIT;
                    end
                end
                SERIAL_EXIT: begin
                    // STP was asserted for one clock.  Give the PHY time to
                    // turn the synchronous interface around before the
                    // handshake module starts a register write.
                    serial_exit_stp <= 1'b0;
                    if (serial_exit_wait != 4'd15)
                        serial_exit_wait <= serial_exit_wait + 1'b1;
                    else
                        state <= HS_READY;
                end
                HS_READY: begin
                    if (ctl_wr && !dyn_busy) begin
                        dyn_busy <= 1'b1;
                        dyn_reg  <= ctl_reg;
                        dyn_val  <= ctl_val;
                        state    <= COMMAND;
                    end
                end
                default: begin
                    state <= COMMAND;
                    step  <= OTG;
                    serial_wait <= 0;
                end
            endcase
        end
    end

    // RX CMD observation: the PHY owns DATA with DIR high and NXT low.  The
    // first cycle after DIR rises is a turnaround, so DIR must have been high
    // on the previous cycle too.
    always @(posedge clk) begin
        rx_cmd_valid <= 1'b0;
        if (!reset_n) begin
            line_state <= 2'b00;
            rx_event   <= 2'b00;
        end else if (dir && dir_previous && !nxt && !in_serial) begin
            line_state   <= data_i[1:0];
            rx_event     <= data_i[5:4];
            rx_cmd_valid <= 1'b1;
        end
    end
endmodule
